#!/usr/bin/env python3
"""Karten-Server: mehrere Laptops mit Lidar speisen eine gemeinsame Karte (fleetmap.py).

Start (Windows: Python 3.13 mit numpy/scipy/pyserial; "python" im PATH ist evtl. eine andere Version):
    py -3.13 fleet_server.py                         # Port 8765, alle Netzwerkschnittstellen
    py -3.13 fleet_server.py --port 9000 --max-queue 5 --map-period 1.0
    python3 fleet_server.py                          # unter Linux/WSL genauso

Sender (siehe fleet_client.py):
    py -3.13 fleet_client.py live --name A --server http://192.168.0.10:8765
    py -3.13 fleet_client.py replay captures/scan_20261204_211110.csv --name B

Schnittstelle (nur HTTP/1.1 + JSON, Standardbibliothek; Einzelheiten in SERVER.md):
    POST /api/scan        Umdrehungen eines Senders (JSON)
    GET  /api/state       Einsatzkraefte, Ereignisse, Statistik   (?since=<ereignis-id>)
    GET  /api/map         Waende, Durchgaenge, Hindernispunkte, Raster-Infos   (?points=0)
    GET  /api/map.png     Raster frei/belegt/unbekannt als Paletten-PNG
    GET  /api/stream      Server-Sent Events: "state" (bis ?hz=5 mal/s) und "map" (neue Version)

Aufbau: HTTP-Threads nehmen Scans an und legen sie je Einsatzkraft in eine begrenzte Warteschlange
(volle Schlange -> aeltester Scan wird verworfen und gezaehlt). EIN Worker-Thread fuettert die Engine
und veroeffentlicht danach einen unveraenderlichen Schnappschuss; Leser lesen nur diese Referenz.
Hoechstens alle --map-period s kopiert der Worker die Karte; Waende + Raster rechnet ein eigener
Karten-Thread, damit der Worker nicht 0,2 s steht.
"""
import argparse
import json
import os
import socket
import statistics
import struct
import sys
import threading
import time
import traceback
import zlib
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

from fleet_engine import Engine, umdrehung_zu_scan

MAX_BODY = 4 << 20           # Bytes je POST
MAX_POINTS = 5000            # Punkte je Umdrehung
NAME_OK = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-.")
SESSION_TAKEOVER = 1.0       # s: so lange muss die alte Sitzung still sein, bevor eine neue den Namen bekommt
ONLINE_AGE = 3.0             # s ohne Scan -> "online": false
EVENTS_KEEP = 500
EVENTS_IN_STATE = 30
RASTER_PALETTE = [(0, 0, 0, 0), (28, 38, 43, 255), (255, 215, 64, 255)]  # unbekannt (transparent), frei, belegt


# --- kleine Helfer ------------------------------------------------------------------
def png_palette(img, palette):
    """uint8-Bild (H, W) mit Palettenindizes -> PNG-Bytes (Farbtyp 3 mit Transparenz), nur zlib."""
    if img.size == 0:
        img = np.zeros((1, 1), np.uint8)
    h, w = img.shape
    raw = np.hstack([np.zeros((h, 1), np.uint8), np.ascontiguousarray(img, np.uint8)]).tobytes()

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    plte = b"".join(bytes(c[:3]) for c in palette)
    trns = bytes(c[3] for c in palette)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 3, 0, 0, 0))
            + chunk(b"PLTE", plte) + chunk(b"tRNS", trns) + chunk(b"IDAT", zlib.compress(raw, 6))
            + chunk(b"IEND", b""))


def _pct(values, q):
    if not values:
        return None
    v = sorted(values)
    return round(v[min(len(v) - 1, int(q / 100.0 * len(v)))], 1)


def _r2(a):
    return np.round(np.asarray(a, float), 2).tolist()


class AgentInfo:
    """Verwaltung je Einsatzkraft auf Serverseite (Zaehler, Uhr-Abgleich, Warteschlange)."""

    def __init__(self, name, max_queue):
        self.name = name
        self.queue = deque()
        self.max_queue = max_queue
        self.session = None
        self.session_seen = 0.0
        self.reset_pending = False   # neue Sitzung -> der Worker setzt die Einsatzkraft in der Engine zurueck
        self.offset = 0.0            # Serverzeit - Senderzeit, fest je Sitzung
        self.last_t_in = None        # letzte angenommene Senderzeit (abgebildet)
        self.received = self.processed = self.dropped = self.rejected = self.empty = 0
        self.last_recv = None        # Unix-Zeit des letzten Empfangs (Anzeige)
        self.last_recv_m = None      # dasselbe auf der monotonen Uhr (Alter, Latenz)
        self.offset_m = 0.0          # monotone Serveruhr - Senderzeit, fest je Sitzung (nur fuer lag)
        self.seq = None              # letzte verarbeitete Umdrehungsnummer des Senders
        self.t = None                # Engine-Zeit des letzten verarbeiteten Scans
        self.period = None           # s, zuletzt gemeldete Umlaufdauer
        self.lat_srv = deque(maxlen=600)   # ms Empfang -> verarbeitet (letzte ~60 s)
        self.lat_e2e = deque(maxlen=600)   # ms Absenden -> verarbeitet (nur bei gleichen Uhren sinnvoll)
        self.lag = deque(maxlen=600)       # ms Ende der Umdrehung (abgebildet) -> verarbeitet


class FleetServer:
    def __init__(self, max_queue=10, map_period=1.0, quiet=False):
        self.engine = Engine()
        self.max_queue = max(1, int(max_queue))
        self.map_period = map_period
        self.quiet = quiet
        self.t_start = time.time()
        self.t_start_m = time.monotonic()
        self.lock = threading.Lock()            # schuetzt Warteschlangen + Agentenliste (nur kurz gehalten)
        self.cond = threading.Condition(self.lock)
        self.agents = {}                        # name -> AgentInfo
        self.stop = threading.Event()
        self.events = deque(maxlen=EVENTS_KEEP)  # dicts mit id, t, src, text
        self._event_id = 0
        self._ev_lock = threading.Lock()
        # Zaehler (nur der Worker schreibt die Verarbeitungs-Zaehler)
        self.n_processed = self.n_errors = 0
        self.last_error = None
        self.ms_scan = deque(maxlen=200)
        self.ms_max = 0.0
        self.busy_s = 0.0
        # veroeffentlichte Schnappschuesse (nur Referenzen tauschen, nie veraendern)
        self.snap = {"version": 0, "agents": {}, "map_version": -1}
        self.map_meta = {"version": 0, "walls": 0, "edges": 0, "doors": 0, "points": 0, "wall_length_m": 0.0,
                         "updated": None}
        self.map_json = b'{"version": 0, "walls": [], "edges": [], "doors": [], "points": [], "raster": null}'
        self.map_json_nopts = self.map_json
        self.map_png = png_palette(np.zeros((1, 1), np.uint8), RASTER_PALETTE)
        # Karten-Thread
        self._map_req = threading.Event()
        self._map_job = None
        self._map_busy = False
        self._map_last = -1e9
        self._map_engine_version = -1
        self.map_build_ms = deque(maxlen=20)
        self.threads = [threading.Thread(target=self._worker, name="engine", daemon=True),
                        threading.Thread(target=self._mapper, name="karte", daemon=True)]

    def start(self):
        for th in self.threads:
            th.start()

    def shutdown(self):
        self.stop.set()
        self._map_req.set()
        with self.cond:
            self.cond.notify_all()

    def add_event(self, t, text, src="server"):
        with self._ev_lock:
            self._event_id += 1
            self.events.append({"id": self._event_id, "t": round(t, 3), "src": src, "text": text})
        if not self.quiet:
            print(f"[{time.strftime('%H:%M:%S', time.localtime(t))}] {src}: {text}", flush=True)

    # --- Annahme (HTTP-Threads) --------------------------------------------------------
    def submit(self, msg, recv, recv_m):
        """msg: {"agent", "session", "scans": [{"seq", "t", "period", "sent", "angle", "dist"}]}.
        recv / recv_m: Empfangszeit auf Unix- bzw. monotoner Uhr (unter WSL springt die Unix-Uhr).
        Gibt (http_status, antwort_dict) zurueck."""
        name = msg.get("agent")
        if not isinstance(name, str) or not (1 <= len(name) <= 32) or not set(name) <= NAME_OK:
            return 400, {"ok": False, "error": "agent: 1-32 Zeichen aus A-Z a-z 0-9 _ - ."}
        session = str(msg.get("session", ""))[:64]
        scans = msg.get("scans")
        if not isinstance(scans, list) or not scans:
            return 400, {"ok": False, "error": "scans: nicht-leere Liste erwartet"}

        # Umrechnung ausserhalb der Sperre (reines numpy, parallel zum Worker)
        prepared = []
        for s in scans:
            try:
                t_in = float(s["t"])
                ang, dist = s["angle"], s["dist"]
                if not np.isfinite(t_in) or len(ang) != len(dist) or len(ang) > MAX_POINTS:
                    raise ValueError("t/angle/dist")
                period = float(s.get("period") or 0.1)
                period = min(max(period, 0.02), 0.5)
                seq = s.get("seq")
                sent = s.get("sent")
                prepared.append((t_in, period, seq, float(sent) if sent is not None else None,
                                 np.asarray(ang, float), np.asarray(dist, float)))
            except (KeyError, TypeError, ValueError) as e:
                return 400, {"ok": False, "error": f"Scan ungueltig: {e}"}

        new_session = None
        with self.lock:
            a = self.agents.get(name)
            if a is None:
                a = self.agents[name] = AgentInfo(name, self.max_queue)
            if a.session != session:
                if a.session is not None and recv_m - a.session_seen < SESSION_TAKEOVER:
                    return 409, {"ok": False, "error": f"Name '{name}' wird gerade von einem anderen Sender benutzt"}
                # neue Sitzung: Senderuhr an Serveruhr haengen, ohne hinter die bisherige Zeit zurueckzufallen
                t0 = prepared[-1][0]
                off = recv - t0
                if a.last_t_in is not None:
                    off = max(off, a.last_t_in + 0.05 - prepared[0][0])
                new_session = a.session is None
                if not new_session:  # Sender neu gestartet: alte Scans verwerfen, Engine-Zustand neu beginnen
                    a.queue.clear()
                    a.reset_pending = True
                a.session, a.offset, a.offset_m = session, off, recv_m - t0
            a.session_seen = recv_m
            a.last_recv, a.last_recv_m = recv, recv_m
            accepted = 0
            for t_in, period, seq, sent, ang, dist in prepared:
                a.received += 1
                t_m = t_in + a.offset
                if a.last_t_in is not None and t_m <= a.last_t_in:
                    a.rejected += 1          # Zeit laeuft rueckwaerts (doppelt gesendet o.ae.)
                    continue
                a.last_t_in = t_m
                a.queue.append((t_m, period, seq, sent, recv_m, t_in + a.offset_m, ang, dist))
                accepted += 1
                while len(a.queue) > a.max_queue:   # Rueckstau: aeltesten Scan verwerfen
                    a.queue.popleft()
                    a.dropped += 1
            depth = len(a.queue)
            if accepted:
                self.cond.notify()
        if new_session is not None:
            self.add_event(recv, f"{name}: {'verbunden' if new_session else 'neue Sitzung'} (Sitzung {session[:8]})")
        snap = self.snap["agents"].get(name)
        return 200, {"ok": True, "accepted": accepted, "queue": depth, "dropped": a.dropped,
                     "state": snap["state"] if snap else None, "pose": snap["pose"] if snap else None}

    # --- Engine-Worker ----------------------------------------------------------------
    def _next_item(self):
        with self.cond:
            while not self.stop.is_set():
                best = None
                for a in self.agents.values():
                    if a.queue and (best is None or a.queue[0][0] < best.queue[0][0]):
                        best = a                       # aeltester Scan zuerst -> Einsatzkraefte zeitlich verzahnt
                if best is not None:
                    return best, best.queue.popleft()
                if not self.cond.wait(0.5):
                    return None, None          # nichts zu tun -> Worker kann die Karte nachziehen
        return None, None

    def _worker(self):
        while not self.stop.is_set():
            a, item = self._next_item()
            if a is None:
                self._maybe_map()
                continue
            t_m, period, seq, sent, recv_m, t_ref_m, ang, dist = item
            if a.reset_pending:
                a.reset_pending = False
                self.engine.reset_agent(a.name)
            scan = umdrehung_zu_scan(ang, dist, t_m, period)
            if scan is None:
                a.empty += 1
                continue
            t0 = time.perf_counter()
            try:
                self.engine.process(a.name, *scan)
            except Exception as e:  # Engine wird parallel weiterentwickelt: Fehler zaehlen, weiterlaufen
                self.n_errors += 1
                if self.last_error is None or self.n_errors % 100 == 1:
                    traceback.print_exc()
                self.last_error = f"{type(e).__name__}: {e}"
                if self.n_errors == 1 or self.n_errors % 100 == 0:
                    self.add_event(time.time(), f"Engine-Fehler bei {a.name}: {self.last_error}")
            dt = time.perf_counter() - t0
            done, done_m = time.time(), time.monotonic()
            self.busy_s += dt
            self.ms_scan.append(dt * 1000.0)
            self.ms_max = max(self.ms_max, dt * 1000.0)
            self.n_processed += 1
            a.processed += 1
            a.seq, a.t, a.period = seq, t_m, period
            a.lat_srv.append((done_m - recv_m) * 1000.0)
            a.lag.append((done_m - t_ref_m) * 1000.0)
            if sent is not None:
                a.lat_e2e.append((done - sent) * 1000.0)
            self._publish()
            self._maybe_map()

    def _publish(self):
        try:
            agents = self.engine.agent_states()
            events = self.engine.new_events()
        except Exception as e:
            self.last_error = f"Zustand lesen: {type(e).__name__}: {e}"
            return
        for t, text in events:
            self.add_event(t, text, src="engine")
        for name, st in agents.items():
            a = self.agents.get(name)
            st["seq"] = a.seq if a else None
            st["t"] = round(a.t, 3) if a and a.t is not None else None
        self.snap = {"version": self.snap["version"] + 1, "agents": agents,
                     "map_version": self.engine.map_version(), "t": time.time()}

    def _maybe_map(self):
        now = time.monotonic()
        if self._map_busy or now - self._map_last < self.map_period:
            return
        v = self.engine.map_version()
        if v == self._map_engine_version:
            return
        try:
            t0 = time.perf_counter()
            job = self.engine.map_copy()
            job.copy_ms = (time.perf_counter() - t0) * 1000.0
        except Exception as e:
            self.last_error = f"Karte kopieren: {type(e).__name__}: {e}"
            self._map_last = now
            return
        self._map_last, self._map_engine_version = now, v
        self._map_busy, self._map_job = True, job
        self._map_req.set()

    # --- Karten-Thread ------------------------------------------------------------------
    def _mapper(self):
        while not self.stop.is_set():
            self._map_req.wait()
            self._map_req.clear()
            job, self._map_job = self._map_job, None
            if job is None:
                continue
            try:
                self._build_map(job)
            except Exception as e:
                self.last_error = f"Karte bauen: {type(e).__name__}: {e}"
                traceback.print_exc()
            finally:
                self._map_busy = False

    def _build_map(self, job):
        t0 = time.perf_counter()
        r = job.build()
        segs, is_wall = np.asarray(r["segments"], float).reshape(-1, 4), np.asarray(r["is_wall"], bool)
        raster = r["raster"]
        version = self.map_meta["version"] + 1
        png = png_palette(raster, RASTER_PALETTE)
        h, w = raster.shape if raster.size else (0, 0)
        body = {
            "version": version,
            "engine_version": job.version,
            "t": round(time.time(), 3),
            "walls": _r2(segs[is_wall]),
            "edges": _r2(segs[~is_wall]),
            "doors": _r2(np.asarray(r["doors"], float).reshape(-1, 4)),
            "wall_length_m": round(r["wall_length"], 1),
            "raster": {"url": f"/api/map.png?v={version}", "origin": [round(r["origin"][0], 3), round(r["origin"][1], 3)],
                       "res": r["res"], "width": int(w), "height": int(h),
                       "values": {"0": "unbekannt", "1": "frei", "2": "belegt"}},
        }
        pts = np.round(np.asarray(job.points, float), 2).ravel().tolist()
        nopts = json.dumps({**body, "points": None}, separators=(",", ":")).encode()
        full = json.dumps({**body, "points": pts}, separators=(",", ":")).encode()
        build_ms = (time.perf_counter() - t0) * 1000.0
        self.map_build_ms.append(build_ms)
        # erst alles fertig bauen, dann Referenzen tauschen
        self.map_png, self.map_json, self.map_json_nopts = png, full, nopts
        self.map_meta = {"version": version, "walls": int(is_wall.sum()), "edges": int((~is_wall).sum()),
                         "doors": len(body["doors"]), "points": len(job.points),
                         "wall_length_m": body["wall_length_m"], "updated": body["t"],
                         "walls_ms": round(r["walls_ms"], 1), "build_ms": round(build_ms, 1),
                         "copy_ms": round(getattr(job, "copy_ms", 0.0), 1),
                         "json_kb": round(len(full) / 1024, 1), "png_kb": round(len(png) / 1024, 1)}

    # --- Lesen (HTTP-Threads, blockiert den Worker nicht) ----------------------------------
    def state(self, since=None):
        now, now_m = time.time(), time.monotonic()
        snap = self.snap
        with self.lock:   # nur Liste kopieren (Mikrosekunden)
            infos = list(self.agents.values())
            queue_total = sum(len(a.queue) for a in infos)
        agents = []
        for a in sorted(infos, key=lambda x: x.name):
            eng = snap["agents"].get(a.name, {})
            pose = eng.get("pose")
            age = None if a.last_recv_m is None else round(now_m - a.last_recv_m, 2)
            agents.append({
                "name": a.name,
                "state": eng.get("state"),
                "pose": None if pose is None else {"x": pose[0], "y": pose[1], "theta": pose[2],
                                                   "theta_deg": round(float(np.degrees(pose[2])), 1)},
                "seq": eng.get("seq"),
                "t": eng.get("t"),
                "last_seen": None if a.last_recv is None else round(a.last_recv, 3),
                "age_s": age,
                "online": age is not None and age < ONLINE_AGE,
                "received": a.received, "processed": a.processed, "dropped": a.dropped,
                "rejected": a.rejected, "empty": a.empty, "queue": len(a.queue),
                "period_ms": None if a.period is None else round(a.period * 1000.0, 2),
                "latency_ms": {"server_median": _pct(list(a.lat_srv), 50), "server_p95": _pct(list(a.lat_srv), 95),
                               "server_max": _pct(list(a.lat_srv), 100),
                               "e2e_median": _pct(list(a.lat_e2e), 50), "e2e_p95": _pct(list(a.lat_e2e), 95),
                               "e2e_max": _pct(list(a.lat_e2e), 100), "lag_median": _pct(list(a.lag), 50)},
            })
        ev = list(self.events)
        ev = [e for e in ev if e["id"] > since] if since is not None else ev[-EVENTS_IN_STATE:]
        ms = list(self.ms_scan)
        up = now_m - self.t_start_m
        return {
            "server_time": round(now, 3),
            "uptime_s": round(up, 1),
            "version": snap["version"],
            "agents": agents,
            "events": ev,
            "map": self.map_meta,
            "stats": {
                "received": sum(a.received for a in infos),
                "processed": self.n_processed,
                "dropped": sum(a.dropped for a in infos),
                "rejected": sum(a.rejected for a in infos),
                "errors": self.n_errors,
                "last_error": self.last_error,
                "queue_depth": queue_total,
                "max_queue": self.max_queue,
                "ms_per_scan": {"median": _pct(ms, 50), "p95": _pct(ms, 95), "max": round(max(ms), 1) if ms else None,
                                "mean": round(statistics.fmean(ms), 1) if ms else None,
                                "max_total": round(self.ms_max, 1)},   # median/p95/max/mean: letzte 200 Scans
                "worker_load": round(self.busy_s / max(up, 1e-9), 3),
                "map_build_ms": _pct(list(self.map_build_ms), 50),
            },
        }


# --- HTTP ---------------------------------------------------------------------------
DASHBOARD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dashboard.html")

HELP = """Fleet-Karten-Server
GET  /              Dashboard im Browser (Karte, Status aller Einsatzkraefte, Ereignisse)
POST /api/scan      Scans senden (siehe SERVER.md)
GET  /api/state     Zustand (?since=<ereignis-id>)
GET  /api/map       Karte als JSON (?points=0 ohne Hindernispunkte)
GET  /api/map.png   Raster als PNG
GET  /api/stream    Server-Sent Events (?hz=5)
"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"     # Keep-Alive: Sender schicken 10 Anfragen/s ueber eine Verbindung
    disable_nagle_algorithm = True    # sonst bis zu 40 ms Verzoegerung durch Nagle + verzoegertes ACK
    server_version = "FleetServer/1"

    @property
    def app(self):
        return self.server.app

    def log_message(self, fmt, *args):
        if self.app.verbose:
            super().log_message(fmt, *args)

    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _send(self, status, body, ctype="application/json", extra=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, separators=(",", ":")).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self._cors()
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_POST(self):
        recv, recv_m = time.time(), time.monotonic()
        url = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0 or n > MAX_BODY:
            self.close_connection = True
            return self._send(413 if n > MAX_BODY else 411, {"ok": False, "error": "Content-Length fehlt oder zu gross"})
        raw = self.rfile.read(n)
        if url.path != "/api/scan":
            return self._send(404, {"ok": False, "error": "unbekannter Pfad"})
        try:
            msg = json.loads(raw)
            if not isinstance(msg, dict):
                raise ValueError("JSON-Objekt erwartet")
        except ValueError as e:
            return self._send(400, {"ok": False, "error": f"JSON: {e}"})
        status, resp = self.app.submit(msg, recv, recv_m)
        self._send(status, resp)

    def do_GET(self):
        url = urlparse(self.path)
        q = parse_qs(url.query)
        app = self.app
        if url.path == "/api/state":
            since = q.get("since", [None])[0]
            try:
                since = int(since) if since is not None else None
            except ValueError:
                since = None
            return self._send(200, app.state(since))
        if url.path == "/api/map":
            no_pts = q.get("points", ["1"])[0] in ("0", "false", "no")
            return self._send(200, app.map_json_nopts if no_pts else app.map_json)
        if url.path == "/api/map.png":
            return self._send(200, app.map_png, "image/png")
        if url.path == "/api/stream":
            return self._stream(q)
        if url.path in ("/", "/index.html", "/dashboard"):
            try:  # bei jeder Anfrage frisch lesen: Aenderungen an der Seite wirken ohne Server-Neustart
                with open(DASHBOARD, "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            except OSError:
                return self._send(200, HELP + "\n(dashboard.html fehlt neben fleet_server.py)\n",
                                  "text/plain; charset=utf-8")
        if url.path in ("/api", "/api/"):
            return self._send(200, HELP, "text/plain; charset=utf-8")
        self._send(404, {"ok": False, "error": "unbekannter Pfad"})

    def _stream(self, q):
        """Server-Sent Events. Ende durch Verbindungsabbruch des Lesers."""
        try:
            hz = min(max(float(q.get("hz", ["5"])[0]), 0.2), 20.0)
        except ValueError:
            hz = 5.0
        app = self.app
        self.close_connection = True
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self._cors()
        self.end_headers()
        last_v, last_map, last_sent = None, None, 0.0
        try:
            while not app.stop.is_set():
                now = time.monotonic()
                out = b""
                if app.snap["version"] != last_v or now - last_sent >= 1.0:
                    last_v = app.snap["version"]
                    out += b"event: state\ndata: " + json.dumps(app.state(), separators=(",", ":")).encode() + b"\n\n"
                mv = app.map_meta["version"]
                if mv != last_map:
                    last_map = mv
                    out += b"event: map\ndata: " + json.dumps(app.map_meta, separators=(",", ":")).encode() + b"\n\n"
                if out:
                    self.wfile.write(out)
                    self.wfile.flush()
                    last_sent = now
                time.sleep(1.0 / hz)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass


class Server(ThreadingHTTPServer):
    daemon_threads = True
    # Windows: SO_REUSEADDR erlaubt dort einen zweiten Server auf demselben Port -> exklusiv binden
    allow_reuse_address = os.name != "nt"

    def server_bind(self):
        if os.name == "nt" and hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def make_server(host, port, max_queue=10, map_period=1.0, quiet=False, verbose=False):
    app = FleetServer(max_queue=max_queue, map_period=map_period, quiet=quiet)
    app.verbose = verbose
    httpd = Server((host, port), Handler)
    httpd.daemon_threads = True
    httpd.app = app
    return httpd, app


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0", help="Adresse (0.0.0.0 = alle Schnittstellen)")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--max-queue", type=int, default=10,
                    help="Scans je Einsatzkraft in der Warteschlange; mehr -> aelteste verwerfen")
    ap.add_argument("--map-period", type=float, default=1.0, help="s zwischen Neuberechnungen von Waenden + Raster")
    ap.add_argument("--status", type=float, default=2.0, help="s zwischen Statuszeilen (0 = aus)")
    ap.add_argument("--quiet", action="store_true", help="keine Ereignisse auf der Konsole")
    ap.add_argument("--verbose", action="store_true", help="jede HTTP-Anfrage protokollieren")
    args = ap.parse_args()

    httpd, app = make_server(args.host, args.port, args.max_queue, args.map_period, args.quiet, args.verbose)
    app.start()
    th = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True)
    th.start()
    print(f"Fleet-Server auf http://{args.host}:{args.port}/  (pid {os.getpid()}, Ende mit Strg+C)", flush=True)
    try:
        while True:
            time.sleep(args.status if args.status > 0 else 3600)
            if args.status > 0:
                s = app.state()
                st = s["stats"]
                ag = " | ".join(f"{a['name']} {a['state'] or '-'}"
                                + (f" ({a['pose']['x']:.1f}, {a['pose']['y']:.1f})" if a["pose"] else "")
                                + ("" if a["online"] else " offline") for a in s["agents"])
                print(f"{s['uptime_s']:7.0f} s | {st['processed']} Scans, {st['ms_per_scan']['median']} ms/Scan, "
                      f"Last {st['worker_load'] * 100:.0f} % | Schlange {st['queue_depth']} | verworfen {st['dropped']} "
                      f"| Waende {s['map']['walls']} | {ag}", flush=True)
    except KeyboardInterrupt:
        print("\nBeende ...")
    finally:
        app.shutdown()
        httpd.shutdown()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
