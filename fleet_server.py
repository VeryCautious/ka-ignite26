#!/usr/bin/env python3
"""Karten-Server: mehrere Laptops mit Lidar speisen gemeinsame Karten (austauschbare Engines).

Start (Windows: Python 3.13 mit numpy/scipy/pyserial; "python" im PATH ist evtl. eine andere Version):
    py -3.13 fleet_server.py                         # Port 8765, alle Netzwerkschnittstellen, Engines 2d,3d
    py -3.13 fleet_server.py --engines 2d            # nur die 2D-Karte (wie vor dem Umbau)
    py -3.13 fleet_server.py --port 9000 --max-queue 5 --map-period 1.0
    python3 fleet_server.py                          # unter Linux/WSL genauso

Sender (siehe fleet_client.py):
    py -3.13 fleet_client.py live --name A --server http://192.168.0.10:8765
    py -3.13 fleet_client.py replay captures/scan_20261204_211110.csv --name B

Schnittstelle (nur HTTP/1.1 + JSON, Standardbibliothek; Einzelheiten in SERVER.md, ARCHITECTURE.md):
    POST /api/scan              Umdrehungen eines Senders (JSON, kind scan2d / scan3d)
    GET  /api/state             Einsatzkraefte, Engines, Simulation, Ereignisse, Statistik  (?since=<ereignis-id>)
    GET  /api/map               Karte einer Engine als JSON (?engine=2d Standard, ?points=0 ohne Hindernispunkte)
    GET  /api/<engine>/<datei>  Dateien einer Engine (z.B. /api/2d/map.png, /api/3d/points.bin)
    GET  /api/map.png           = /api/2d/map.png
    GET  /api/stream            Server-Sent Events: "state" (bis ?hz=5 mal/s) und "map" je Engine
    /api/comms/...              Funk (fleet/comms/hub.py, COMMS.md): Audio annehmen, Liste, WAV, Live-Mithoeren

Aufbau: HTTP-Threads nehmen Scans an und legen sie je Einsatzkraft in eine begrenzte Warteschlange
(volle Schlange -> aeltester Scan wird verworfen und gezaehlt). EIN Worker-Thread baut daraus
fleet.protocol.Scan, reicht ihn an alle Engines mit passender Scan-Art (Reihenfolge von --engines,
die erste ist die Primaer-Engine) und veroeffentlicht danach einen unveraenderlichen Schnappschuss;
Leser lesen nur diese Referenz. Hoechstens alle --map-period s kopiert der Worker die Karte einer
Engine; Waende/Raster/Dateien baut ein eigener Karten-Thread, damit der Worker nicht steht.
"""
import argparse
import json
import math
import os
import socket
import statistics
import sys
import threading
import time
import traceback
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

from fleet.comms.hub import CommsHub, add_server_args as add_comms_args, options_from_args as comms_options
from fleet.engines import DEFAULT_ENGINES, ENGINES, load_engine
from fleet.protocol import Scan, parse_message, parse_scan_entry

MAX_BODY = 4 << 20           # Bytes je POST
SESSION_TAKEOVER = 1.0       # s: so lange muss die alte Sitzung still sein, bevor eine neue den Namen bekommt
ONLINE_AGE = 3.0             # s ohne Scan -> "online": false
EVENTS_KEEP = 500
EVENTS_IN_STATE = 30
ALIGN_PAIRS = 2000           # Sim-Ausrichtung: gleitendes Fenster (Paare geschaetzte/wahre Pose)
ALIGN_MIN_PAIRS = 20         # ab so vielen Paaren gilt eine Welt als ausgerichtet
ALIGN_PERIOD = 1.0           # s zwischen Neuschaetzungen
ALIGN_MIN_EXTENT = 0.5       # m: kleinere Punktwolke -> Drehung aus der Richtungsdifferenz statt Kabsch
OTHERS_TRUTH_AGE = 3.0       # s: nur Sim-Kraefte, die so kuerzlich gesendet haben, in "others_truth"


# --- kleine Helfer ------------------------------------------------------------------
def _pct(values, q):
    if not values:
        return None
    v = sorted(values)
    return round(v[min(len(v) - 1, int(q / 100.0 * len(v)))], 1)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def align_rigid_2d(est, truth, min_extent=ALIGN_MIN_EXTENT):
    """Starre 2D-Transformation (ohne Skalierung) Sim-Weltrahmen -> Kartenrahmen aus Posenpaaren.

    est, truth: (N,3) Posen (x, y, theta) - geschaetzt (Kartenrahmen) und wahr (Sim-Weltrahmen).
    Gesucht phi, t mit est_xy ~ R(phi) @ truth_xy + t (Kleinste Quadrate, Kabsch/Umeyama in 2D).
    Liegen die wahren Positionen enger als min_extent m beieinander (z.B. alle Kraefte stehen),
    ist die Drehung aus Positionen allein unbestimmt: dann phi = mittlere Richtungsdifferenz.
    -> (phi_rad, tx, ty, rms_m) mit rms = Restfehler der Positionen."""
    est = np.asarray(est, float).reshape(-1, 3)
    tru = np.asarray(truth, float).reshape(-1, 3)
    pe, pt = est[:, :2], tru[:, :2]
    ce, ct = pe.mean(0), pt.mean(0)
    qe, qt = pe - ce, pt - ct
    extent = float(np.sqrt((qt ** 2).sum(1).max())) if len(qt) else 0.0
    if extent >= min_extent:
        phi = math.atan2(float((qt[:, 0] * qe[:, 1] - qt[:, 1] * qe[:, 0]).sum()), float((qt * qe).sum()))
    else:
        d = est[:, 2] - tru[:, 2]
        phi = math.atan2(float(np.sin(d).mean()), float(np.cos(d).mean()))
    c, s = math.cos(phi), math.sin(phi)
    R = np.array([[c, -s], [s, c]])
    t = ce - R @ ct
    res = pe - (pt @ R.T + t)
    rms = float(np.sqrt((res ** 2).sum(1).mean())) if len(res) else 0.0
    return phi, float(t[0]), float(t[1]), rms


def apply_align(T, pose):
    """Pose (x, y, theta) im Sim-Weltrahmen -> Kartenrahmen mit T = (phi, tx, ty)."""
    phi, tx, ty = T
    c, s = math.cos(phi), math.sin(phi)
    x, y, th = pose
    return c * x - s * y + tx, s * x + c * y + ty, _wrap(th + phi)


class AgentInfo:
    """Verwaltung je Einsatzkraft auf Serverseite (Zaehler, Uhr-Abgleich, Warteschlange)."""

    def __init__(self, name, max_queue):
        self.name = name
        self.queue = deque()
        self.max_queue = max_queue
        self.session = None
        self.session_seen = 0.0
        self.reset_pending = False   # neue Sitzung -> der Worker setzt die Einsatzkraft in den Engines zurueck
        self.offset = 0.0            # Serverzeit - Senderzeit, fest je Sitzung
        self.last_t_in = None        # letzte angenommene Senderzeit (abgebildet)
        self.received = self.processed = self.dropped = self.rejected = self.empty = 0
        self.last_recv = None        # Unix-Zeit des letzten Empfangs (Anzeige)
        self.last_recv_m = None      # dasselbe auf der monotonen Uhr (Alter, Latenz)
        self.offset_m = 0.0          # monotone Serveruhr - Senderzeit, fest je Sitzung (nur fuer lag)
        self.seq = None              # letzte verarbeitete Umdrehungsnummer des Senders
        self.t = None                # Engine-Zeit des letzten verarbeiteten Scans
        self.period = None           # s, zuletzt gemeldete Umlaufdauer
        self.joints = None           # letzte Gelenkwinkel (scan3d), Ende der Umdrehung
        self.truth = None            # letzte verarbeitete wahre Pose (Sim-Weltrahmen)
        self.truth_recv = None       # letzte empfangene wahre Pose (fuer others_truth)
        # Kopf der letzten Nachricht
        self.kind, self.source, self.sim, self.world = "scan2d", None, False, None
        self.lat_srv = deque(maxlen=600)   # ms Empfang -> verarbeitet (letzte ~60 s)
        self.lat_e2e = deque(maxlen=600)   # ms Absenden -> verarbeitet (nur bei gleichen Uhren sinnvoll)
        self.lag = deque(maxlen=600)       # ms Ende der Umdrehung (abgebildet) -> verarbeitet


class EngineSlot:
    """Eine Engine im Server: Zaehler, Kartenstand und veroeffentlichte Produkte."""

    def __init__(self, engine, primary, map_period):
        self.engine, self.name, self.primary = engine, engine.name, primary
        self.map_period = float(getattr(engine, "map_period", None) or map_period)
        self.version = 0                 # Server-Kartenversion (steigt je fertigem Bau)
        self.map_last = -1e9             # monotone Zeit der letzten Kopie
        self.map_engine_version = -1
        self.busy = False                # Kopie liegt beim Karten-Thread
        self.build_ms = deque(maxlen=20)
        self.ms_scan = deque(maxlen=200)
        self.processed = self.errors = 0
        self.last_error = None
        # veroeffentlicht (nur Referenz tauschen)
        self.json_full = json.dumps({"version": 0, "engine": self.name}).encode()
        self.json_nopts = None
        self.files = {}
        self.meta = {"version": 0, "updated": None}


class FleetServer:
    def __init__(self, max_queue=10, map_period=1.0, quiet=False, engines=DEFAULT_ENGINES, comms=None):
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
        self.comms = CommsHub(self.add_event, quiet=quiet, **(comms or {}))   # Funk (fleet/comms/hub.py)
        # Engines
        self.slots = []
        for name in _engine_names(engines):
            try:
                cls = load_engine(name)
                eng = cls()
            except Exception as e:   # Modul fehlt noch / Fehler beim Import: ohne diese Engine weiter
                print(f"WARNUNG: Engine '{name}' nicht verfuegbar ({type(e).__name__}: {e}) - wird uebersprungen",
                      file=sys.stderr, flush=True)
                continue
            self.slots.append(EngineSlot(eng, primary=not self.slots, map_period=map_period))
        if not self.slots:
            raise SystemExit("keine Engine verfuegbar")
        self.primary = self.slots[0]
        self.by_name = {s.name: s for s in self.slots}
        for slot in self.slots:          # leere Karte als Version 0 (falls die Engine das kann)
            try:
                self._publish_products(slot, slot.engine.map_copy(), version=0)
            except Exception:
                pass
        # Zaehler (nur der Worker schreibt die Verarbeitungs-Zaehler)
        self.n_processed = 0
        self.last_error = None
        self.ms_scan = deque(maxlen=200)
        self.ms_max = 0.0
        self.busy_s = 0.0
        # Sim-Ausrichtung je Welt (nur Worker), veroeffentlicht in self.align_pub
        self.align = {}
        self.align_pub = {}
        # veroeffentlichte Schnappschuesse (nur Referenzen tauschen, nie veraendern)
        self.snap = {"version": 0, "agents": {}, "map_version": -1}
        # Karten-Thread
        self._map_req = threading.Event()
        self._map_jobs = {}              # Engine-Name -> Kopie, wartet auf den Karten-Thread
        self._map_lock = threading.Lock()
        self.threads = [threading.Thread(target=self._worker, name="engine", daemon=True),
                        threading.Thread(target=self._mapper, name="karte", daemon=True)]

    @property
    def n_errors(self):
        return sum(s.errors for s in self.slots)

    def start(self):
        for th in self.threads:
            th.start()
        self.comms.start()

    def shutdown(self):
        self.stop.set()
        self.comms.shutdown()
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
        """msg: Nachricht gemaess fleet/protocol.py.
        recv / recv_m: Empfangszeit auf Unix- bzw. monotoner Uhr (unter WSL springt die Unix-Uhr).
        Gibt (http_status, antwort_dict) zurueck."""
        try:
            hdr = parse_message(msg)
        except (ValueError, KeyError, TypeError) as e:
            return 400, {"ok": False, "error": str(e) if isinstance(e, ValueError) else f"Kopf ungueltig: {e}"}
        name, session = hdr["agent"], hdr["session"]

        # Pruefung + Umrechnung ausserhalb der Sperre (reines numpy, parallel zum Worker)
        prepared = []
        for s in msg["scans"]:
            try:
                if not isinstance(s, dict):
                    raise TypeError("Objekt erwartet")
                prepared.append(parse_scan_entry(s, hdr["kind"]))
            except (KeyError, TypeError, ValueError) as e:
                return 400, {"ok": False, "error": f"Scan ungueltig: {e}"}

        new_session = None
        others = None
        with self.lock:
            a = self.agents.get(name)
            if a is None:
                a = self.agents[name] = AgentInfo(name, self.max_queue)
            if a.session != session:
                if a.session is not None and recv_m - a.session_seen < SESSION_TAKEOVER:
                    return 409, {"ok": False, "error": f"Name '{name}' wird gerade von einem anderen Sender benutzt"}
                # neue Sitzung: Senderuhr an Serveruhr haengen, ohne hinter die bisherige Zeit zurueckzufallen
                t0 = prepared[-1]["t"]
                off = recv - t0
                if a.last_t_in is not None:
                    off = max(off, a.last_t_in + 0.05 - prepared[0]["t"])
                new_session = a.session is None
                if not new_session:  # Sender neu gestartet: alte Scans verwerfen, Engine-Zustand neu beginnen
                    a.queue.clear()
                    a.reset_pending = True
                a.session, a.offset, a.offset_m = session, off, recv_m - t0
            a.session_seen = recv_m
            a.last_recv, a.last_recv_m = recv, recv_m
            a.kind, a.source, a.sim, a.world = hdr["kind"], hdr["source"], hdr["sim"], hdr["world"]
            accepted = 0
            for e in prepared:
                a.received += 1
                t_m = e["t"] + a.offset
                if a.last_t_in is not None and t_m <= a.last_t_in:
                    a.rejected += 1          # Zeit laeuft rueckwaerts (doppelt gesendet o.ae.)
                    continue
                a.last_t_in = t_m
                if e["truth"] is not None:
                    a.truth_recv = e["truth"]
                a.queue.append((t_m, recv_m, e["t"] + a.offset_m, e, hdr))
                accepted += 1
                while len(a.queue) > a.max_queue:   # Rueckstau: aeltesten Scan verwerfen
                    a.queue.popleft()
                    a.dropped += 1
            depth = len(a.queue)
            if hdr["sim"]:
                others = [[b.name, round(b.truth_recv[0], 4), round(b.truth_recv[1], 4)]
                          for b in self.agents.values()
                          if b is not a and b.sim and b.world == hdr["world"] and b.truth_recv is not None
                          and b.last_recv_m is not None and recv_m - b.last_recv_m < OTHERS_TRUTH_AGE]
            if accepted:
                self.cond.notify()
        if new_session is not None:
            self.add_event(recv, f"{name}: {'verbunden' if new_session else 'neue Sitzung'} (Sitzung {session[:8]})")
        snap = self.snap["agents"].get(name)
        resp = {"ok": True, "accepted": accepted, "queue": depth, "dropped": a.dropped,
                "state": snap["state"] if snap else None, "pose": snap["pose"] if snap else None}
        if others is not None:
            resp["others_truth"] = others
        return 200, resp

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

    def _engine_error(self, slot, what, e):
        slot.errors += 1
        msg = f"{slot.name}: {what}: {type(e).__name__}: {e}"
        if slot.last_error is None or slot.errors % 100 == 1:
            traceback.print_exc()
        slot.last_error = self.last_error = msg
        if slot.errors == 1 or slot.errors % 100 == 0:
            self.add_event(time.time(), f"Engine-Fehler ({msg})")

    def _worker(self):
        while not self.stop.is_set():
            a, item = self._next_item()
            if a is None:
                self._maybe_map()
                continue
            t_m, recv_m, t_ref_m, e, hdr = item
            if a.reset_pending:
                a.reset_pending = False
                for slot in self.slots:
                    try:
                        slot.engine.reset_agent(a.name)
                    except Exception as ex:
                        self._engine_error(slot, "reset_agent", ex)
            t0 = time.perf_counter()
            try:
                scan = Scan(a.name, hdr["kind"], e["seq"], t_m, e["period"], e["angle"], e["dist"],
                            joints0=e["joints0"], joints1=e["joints1"], mount=hdr["mount"], truth=e["truth"])
            except Exception as ex:
                self._engine_error(self.primary, "Scan bauen", ex)
                continue
            results, hint_done = [], False
            for slot in self.slots:
                if scan.kind not in slot.engine.kinds:
                    continue
                if not slot.primary and not hint_done:   # Pose aus der Primaer-Engine fuer nachrangige Engines
                    hint_done = True
                    try:
                        p = self.primary.engine.agent_states().get(a.name, {}).get("pose")
                        scan.pose_hint = tuple(p) if p is not None else None
                    except Exception:
                        scan.pose_hint = None
                ts = time.perf_counter()
                try:
                    results.append(slot.engine.process(scan))
                except Exception as ex:  # Engines werden parallel weiterentwickelt: Fehler zaehlen, weiterlaufen
                    results.append(None)
                    self._engine_error(slot, f"Scan von {a.name}", ex)
                slot.processed += 1
                slot.ms_scan.append((time.perf_counter() - ts) * 1000.0)
            dt = time.perf_counter() - t0
            self.busy_s += dt
            if any(r is False for r in results) and not any(r is True for r in results):
                a.empty += 1          # zu wenig Punkte nach dem Filter
                continue
            done, done_m = time.time(), time.monotonic()
            self.ms_scan.append(dt * 1000.0)
            self.ms_max = max(self.ms_max, dt * 1000.0)
            self.n_processed += 1
            a.processed += 1
            a.seq, a.t, a.period = e["seq"], t_m, e["period"]
            if e["joints1"] is not None:
                a.joints = [round(v, 2) for v in e["joints1"]]
            a.truth = e["truth"]
            a.lat_srv.append((done_m - recv_m) * 1000.0)
            a.lag.append((done_m - t_ref_m) * 1000.0)
            if e["sent"] is not None:
                a.lat_e2e.append((done - e["sent"]) * 1000.0)
            prim = self._publish()
            if a.sim and e["truth"] is not None:
                self._align_add(a, prim.get(a.name) if prim else None, e["truth"])
            self._maybe_map()

    def _publish(self):
        """Neuen Zustands-Schnappschuss veroeffentlichen. -> Zustaende der Primaer-Engine (oder None)."""
        merged, prim = {}, None
        for slot in self.slots:
            try:
                states = slot.engine.agent_states()
                events = slot.engine.new_events()
            except Exception as e:
                self.last_error = f"{slot.name}: Zustand lesen: {type(e).__name__}: {e}"
                continue
            if slot.primary:
                prim = states
            for t, text in events:
                if slot.primary:
                    self.add_event(t, text, src="engine")
                else:
                    self.add_event(t, f"[{slot.name}] {text}", src="engine")
            for name, st in states.items():
                if name not in merged:   # Primaer-Engine zuerst; Kraefte, die sie nicht kennt, aus der naechsten
                    merged[name] = dict(st)
        for name, st in merged.items():
            a = self.agents.get(name)
            st["seq"] = a.seq if a else None
            st["t"] = round(a.t, 3) if a and a.t is not None else None
            st["joints"] = a.joints if a else None
            st["truth_raw"] = a.truth if a else None
        try:
            mv = self.primary.engine.map_version()
        except Exception:
            mv = -1
        self.snap = {"version": self.snap["version"] + 1, "agents": merged, "map_version": mv, "t": time.time()}
        return prim

    # --- Sim-Ausrichtung (Worker) --------------------------------------------------------
    def _align_add(self, a, st, truth):
        w = a.world or ""
        al = self.align.get(w)
        if al is None:
            al = self.align[w] = {"pairs": deque(maxlen=ALIGN_PAIRS), "last": -1e9, "new": 0}
        if st and st.get("state") == "VERFOLGT" and st.get("pose") is not None:
            al["pairs"].append(tuple(st["pose"]) + tuple(truth))
            al["new"] += 1
        now = time.monotonic()
        if al["new"] and now - al["last"] >= ALIGN_PERIOD:
            al["last"], al["new"] = now, 0
            P = np.asarray(al["pairs"], float)
            pub = dict(self.align_pub)
            if len(P) >= ALIGN_MIN_PAIRS:
                phi, tx, ty, rms = align_rigid_2d(P[:, :3], P[:, 3:])
                pub[w] = {"aligned": True, "T": (phi, tx, ty), "rms": rms, "pairs": len(P)}
            else:
                pub[w] = {"aligned": False, "T": None, "rms": None, "pairs": len(P)}
            self.align_pub = pub

    # --- Karten (Worker kopiert, Karten-Thread baut) ---------------------------------------
    def _maybe_map(self):
        now = time.monotonic()
        queued = False
        for slot in self.slots:
            if slot.busy or now - slot.map_last < slot.map_period:
                continue
            try:
                v = slot.engine.map_version()
                if v == slot.map_engine_version:
                    continue
                t0 = time.perf_counter()
                job = slot.engine.map_copy()
                job.copy_ms = (time.perf_counter() - t0) * 1000.0
            except Exception as e:
                self._engine_error(slot, "Karte kopieren", e)
                slot.map_last = now
                continue
            slot.map_last, slot.map_engine_version = now, v
            slot.busy = True
            with self._map_lock:
                self._map_jobs[slot.name] = job
            queued = True
        if queued:
            self._map_req.set()

    def _mapper(self):
        while not self.stop.is_set():
            self._map_req.wait()
            self._map_req.clear()
            with self._map_lock:
                jobs, self._map_jobs = self._map_jobs, {}
            for name, job in jobs.items():      # nacheinander, in der Reihenfolge der Engines
                slot = self.by_name[name]
                try:
                    self._publish_products(slot, job)
                except Exception as e:
                    self._engine_error(slot, "Karte bauen", e)
                finally:
                    slot.busy = False

    def _publish_products(self, slot, job, version=None):
        t0 = time.perf_counter()
        r = job.build()
        version = slot.version + 1 if version is None else version
        base = f"/api/{slot.name}"
        body = {"version": version, "engine": slot.name, "engine_version": getattr(job, "version", 0),
                "t": round(time.time(), 3), **r.get("json", {})}

        def dump(d):
            return (json.dumps(d, separators=(",", ":")).replace("{base}", base)
                    .replace("{version}", str(version)).encode())

        full = dump(body)
        nopts = dump({**body, "points": None}) if isinstance(body.get("points"), list) else None
        files = dict(r.get("files") or {})
        build_ms = (time.perf_counter() - t0) * 1000.0
        if version:
            slot.build_ms.append(build_ms)
        meta = {"version": version, **(r.get("meta") or {}), "updated": body["t"] if version else None,
                "build_ms": round(build_ms, 1), "copy_ms": round(getattr(job, "copy_ms", 0.0), 1),
                "json_kb": round(len(full) / 1024, 1)}
        # erst alles fertig bauen, dann Referenzen tauschen
        slot.json_full, slot.json_nopts, slot.files = full, nopts, files
        slot.version, slot.meta = version, meta

    # --- Lesen (HTTP-Threads, blockiert den Worker nicht) ----------------------------------
    def map_meta(self):
        """Meta der Engine "2d" (wie bisher "map"), sonst der Primaer-Engine."""
        return (self.by_name.get("2d") or self.primary).meta

    def state(self, since=None):
        now, now_m = time.time(), time.monotonic()
        snap = self.snap
        align = self.align_pub
        with self.lock:   # nur Liste kopieren (Mikrosekunden)
            infos = list(self.agents.values())
            queue_total = sum(len(a.queue) for a in infos)
        agents = []
        sim_worlds, sim_active = set(), False
        for a in sorted(infos, key=lambda x: x.name):
            eng = snap["agents"].get(a.name, {})
            pose = eng.get("pose")
            age = None if a.last_recv_m is None else round(now_m - a.last_recv_m, 2)
            online = age is not None and age < ONLINE_AGE
            truth = err = None
            if a.sim:
                sim_worlds.add(a.world or "")
                sim_active = sim_active or online
                al = align.get(a.world or "")
                raw = eng.get("truth_raw")
                if raw is not None and al and al["aligned"]:
                    x, y, th = apply_align(al["T"], raw)
                    truth = {"x": round(x, 3), "y": round(y, 3), "theta": round(th, 4),
                             "theta_deg": round(math.degrees(th), 1)}
                    if pose is not None:
                        err = round(math.hypot(pose[0] - x, pose[1] - y), 3)
            agents.append({
                "name": a.name,
                "state": eng.get("state"),
                "pose": None if pose is None else {"x": pose[0], "y": pose[1], "theta": pose[2],
                                                   "theta_deg": round(math.degrees(pose[2]), 1)},
                "seq": eng.get("seq"),
                "t": eng.get("t"),
                "last_seen": None if a.last_recv is None else round(a.last_recv, 3),
                "age_s": age,
                "online": online,
                "received": a.received, "processed": a.processed, "dropped": a.dropped,
                "rejected": a.rejected, "empty": a.empty, "queue": len(a.queue),
                "period_ms": None if a.period is None else round(a.period * 1000.0, 2),
                "latency_ms": {"server_median": _pct(list(a.lat_srv), 50), "server_p95": _pct(list(a.lat_srv), 95),
                               "server_max": _pct(list(a.lat_srv), 100),
                               "e2e_median": _pct(list(a.lat_e2e), 50), "e2e_p95": _pct(list(a.lat_e2e), 95),
                               "e2e_max": _pct(list(a.lat_e2e), 100), "lag_median": _pct(list(a.lag), 50)},
                "kind": a.kind, "source": a.source, "sim": a.sim, "world": a.world,
                "joints": eng.get("joints") if a.kind == "scan3d" else None,
                "truth": truth, "truth_error_m": err,
            })
        ev = list(self.events)
        ev = [e for e in ev if e["id"] > since] if since is not None else ev[-EVENTS_IN_STATE:]
        ms = list(self.ms_scan)
        up = now_m - self.t_start_m
        worlds = sorted(sim_worlds)
        al_w = [align.get(w) for w in worlds]
        aligned = bool(worlds) and all(x is not None and x["aligned"] for x in al_w)
        rms = [x["rms"] for x in al_w if x is not None and x["aligned"]]
        return {
            "server_time": round(now, 3),
            "uptime_s": round(up, 1),
            "version": snap["version"],
            "agents": agents,
            "events": ev,
            "map": self.map_meta(),
            "engines": [{"name": s.name, "title": s.engine.title, "view": s.engine.view,
                         "kinds": list(s.engine.kinds), "primary": s.primary, "map": s.meta,
                         "stats": {"processed": s.processed, "errors": s.errors, "last_error": s.last_error,
                                   "ms_per_scan_median": _pct(list(s.ms_scan), 50),
                                   "map_build_ms": _pct(list(s.build_ms), 50)}}
                        for s in self.slots],
            "comms": self.comms.summary(),
            "sim": {"active": sim_active, "worlds": worlds, "aligned": aligned,
                    "align_rms_m": round(max(rms), 3) if rms else None,
                    "align": {w: {"aligned": x["aligned"], "pairs": x["pairs"],
                                  "rms_m": None if x["rms"] is None else round(x["rms"], 3),
                                  "rot_deg": None if x["T"] is None else round(math.degrees(x["T"][0]), 2),
                                  "shift": None if x["T"] is None else [round(x["T"][1], 3), round(x["T"][2], 3)]}
                              for w, x in zip(worlds, al_w) if x is not None}},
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
                "map_build_ms": _pct(list(self.primary.build_ms), 50),
            },
        }


def _engine_names(spec):
    names = [n.strip() for n in (spec or DEFAULT_ENGINES).split(",") if n.strip()]
    unknown = [n for n in names if n not in ENGINES]
    if unknown:
        raise SystemExit(f"unbekannte Engine(s) {', '.join(unknown)} - bekannt: {', '.join(ENGINES)}")
    return list(dict.fromkeys(names))


# --- HTTP ---------------------------------------------------------------------------
DASHBOARD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dashboard.html")

HELP = """Fleet-Karten-Server
GET  /                     Dashboard im Browser (Karte, Status aller Einsatzkraefte, Ereignisse)
POST /api/scan             Scans senden (siehe SERVER.md, fleet/protocol.py)
GET  /api/state            Zustand (?since=<ereignis-id>)
GET  /api/map              Karte als JSON (?engine=2d, ?points=0 ohne Hindernispunkte)
GET  /api/<engine>/<datei> Dateien einer Engine, z.B. /api/2d/map.png
GET  /api/map.png          Raster der 2D-Karte als PNG
GET  /api/stream           Server-Sent Events (?hz=5)
POST /api/comms/audio      Funk: Audio-Stueck senden (COMMS.md)
GET  /api/comms            Funksprueche (Liste), /api/comms/<id>.wav, /api/comms/live?since=<n>
"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"     # Keep-Alive: Sender schicken 10 Anfragen/s ueber eine Verbindung
    disable_nagle_algorithm = True    # sonst bis zu 40 ms Verzoegerung durch Nagle + verzoegertes ACK
    server_version = "FleetServer/2"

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
        if url.path.startswith("/api/comms"):      # Funk: rohes PCM statt JSON, eigene Groessengrenze
            return self._comms(url, "POST")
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

    def _comms(self, url, method):
        """Alles unter /api/comms an den Funk-Hub (fleet/comms/hub.py) weiterreichen."""
        body = b""
        if method == "POST":
            n = int(self.headers.get("Content-Length") or 0)
            if n < 0 or n > self.app.comms.max_body:
                self.close_connection = True
                return self._send(413, {"ok": False, "error": f"hoechstens {self.app.comms.max_body} Bytes je Stueck"})
            body = self.rfile.read(n) if n else b""
        return self._send(*self.app.comms.handle(method, url.path, parse_qs(url.query), body))

    def _engine_file(self, engine, fname):
        slot = self.app.by_name.get(engine)
        f = slot.files.get(fname) if slot else None
        if f is None:
            return self._send(404, {"ok": False, "error": f"unbekannte Datei {engine}/{fname}"})
        data, ctype = f
        return self._send(200, data, ctype)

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
            name = q.get("engine", ["2d"])[0]
            slot = app.by_name.get(name)
            if slot is None:
                return self._send(404, {"ok": False, "error": f"Engine '{name}' laeuft nicht "
                                                               f"(vorhanden: {', '.join(app.by_name)})"})
            no_pts = q.get("points", ["1"])[0] in ("0", "false", "no")
            return self._send(200, slot.json_nopts if no_pts and slot.json_nopts is not None else slot.json_full)
        if url.path == "/api/map.png":
            return self._engine_file("2d", "map.png")
        if url.path == "/api/stream":
            return self._stream(q)
        if url.path == "/api/comms" or url.path.startswith("/api/comms/"):
            return self._comms(url, "GET")
        if url.path in ("/", "/index.html", "/dashboard"):
            try:  # bei jeder Anfrage frisch lesen: Aenderungen an der Seite wirken ohne Server-Neustart
                with open(DASHBOARD, "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            except OSError:
                return self._send(200, HELP + "\n(dashboard.html fehlt neben fleet_server.py)\n",
                                  "text/plain; charset=utf-8")
        if url.path in ("/api", "/api/"):
            return self._send(200, HELP, "text/plain; charset=utf-8")
        parts = url.path.split("/")
        if len(parts) == 4 and parts[1] == "api" and parts[2] in app.by_name and parts[3]:
            return self._engine_file(parts[2], parts[3])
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
        last_v, last_map, last_sent, last_comms = None, {}, 0.0, None
        try:
            while not app.stop.is_set():
                now = time.monotonic()
                out = b""
                if app.snap["version"] != last_v or now - last_sent >= 1.0:
                    last_v = app.snap["version"]
                    out += b"event: state\ndata: " + json.dumps(app.state(), separators=(",", ":")).encode() + b"\n\n"
                for slot in app.slots:
                    meta = slot.meta
                    if last_map.get(slot.name) != meta["version"]:
                        last_map[slot.name] = meta["version"]
                        out += (b"event: map\ndata: " + json.dumps({"engine": slot.name, **meta},
                                                                   separators=(",", ":")).encode() + b"\n\n")
                if app.comms.version != last_comms:   # Funk: neuer/fertiger Funkspruch, Transkript
                    last_comms = app.comms.version
                    out += b"event: comms\ndata: " + json.dumps(app.comms.summary(), separators=(",", ":")).encode() + b"\n\n"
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


def make_server(host, port, max_queue=10, map_period=1.0, quiet=False, verbose=False, engines=DEFAULT_ENGINES,
                comms=None):
    app = FleetServer(max_queue=max_queue, map_period=map_period, quiet=quiet, engines=engines, comms=comms)
    app.verbose = verbose
    httpd = Server((host, port), Handler)
    httpd.daemon_threads = True
    httpd.app = app
    return httpd, app


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0", help="Adresse (0.0.0.0 = alle Schnittstellen)")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--engines", default=DEFAULT_ENGINES,
                    help=f"Karten-Engines, erste = Primaer-Engine (Standard {DEFAULT_ENGINES}; bekannt: "
                         f"{', '.join(ENGINES)}); nicht ladbare werden mit Warnung uebersprungen")
    ap.add_argument("--max-queue", type=int, default=10,
                    help="Scans je Einsatzkraft in der Warteschlange; mehr -> aelteste verwerfen")
    ap.add_argument("--map-period", type=float, default=1.0, help="s zwischen Neuberechnungen der Karte je Engine")
    ap.add_argument("--status", type=float, default=2.0, help="s zwischen Statuszeilen (0 = aus)")
    ap.add_argument("--quiet", action="store_true", help="keine Ereignisse auf der Konsole")
    ap.add_argument("--verbose", action="store_true", help="jede HTTP-Anfrage protokollieren")
    add_comms_args(ap)
    args = ap.parse_args()

    httpd, app = make_server(args.host, args.port, args.max_queue, args.map_period, args.quiet, args.verbose,
                             engines=args.engines, comms=comms_options(args))
    app.start()
    th = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True)
    th.start()
    print(f"Fleet-Server auf http://{args.host}:{args.port}/  (pid {os.getpid()}, Engines "
          f"{', '.join(s.name for s in app.slots)}, Ende mit Strg+C)", flush=True)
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
                      f"| Waende {s['map'].get('walls', '-')} | {ag}", flush=True)
    except KeyboardInterrupt:
        print("\nBeende ...")
    finally:
        app.shutdown()
        httpd.shutdown()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
