#!/usr/bin/env python3
"""Entwicklungsserver fuer dashboard.html mit glaubhaften Fake-Daten (ohne Lidar, ohne fleet_server).

Bedient die Schnittstelle aus SERVER.md + ARCHITECTURE.md ("Server -> Dashboard (Erweiterungen)"):
    /                      dashboard.html (bei jedem Aufruf frisch gelesen)
    /api/state             Zustand (agents, events, map, stats, engines, sim)
    /api/stream?hz=5       Server-Sent Events: "state" und "map" (je Engine)
    /api/map[?engine=2d]   Grundriss eines Bueros (Waende, Kanten, Durchgaenge, Punkte, Raster-PNG)
    /api/map.png           Paletten-PNG (= /api/2d/map.png)
    /api/map?engine=3d     Metadaten der Punktwolke
    /api/3d/points.bin     Float32-LE xyz, synthetischer Raum (~100k Punkte, waechst mit der Zeit)
    /api/comms             Funk (COMMS.md): fruehere Funksprueche mit Transkript + alle 30 s ein neuer, der live
                           laeuft ("spricht"), danach "wird transkribiert", dann Text
    /api/comms/<id>.wav    synthetisches sprachaehnliches Signal (fleet/comms/audio.py)
    /api/comms/live        Live-Mithoeren (Stuecke in Echtzeit)

Drei Kraefte bewegen sich: "Trupp-A" (Lidar live, faellt nach --drop-after s aus -> Kein Signal),
"Trupp-B" (Simulation mit wahrer Position) und "Stativ-3D" (3D-Halterung mit Gelenkwinkeln).

    python3 dashboard_mock.py --port 8790
    python3 dashboard_mock.py --port 8790 --legacy     # nur die bisherigen Felder (Rueckwaertskompatibilitaet)
    python3 dashboard_mock.py --port 8790 --no3d       # ohne 3D-Engine
    python3 dashboard_mock.py --port 8790 --empty      # niemand verbunden (Leerzustand)
    python3 dashboard_mock.py --port 8790 --no-comms   # ohne Funk (aelterer Server)

Bildschirmfoto (Edge headless aus WSL; ?log=funk oeffnet den Reiter Funk, Funkspruch laeuft 3..10 s nach Start):
    "/mnt/c/Program Files (x86)/Microsoft/Edge/Application/msedge.exe" --headless=new --disable-gpu
        --hide-scrollbars --window-size=1600,1000 --virtual-time-budget=6000
        --screenshot='<Projektordner als Windows-Pfad>\\captures\\dashboard_funk.png' 'http://127.0.0.1:8790/?poll=1&log=funk'

Nur Standardbibliothek; numpy wird benutzt, wenn vorhanden (schnellere Punktwolke).
"""
import argparse
import json
import math
import os
import random
import struct
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

try:
    import numpy as np
except ImportError:          # laeuft auch ohne numpy
    np = None

from fleet.comms import audio as funk_audio   # nur Standardbibliothek

HERE = os.path.dirname(os.path.abspath(__file__))
RES = 0.05
WALL_H = 2.6

# ---------------------------------------------------------------- Grundriss (Meter) --------
# Buero 20 x 12 m: Flur y 5..7, oben drei Raeume, unten zwei; Eingang in der Westwand.
DOOR_W = 0.9


def wall_with_gaps(x1, y1, x2, y2, gaps):
    """Wand von (x1,y1) nach (x2,y2) mit Tueroeffnungen (Mitte als Abstand vom Anfang)."""
    L = math.hypot(x2 - x1, y2 - y1)
    ux, uy = (x2 - x1) / L, (y2 - y1) / L
    walls, doors, s = [], [], 0.0
    for g in sorted(gaps):
        a, b = g - DOOR_W / 2, g + DOOR_W / 2
        walls.append((x1 + ux * s, y1 + uy * s, x1 + ux * a, y1 + uy * a))
        doors.append((x1 + ux * a, y1 + uy * a, x1 + ux * b, y1 + uy * b))
        s = b
    walls.append((x1 + ux * s, y1 + uy * s, x2, y2))
    return walls, doors


def build_plan():
    walls, doors = [], []
    for spec in [
        ((0, 0, 20, 0), []), ((0, 12, 20, 12), []), ((20, 0, 20, 12), []),
        ((0, 0, 0, 12), [6.0]),                          # Eingang West
        ((0, 7, 20, 7), [3.5, 10.0, 16.5]),              # Flur oben
        ((0, 5, 20, 5), [5.0, 15.0]),                    # Flur unten
        ((7, 7, 7, 12), []), ((13, 7, 13, 12), []), ((10, 0, 10, 5), []),
    ]:
        w, d = wall_with_gaps(*spec[0], spec[1])
        walls += w
        doors += d
    # Moebel als kurze Kanten (Rechtecke)
    furniture = [(1.0, 1.0, 1.6, 0.8), (3.2, 1.0, 1.6, 0.8), (1.0, 3.0, 1.6, 0.8), (8.6, 0.4, 0.5, 1.2),
                 (12.0, 2.0, 2.4, 1.2), (17.5, 0.5, 1.8, 0.6), (2.0, 9.0, 3.0, 1.2), (9.0, 10.5, 2.0, 0.8),
                 (15.0, 9.5, 1.2, 1.2)]
    edges = []
    for (x, y, w, h) in furniture:
        edges += [(x, y, x + w, y), (x + w, y, x + w, y + h), (x + w, y + h, x, y + h), (x, y + h, x, y)]
    long_walls = [s for s in walls if math.hypot(s[2] - s[0], s[3] - s[1]) >= 1.2]
    short = [s for s in walls if math.hypot(s[2] - s[0], s[3] - s[1]) < 1.2]
    return long_walls, short + [e for e in edges if math.hypot(e[2] - e[0], e[3] - e[1]) < 1.2], \
        doors, walls + edges, furniture


WALLS, EDGES, DOORS, ALL_SEGS, FURNITURE = build_plan()
# lange Moebelkanten zaehlen als Kanten
EDGES += [e for e in ALL_SEGS[len(ALL_SEGS) - 4 * len(FURNITURE):] if math.hypot(e[2] - e[0], e[3] - e[1]) >= 1.2]


def sample_segments(segs, step=0.05, noise=0.012, seed=1):
    rnd = random.Random(seed)
    pts = []
    for (x1, y1, x2, y2) in segs:
        L = math.hypot(x2 - x1, y2 - y1)
        n = max(1, int(L / step))
        for i in range(n + 1):
            f = i / n
            pts.append((x1 + (x2 - x1) * f + rnd.gauss(0, noise), y1 + (y2 - y1) * f + rnd.gauss(0, noise)))
    return pts


OBST = sample_segments(ALL_SEGS)

# Raster: Ursprung oben links, Norden oben
R_X0, R_YTOP = -0.5, 12.5
R_W, R_H = int(21 / RES), int(13 / RES)


def explored(x, y):
    """Abgesuchter Bereich: alles im Gebaeude ausser dem Nordost-Raum (nur bis zur Tuer)."""
    if not (0 < x < 20 and 0 < y < 12):
        return False
    if x > 13 and y > 7:
        return math.hypot(x - 16.5, y - 7) < 2.6
    return True


def build_png():
    grid = bytearray(R_W * R_H)
    for r in range(R_H):
        y = R_YTOP - (r + 0.5) * RES
        row = r * R_W
        for c in range(R_W):
            x = R_X0 + (c + 0.5) * RES
            if explored(x, y):
                grid[row + c] = 1
    for (x, y) in OBST:
        c, r = int((x - R_X0) / RES), int((R_YTOP - y) / RES)
        if 0 <= c < R_W and 0 <= r < R_H and (explored(x, y) or explored(x + .1, y + .1) or explored(x - .1, y - .1)):
            grid[r * R_W + c] = 2
    raw = b"".join(b"\x00" + bytes(grid[r * R_W:(r + 1) * R_W]) for r in range(R_H))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", R_W, R_H, 8, 3, 0, 0, 0))
            + chunk(b"PLTE", bytes([0, 0, 0, 26, 34, 44, 240, 200, 40])) + chunk(b"tRNS", bytes([0, 255, 255]))
            + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


# ---------------------------------------------------------------- 3D-Punktwolke -----------
def build_cloud(n_target=100_000, seed=7):
    """Raum Suedwest (x 0..10, y 0..5) mit Boden, Decke, Waenden, Tuer, Tischen, Schrank + Blick in den Flur.
    Liefert eine gemischte Liste von Punkten (x, y, z); ein Praefix davon = Teilstand."""
    rnd = random.Random(seed)
    pts = []
    U, G = rnd.uniform, rnd.gauss

    def add(n, f):
        for _ in range(n):
            pts.append(f())

    k = n_target / 100_000
    add(int(28000 * k), lambda: (U(0.05, 9.95), U(0.05, 4.95), G(0, 0.008)))                 # Boden
    add(int(18000 * k), lambda: (U(0.05, 9.95), U(0.05, 4.95), WALL_H + G(0, 0.01)))         # Decke

    def wall_pt(x1, y1, x2, y2, door=None):
        while True:
            f, z = U(0, 1), U(0, WALL_H)
            x, y = x1 + (x2 - x1) * f, y1 + (y2 - y1) * f
            if door and abs(math.hypot(x - x1, y - y1) - door) < DOOR_W / 2 and z < 2.1:
                continue
            nx, ny = -(y2 - y1), (x2 - x1)
            L = math.hypot(nx, ny)
            e = G(0, 0.01)
            return (x + nx / L * e, y + ny / L * e, z)
    add(int(9000 * k), lambda: wall_pt(0, 0, 10, 0))
    add(int(9000 * k), lambda: wall_pt(0, 5, 10, 5, door=5.0))
    add(int(4500 * k), lambda: wall_pt(0, 0, 0, 5))
    add(int(4500 * k), lambda: wall_pt(10, 0, 10, 5))

    def box(x, y, w, d, z0, z1, n):
        area = [w * d, w * d, w * (z1 - z0), w * (z1 - z0), d * (z1 - z0), d * (z1 - z0)]
        tot = sum(area)
        for face, a in enumerate(area):
            for _ in range(int(n * a / tot)):
                u, v = U(0, 1), U(0, 1)
                if face == 0: p = (x + u * w, y + v * d, z1)
                elif face == 1: p = (x + u * w, y + v * d, z0)
                elif face == 2: p = (x + u * w, y, z0 + v * (z1 - z0))
                elif face == 3: p = (x + u * w, y + d, z0 + v * (z1 - z0))
                elif face == 4: p = (x, y + u * d, z0 + v * (z1 - z0))
                else: p = (x + w, y + u * d, z0 + v * (z1 - z0))
                pts.append((p[0] + G(0, .006), p[1] + G(0, .006), p[2] + G(0, .006)))
    for (x, y, w, d) in [(1.0, 1.0, 1.6, 0.8), (3.2, 1.0, 1.6, 0.8), (1.0, 3.0, 1.6, 0.8)]:
        box(x, y, w, d, 0.72, 0.75, int(2200 * k))                                        # Tischplatten
        for (lx, ly) in [(x + .05, y + .05), (x + w - .1, y + .05), (x + .05, y + d - .1), (x + w - .1, y + d - .1)]:
            box(lx, ly, .05, .05, 0, .72, int(120 * k))
        box(x + w / 2 - .25, y - .55, .5, .5, 0, .48, int(700 * k))                         # Stuhl
        box(x + w / 2 - .25, y - .55, .5, .06, .48, .95, int(350 * k))
    box(8.6, 0.4, 0.5, 1.2, 0, 1.9, int(4500 * k))                                         # Schrank
    box(6.0, 3.6, 1.8, 0.9, 0, 0.85, int(2500 * k))                                        # Sideboard
    box(6.3, 3.8, 0.5, 0.4, 0.85, 1.25, int(500 * k))                                      # Geraet darauf
    # Blick durch die Tuer in den Flur
    add(int(2500 * k), lambda: (U(4.2, 5.8), U(5.0, 7.0), G(0, 0.01)))
    add(int(1800 * k), lambda: wall_pt(3.0, 7.0, 7.0, 7.0, door=0.5))
    rnd.shuffle(pts)
    return pts


def cloud_bytes(pts):
    if np is not None:
        return np.asarray(pts, dtype="<f4").tobytes()
    return b"".join(struct.pack("<3f", *p) for p in pts)


# ---------------------------------------------------------------- Bewegung ----------------
class Path:
    def __init__(self, pts, speed, pause=None):
        self.pts, self.speed = pts + [pts[0]], speed
        self.cum = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.cum.append(self.cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.pause = pause or 0.0

    def at(self, t):
        L = self.cum[-1]
        cycle = L / self.speed + self.pause
        tt = t % cycle
        s = min(tt * self.speed, L - 1e-6)
        for i in range(len(self.pts) - 1):
            if self.cum[i + 1] >= s:
                a, b = self.pts[i], self.pts[i + 1]
                seg = self.cum[i + 1] - self.cum[i]
                f = (s - self.cum[i]) / seg if seg else 0
                x, y = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
                theta = math.atan2(-(b[0] - a[0]), b[1] - a[1])     # 0 = +y, mathematisch positiv
                return x, y, theta
        return self.pts[0][0], self.pts[0][1], 0.0


AGENTS = [
    {"name": "Trupp-A", "kind": "scan2d", "source": "live", "sim": False, "start": 0,
     "path": Path([(1.0, 6.0), (3.5, 6.0), (3.5, 9.5), (5.5, 10.5), (3.5, 8.0), (10.0, 6.0), (10.0, 9.0),
                   (11.5, 10.5), (10.0, 6.2), (16.5, 6.0), (16.5, 8.5), (16.5, 6.0)], 0.55)},
    {"name": "Trupp-B", "kind": "scan2d", "source": "sim", "sim": True, "world": "office", "start": 4,
     "path": Path([(2.0, 5.8), (15.0, 6.2), (15.0, 3.5), (12.5, 1.2), (18.5, 3.0), (15.0, 4.2), (15.0, 6.0),
                   (8.0, 5.9)], 0.65)},
    {"name": "Stativ-3D", "kind": "scan3d", "source": "live3d", "sim": False, "start": 9,
     "path": Path([(5.0, 2.6), (6.5, 2.0), (5.5, 1.6)], 0.12, pause=20)},
]


# ---------------------------------------------------------------- Funk --------------------
# Fruehere Funksprueche: (Sekunde seit Serverstart, Kraft, Dauer s, Transkript; None = keine Erkennung)
FUNK_HISTORY = [
    (12.0, "Trupp-A", 3.4, "Trupp A an Einsatzleitung, sind am Eingang West, gehen jetzt rein."),
    (96.5, "Trupp-B", 4.1, "Einsatzleitung von Trupp B, verstanden, folgen über den Flur Richtung Osten."),
    (233.0, "Stativ-3D", 2.3, "Stativ steht im Raum Südwest, Aufnahme läuft."),
    (418.2, "Trupp-A", 5.8, "Raum drei abgesucht, keine Personen. Tür zum Nordostraum ist verschlossen, brauchen Werkzeug."),
    (561.7, "Trupp-B", 0.9, ""),
    (690.4, "Trupp-B", 3.0, "Flur Erdgeschoss frei, Sicht gut, kein Rauch."),
]
# Neue Funksprueche waehrend das Mock laeuft: alle FUNK_CYCLE s, Beginn FUNK_START s nach Start
FUNK_CYCLE, FUNK_START, FUNK_STT = 30.0, 3.0, 2.5
FUNK_LIVE = [
    ("Trupp-B", 7.0, "Trupp B an Einsatzleitung, stehen vor dem Nordostraum, Tür ist offen, gehen rein."),
    ("Stativ-3D", 4.5, "Stativ wird umgesetzt in den Flur, kurze Unterbrechung der Aufnahme."),
    ("Trupp-B", 5.5, "Nordostraum abgesucht, eine Person gefunden, ansprechbar, bringen sie raus."),
]
CHUNK_S = 0.25


class Funk:
    # Fake-Funk fuer das Dashboard (gleiche Felder wie fleet/comms/hub.py)

    def __init__(self, mock):
        self.m = mock
        self._wav = {}
        self.lock = threading.Lock()

    def items(self):
        m = self.m
        base = m.t0 - m.uptime0
        rt = m.now() - m.t0
        out = []
        for i, (at, agent, dur, text) in enumerate(FUNK_HISTORY):
            if at > m.uptime0:
                continue
            out.append({"id": i + 1, "agent": agent, "start": round(base + at, 3), "duration_s": dur, "status": "fertig",
                        "mode": "ptt", "rate": 16000, "transcript": text, "transcript_status": "fertig",
                        "language": "de", "url": f"/api/comms/{i + 1}.wav", "file": None, "chunks": int(dur / CHUNK_S) + 1,
                        "gaps_s": 0.0, "incomplete": False, "end_reason": "ende", "level_dbfs": -21.5})
        k = 0
        while FUNK_START + k * FUNK_CYCLE <= rt and k < 500:
            agent, dur, text = FUNK_LIVE[k % len(FUNK_LIVE)]
            t_s = FUNK_START + k * FUNK_CYCLE
            el = rt - t_s
            live = el < dur
            tid = 100 + k
            it = {"id": tid, "agent": agent, "start": round(m.t0 + t_s, 3), "duration_s": round(min(el, dur), 2),
                  "status": "live" if live else "fertig", "mode": "ptt", "rate": 16000, "transcript": None,
                  "transcript_status": "keine" if live else "wartet", "language": None,
                  "url": f"/api/comms/{tid}.wav", "file": None, "chunks": int(min(el, dur) / CHUNK_S),
                  "gaps_s": 0.0, "incomplete": False, "end_reason": None if live else "ende", "level_dbfs": -20.0,
                  "_live_k": k, "_end": m.t0 + t_s + dur}
            if not live and el >= dur + FUNK_STT:
                it.update(transcript=text, transcript_status="fertig", language="de")
            out.append(it)
            k += 1
        return out

    def public(self, it):
        return {k: v for k, v in it.items() if not k.startswith("_")}

    def speaking(self, items=None):
        return [{"agent": it["agent"], "id": it["id"], "start": it["start"], "duration_s": round(it["duration_s"], 1),
                 "mode": "ptt"} for it in (items or self.items()) if it["status"] == "live"]

    def version(self, items):
        return sum(1 + (it["status"] == "fertig") + (it["transcript_status"] == "fertig") for it in items)

    def summary(self):
        items = self.items()
        return {"enabled": True, "version": self.version(items), "count": len(items),
                "last_id": items[-1]["id"] if items else None, "speaking": self.speaking(items),
                "transcriber": {"name": "whisper", "status": "bereit", "detail": "Whisper (faster-whisper, small)"},
                "save": True, "keep_days": 30, "live_next": self.live_next(), "stats": {}}

    def list(self):
        items = self.items()
        return {"version": self.version(items), "count": len(items), "items": [self.public(i) for i in reversed(items)],
                "speaking": self.speaking(items), "transcriber": self.summary()["transcriber"], "live_next": self.live_next()}

    def pcm(self, tid):
        with self.lock:
            if tid not in self._wav:
                it = next((i for i in self.items() if i["id"] == tid), None)
                if it is None:
                    return None
                dur = FUNK_LIVE[it["_live_k"] % len(FUNK_LIVE)][1] if "_live_k" in it else it["duration_s"]
                self._wav[tid] = funk_audio.synth_speechlike(dur, seed=tid)
            return self._wav[tid]

    def wav(self, tid):
        it = next((i for i in self.items() if i["id"] == tid), None)
        if it is None:
            return None
        pcm = self.pcm(tid)
        if it["status"] == "live":
            pcm = pcm[: int(it["duration_s"] * 16000) * 2]
        return funk_audio.wav_bytes(pcm)

    def _chunks(self):
        # alle bis jetzt "gesendeten" Live-Stuecke: (n, item, i, letztes)
        out = []
        for it in self.items():
            if "_live_k" not in it:
                continue
            k = it["_live_k"]
            dur = FUNK_LIVE[k % len(FUNK_LIVE)][1]
            n_all = int(math.ceil(dur / CHUNK_S))
            n_now = min(n_all, int(it["duration_s"] / CHUNK_S + 1e-6) + (0 if it["status"] == "live" else 1))
            for i in range(n_now):
                out.append((k * 1000 + i + 1, it, i, i == n_all - 1))
        return out

    def live_next(self):
        ch = self._chunks()
        return ch[-1][0] if ch else 0

    def live(self, since, wait):
        if since is None or since < 0:
            return {"next": self.live_next(), "reset": False, "chunks": []}
        t_end = time.time() + min(max(wait, 0), 2)
        while True:
            new = [c for c in self._chunks() if c[0] > since]
            if new or time.time() >= t_end:
                break
            time.sleep(0.05)
        out = []
        for n, it, i, last in new[-40:]:
            pcm = self.pcm(it["id"])
            a, b = int(i * CHUNK_S * 16000) * 2, int((i + 1) * CHUNK_S * 16000) * 2
            out.append({"n": n, "id": it["id"], "agent": it["agent"], "off": a // 2, "rate": 16000, "end": last,
                        "pcm": __import__("base64").b64encode(pcm[a:b]).decode()})
        return {"next": max([since] + [c["n"] for c in out]), "reset": False, "chunks": out}

    def events(self):
        ev = []
        for it in self.items():
            if it["status"] != "fertig":
                continue
            end = it.get("_end", it["start"] + it["duration_s"])
            ev.append((end + 0.1, f"{it['agent']}: Funkspruch {str(round(it['duration_s'], 1)).replace('.', ',')} s"))
            if it["transcript"]:
                ev.append((end + (FUNK_STT if "_live_k" in it else 1.8), f'{it["agent"]} (Funk): "{it["transcript"]}"'))
        return [(t, text) for t, text in ev if t <= self.m.now()]


# ---------------------------------------------------------------- Zustand -----------------
class Mock:
    def __init__(self, args):
        self.args = args
        self.t0 = time.time()
        self.uptime0 = args.start_offset          # so tun, als liefe der Server schon eine Weile
        self.png = build_png()
        self.cloud = build_cloud(args.points)
        self._cloud_cache = {}
        self.lock = threading.Lock()
        self.funk = None if (args.legacy or args.no_comms or args.empty) else Funk(self)

    def now(self):
        return time.time()

    def run_s(self):
        return self.now() - self.t0 + self.uptime0

    def map2d_version(self):
        return 3 + int(self.run_s() // 10)

    def map3d_version(self):
        return 41 + int((self.now() - self.t0) // 15)     # waechst ab Mock-Start alle 15 s

    def cloud_part(self, version):
        frac = min(1.0, 0.55 + 0.05 * (version - 41))
        n = int(len(self.cloud) * frac)
        with self.lock:
            if version not in self._cloud_cache:
                self._cloud_cache = {version: cloud_bytes(self.cloud[:n])}
            return self._cloud_cache[version], n

    def agent_state(self, spec, i):
        t_al = self.run_s() - spec["start"]        # Sekunden seit Verbindung dieser Kraft
        now = self.now()
        dropped_at = self.args.drop_after if spec["name"] == "Trupp-A" else None
        t_eff = min(t_al, dropped_at + self.uptime0) if dropped_at is not None else t_al
        x, y, th = spec["path"].at(t_eff)
        age = (t_al - t_eff) + 0.05 + 0.05 * (math.sin(now * 3 + i) + 1)
        online = age < 3
        state = "VERFOLGT"
        if t_al < 4:
            state = "WARTET"
        elif spec["name"] == "Trupp-B" and 30 < t_al % 60 < 38:
            state = "UNSICHER"
        elif spec["name"] == "Trupp-A" and 25 < t_al % 90 < 29:
            state = "UNSICHER"
        seq = int(t_eff * 10)
        a = {
            "name": spec["name"], "state": state,
            "pose": None if state == "WARTET" else
            {"x": round(x, 3), "y": round(y, 3), "theta": round(th, 4), "theta_deg": round(math.degrees(th), 1)},
            "seq": seq, "t": round(now - age, 3), "last_seen": round(now - age, 3), "age_s": round(age, 1),
            "online": online, "received": seq, "processed": seq - (2 if i == 1 else 0),
            "dropped": 2 if i == 1 else 0, "rejected": 0, "empty": 0, "queue": 0, "period_ms": 91.4 + i,
            "latency_ms": {"server_median": 17.1 + 4 * i, "server_p95": 30.8, "server_max": 483.5,
                           "e2e_median": 17.5, "e2e_p95": 31.9, "e2e_max": 484.0,
                           "lag_median": 15.4 + 6 * i + 3 * math.sin(now / 3 + i)},
        }
        if not self.args.legacy:
            a.update({"kind": spec["kind"], "source": spec["source"], "sim": spec["sim"],
                      "world": spec.get("world"), "joints": None, "truth": None, "truth_error_m": None})
            if spec["kind"] == "scan3d":
                pan = ((now * 36) % 360) - 180
                tilt = 90 + 80 * math.sin(now * 0.7)
                a["joints"] = [round(pan, 1), round(tilt, 1)]
            if spec["sim"] and a["pose"]:
                ex = 0.08 * math.sin(now * 0.4) + (0.25 if state == "UNSICHER" else 0.0)
                ey = 0.06 * math.cos(now * 0.31)
                tx, ty, tth = x + ex, y + ey, th + 0.03 * math.sin(now * 0.2)
                a["truth"] = {"x": round(tx, 3), "y": round(ty, 3), "theta": round(tth, 4),
                              "theta_deg": round(math.degrees(tth), 1)}
                a["truth_error_m"] = round(math.hypot(ex, ey), 3)
        return a

    def events(self):
        base = self.t0 - self.uptime0
        ev = []

        def add(dt, text, src="server"):
            if base + dt <= self.now():
                ev.append({"id": len(ev) + 1, "t": round(base + dt, 3), "src": src, "text": text})
        engines = "2d" if (self.args.no3d or self.args.legacy) else "2d, 3d"
        add(0.2, f"Server gestartet, Engines: {engines}")
        if self.args.empty:
            return ev
        add(0.5, "Trupp-A: verbunden (Sitzung 3f9a1c0b)")
        add(3.0, "Trupp-A: legt die Karte an", "engine")
        add(4.4, "Trupp-B: verbunden (Simulation, Welt office)")
        add(8.1, "Trupp-B: eingeordnet (88 % Übereinstimmung)", "engine")
        add(9.2, "Stativ-3D: verbunden (3D-Halterung)")
        add(13.4, "Stativ-3D: eingeordnet (93 % Übereinstimmung)", "engine")
        add(40.0, "Simulation: Welt office zur Karte ausgerichtet (Restfehler 0,08 m)", "server")
        k = 0
        while 4 + 30 + 60 * k < self.run_s() and k < 40:
            add(4 + 30 + 60 * k, "Trupp-B: Position unsicher", "engine")
            add(4 + 38 + 60 * k, "Trupp-B: wieder verfolgt", "engine")
            k += 1
        add(self.uptime0 + self.args.drop_after + 3, "Trupp-A: kein Signal seit 3 s")
        if self.funk:
            for t, text in self.funk.events():
                ev.append({"id": 0, "t": round(t, 3), "src": "comms", "text": text})
        ev.sort(key=lambda e: e["t"])
        for i, e in enumerate(ev):
            e["id"] = i + 1
        return ev[-30:]

    def map_meta(self):
        return {"version": self.map2d_version(), "walls": len(WALLS), "edges": len(EDGES), "doors": len(DOORS),
                "points": len(OBST), "wall_length_m": round(sum(math.hypot(s[2] - s[0], s[3] - s[1]) for s in WALLS), 1),
                "updated": round(self.now() - (self.run_s() % 10), 3), "walls_ms": 47.0, "build_ms": 52.6,
                "copy_ms": 17.9, "json_kb": 14.9, "png_kb": round(len(self.png) / 1024, 1)}

    def map3d_meta(self):
        v = self.map3d_version()
        _, n = self.cloud_part(v)
        return {"version": v, "engine": "3d", "count": n, "voxel": 0.05}

    def state(self):
        now = self.now()
        agents = [] if self.args.empty else \
            [self.agent_state(s, i) for i, s in enumerate(AGENTS) if self.run_s() > s["start"] + 0.3]
        st = {
            "server_time": round(now, 3), "uptime_s": round(self.run_s(), 1), "version": int(self.run_s() * 5),
            "agents": agents, "events": self.events(), "map": self.map_meta(),
            "stats": {"received": sum(a["received"] for a in agents), "processed": sum(a["processed"] for a in agents),
                      "dropped": sum(a["dropped"] for a in agents), "rejected": 0, "errors": 0, "last_error": None,
                      "queue_depth": 0, "max_queue": 10,
                      "ms_per_scan": {"median": 15.4, "p95": 30.0, "max": 130.4, "mean": 18.8, "max_total": 130.4},
                      "worker_load": 0.256 + 0.05 * math.sin(now / 5), "map_build_ms": 26.6},
        }
        if not self.args.legacy:
            st["engines"] = [{"name": "2d", "title": "2D-Lage", "view": "2d", "kinds": ["scan2d", "scan3d"],
                              "map": dict(self.map_meta(), engine="2d")}]
            if not self.args.no3d:
                st["engines"].append({"name": "3d", "title": "3D-Raum", "view": "3d", "kinds": ["scan3d"],
                                      "map": self.map3d_meta()})
            if self.funk:
                st["comms"] = self.funk.summary()
            sim_on = any(a.get("sim") and a["online"] for a in agents)
            st["sim"] = {"active": sim_on, "worlds": ["office"] if sim_on else [], "aligned": True, "align_rms_m": 0.08}
        return st

    def map2d(self, points=True):
        v = self.map2d_version()
        r = lambda s: [round(c, 3) for c in s]
        m = {"version": v, "engine": "2d", "engine_version": v * 40, "t": round(self.now(), 3),
             "walls": [r(s) for s in WALLS], "edges": [r(s) for s in EDGES], "doors": [r(s) for s in DOORS],
             "wall_length_m": self.map_meta()["wall_length_m"],
             "raster": {"url": f"/api/map.png?v={v}", "origin": [R_X0, R_YTOP], "res": RES, "width": R_W,
                        "height": R_H, "values": {"0": "unbekannt", "1": "frei", "2": "belegt"}}}
        if points:
            m["points"] = [round(c, 2) for p in OBST for c in p]
        return m

    def map3d(self):
        v = self.map3d_version()
        _, n = self.cloud_part(v)
        poses = {}
        for i, s in enumerate(AGENTS):
            if s["kind"] == "scan3d" and self.run_s() > s["start"]:
                a = self.agent_state(s, i)
                if a["pose"]:
                    poses[s["name"]] = {"pose": [a["pose"]["x"], a["pose"]["y"], a["pose"]["theta"]],
                                        "height": 1.2, "scans": a["processed"]}
        return {"version": v, "engine": "3d", "engine_version": v * 60, "t": round(self.now(), 3), "voxel": 0.05,
                "count": n, "bounds": [-0.05, -0.05, -0.03, 10.05, 7.05, WALL_H + 0.03],
                "points": {"url": f"/api/3d/points.bin?v={v}", "format": "float32-xyz-le", "count": n},
                "agents": poses}


# ---------------------------------------------------------------- HTTP --------------------
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    mock = None

    def log_message(self, fmt, *a):
        if self.mock.args.verbose:
            super().log_message(fmt, *a)

    def send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def json(self, obj):
        self.send(200, json.dumps(obj, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8")

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        m = self.mock
        p = u.path
        if p in ("/", "/dashboard.html"):
            with open(os.path.join(HERE, "dashboard.html"), "rb") as f:
                return self.send(200, f.read(), "text/html; charset=utf-8")
        if p == "/api/state":
            return self.json(m.state())
        if p == "/api/map":
            eng = q.get("engine", ["2d"])[0]
            if eng == "3d" and not (m.args.legacy or m.args.no3d):
                return self.json(m.map3d())
            if eng == "2d":
                return self.json(m.map2d(points=q.get("points", ["1"])[0] != "0"))
            return self.send(404, b'{"error": "engine unbekannt"}', "application/json")
        if p in ("/api/map.png", "/api/2d/map.png"):
            return self.send(200, m.png, "image/png")
        if p == "/api/3d/points.bin" and not (m.args.legacy or m.args.no3d):
            data, _ = m.cloud_part(m.map3d_version())
            return self.send(200, data, "application/octet-stream")
        if p == "/api/stream":
            return self.stream(float(q.get("hz", ["5"])[0]))
        if p.startswith("/api/comms") and m.funk:
            sub = p[len("/api/comms"):].strip("/")
            if sub == "":
                return self.json(m.funk.list())
            if sub == "state":
                return self.json(m.funk.summary())
            if sub == "live":
                since = int(q["since"][0]) if "since" in q else None
                return self.json(m.funk.live(since, float(q.get("wait", ["1"])[0])))
            if sub.endswith(".wav") and sub[:-4].isdigit():
                data = m.funk.wav(int(sub[:-4]))
                if data:
                    return self.send(200, data, "audio/wav")
        self.send(404, b"not found", "text/plain")

    def stream(self, hz):
        m = self.mock
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        last = {"2d": m.map2d_version(), "3d": m.map3d_version()}
        last_comms = None
        try:
            while True:
                st = m.state()
                self.wfile.write(b"event: state\ndata: " + json.dumps(st, ensure_ascii=False).encode() + b"\n\n")
                for eng, cur, meta in (("2d", m.map2d_version(), m.map_meta()),
                                       ("3d", m.map3d_version(), None)):
                    if cur != last[eng] and not (eng == "3d" and (m.args.legacy or m.args.no3d)):
                        last[eng] = cur
                        payload = dict(meta or m.map3d_meta(), engine=eng)
                        if m.args.legacy:
                            payload.pop("engine", None)
                        self.wfile.write(b"event: map\ndata: " + json.dumps(payload).encode() + b"\n\n")
                if m.funk:
                    c = m.funk.summary()
                    if c["version"] != last_comms:
                        last_comms = c["version"]
                        self.wfile.write(b"event: comms\ndata: " + json.dumps(c, ensure_ascii=False).encode() + b"\n\n")
                self.wfile.flush()
                time.sleep(1.0 / max(0.5, min(hz, 20)))
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8790)
    ap.add_argument("--legacy", action="store_true", help="nur bisherige Felder (ohne engines/sim/kind/...)")
    ap.add_argument("--no3d", action="store_true", help="ohne 3D-Engine")
    ap.add_argument("--empty", action="store_true", help="keine Einsatzkraft (Leerzustand)")
    ap.add_argument("--no-comms", action="store_true", help="ohne Funk (aelterer Server)")
    ap.add_argument("--drop-after", type=float, default=40.0, help="s nach Start, dann faellt Trupp-A aus")
    ap.add_argument("--start-offset", type=float, default=754.0, help="s, so lange laeuft der Server angeblich schon")
    ap.add_argument("--points", type=int, default=100_000, help="Punkte der 3D-Wolke (Endstand)")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    t = time.time()
    Handler.mock = Mock(args)
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.daemon_threads = True
    print(f"Mock bereit in {time.time() - t:.1f} s: http://127.0.0.1:{args.port}/  "
          f"(3D: http://127.0.0.1:{args.port}/?view=3d)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
