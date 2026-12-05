#!/usr/bin/env python3
"""Sender fuer fleet_server.py: schickt jede Lidar-Umdrehung als JSON an den Karten-Server.

Unterkommando = Datenquelle aus fleet.sources.SOURCES (live, replay, sim, live3d); gemeinsame
Optionen --name, --server, --queue, --quiet, dazu die eigenen Optionen der Quelle (-h zeigt sie).

Windows (Python 3.13 mit pyserial; "python" im PATH ist evtl. eine andere Version):
    py -3.13 fleet_client.py live --name A --server http://192.168.0.10:8765          # COM-Port automatisch
    py -3.13 fleet_client.py live --name B --port COM5 --server http://192.168.0.10:8765
    py -3.13 fleet_client.py live --list-ports                                        # serielle Ports zeigen

Aufnahme in Echtzeit abspielen (braucht zusaetzlich numpy):
    py -3.13 fleet_client.py replay captures/scan_20261204_211110.csv --name A
    py -3.13 fleet_client.py replay captures/scan_20261204_211110.csv --name B --start 11.5 --speed 1

Live-Weg ohne Lidar ausprobieren (Aufnahme ueber rplidar_c1.ReplaySource statt serieller Schnittstelle):
    py -3.13 fleet_client.py live --name C --fake captures/scan_20261204_210651.csv --duration 8

Simulation / 3D-Halterung (siehe SIM.md, HARDWARE_3D.md):
    py -3.13 fleet_client.py sim -h
    py -3.13 fleet_client.py live3d -h

Funk (optional, alle Quellen; COMMS.md): --mic [--ptt|--vox], --mic-device N, --mic-list, --mic-file WAV
    py -3.13 fleet_client.py live --name A --mic                  # Sprechtaste F (umschalten, max 30 s)
    py -3.13 fleet_client.py sim --name S1 --mic --vox            # Sprachaktivierung
    py -3.13 fleet_client.py live --name C --fake captures/scan_20261204_210651.csv --mic-file funk.wav

Abhaengigkeiten: live nur Standardbibliothek + pyserial; neben fleet_client.py muessen rplidar_c1.py
und der Ordner fleet/ liegen. replay/--fake/sim zusaetzlich numpy.

Aufgabenteilung: der Sender schickt Rohwerte (Winkel in Grad, Distanz in mm, nur Punkte mit Echo,
in Messreihenfolge) plus Ende-Zeit und Dauer der Umdrehung auf SEINER Uhr (fleet/protocol.py).
Umrechnung nach x/y, Entfernungsfilter und Zeit je Punkt macht der Server - eine Stelle fuer alle
Konventionen. Nur die Quelle kennt die Umdrehungsnummern, darum baut sie die Zeitachse (live:
RevClock in fleet/sources/live.py). Der Server haengt jede Sitzung einmal an seine Uhr an, die Uhren
der Laptops muessen also nicht synchron sein.
"""
import argparse
import http.client
import json
import os
import socket
import sys
import threading
import time
from collections import deque
from urllib.parse import urlparse

from fleet.comms import client as comms
from fleet.protocol import Revolution, revolution_to_json
from fleet.sources import SOURCES, load_source

DEFAULT_SERVER = "http://127.0.0.1:8765"


class Sender:
    """Eigener Thread mit begrenzter Warteschlange: bei Netzproblemen werden die aeltesten
    Umdrehungen verworfen statt Verzoegerung aufzubauen. Haelt eine Keep-Alive-Verbindung.

    kind: "scan2d" / "scan3d"; meta: weitere Kopf-Felder (source, sim, world, mount, ...)."""

    def __init__(self, server, name, max_queue=5, max_batch=5, kind="scan2d", meta=None):
        u = urlparse(server if "//" in server else "http://" + server)
        self.host, self.port = u.hostname, u.port or 80
        self.name = name
        self.session = os.urandom(6).hex()
        self.head = {"agent": self.name, "session": self.session, "kind": kind, **(meta or {})}
        self.queue = deque()
        self.max_queue, self.max_batch = max_queue, max_batch
        self.cv = threading.Condition()
        self.conn = None
        self.sent = self.dropped = self.errors = 0
        self.last_reply = {}
        self.last_error = None
        self.rtt_ms = deque(maxlen=100)
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def put(self, rev, *old):
        """Eine Umdrehung einreihen: fleet.protocol.Revolution
        (alte Form put(seq, t_end, period, angle_deg, dist_mm) geht weiterhin)."""
        if not isinstance(rev, Revolution):
            rev = Revolution(rev, *old)
        scan = revolution_to_json(rev)
        with self.cv:
            self.queue.append(scan)
            while len(self.queue) > self.max_queue:
                self.queue.popleft()
                self.dropped += 1
            self.cv.notify()

    def close(self, timeout=2.0):
        """Rest der Warteschlange noch senden (hoechstens timeout s), dann beenden."""
        t0 = time.monotonic()
        while self.queue and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        self._stop = True
        with self.cv:
            self.cv.notify()
        self._thread.join(timeout=1.0)
        if self.conn:
            self.conn.close()

    def _connect(self):
        self.conn = http.client.HTTPConnection(self.host, self.port, timeout=5.0)
        self.conn.connect()
        self.conn.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def _run(self):
        while True:
            with self.cv:
                while not self.queue and not self._stop:
                    self.cv.wait(0.5)
                if self._stop and not self.queue:
                    return
                batch = [self.queue.popleft() for _ in range(min(self.max_batch, len(self.queue)))]
            now = time.time()
            for s in batch:
                s["sent"] = round(now, 6)
            body = json.dumps({**self.head, "scans": batch}, separators=(",", ":")).encode()
            try:
                if self.conn is None:
                    self._connect()
                t0 = time.perf_counter()
                self.conn.request("POST", "/api/scan", body, {"Content-Type": "application/json"})
                resp = self.conn.getresponse()
                data = resp.read()
                self.rtt_ms.append((time.perf_counter() - t0) * 1000.0)
                reply = json.loads(data) if data else {}
                if resp.status != 200:
                    self.errors += 1
                    self.dropped += len(batch)
                    self.last_error = f"HTTP {resp.status}: {reply.get('error', '')}"
                    if resp.status == 409:   # Name belegt: nicht endlos weiterfeuern
                        time.sleep(1.0)
                else:
                    self.sent += len(batch)
                    self.last_reply = reply
            except (OSError, http.client.HTTPException, ValueError) as e:
                self.errors += 1
                self.dropped += len(batch)
                self.last_error = f"{type(e).__name__}: {e}"
                if self.conn:
                    self.conn.close()
                self.conn = None
                time.sleep(0.5)    # Server weg? kurz warten, Warteschlange laeuft derweil ueber

    def status(self):
        r = self.last_reply
        pose = r.get("pose")
        p = f"({pose[0]:6.2f}, {pose[1]:6.2f}, {pose[2] * 57.29578:6.1f} Grad)" if pose else "(-)"
        rtt = f"{sorted(self.rtt_ms)[len(self.rtt_ms) // 2]:.1f} ms" if self.rtt_ms else "-"
        err = f" | Fehler {self.errors}: {self.last_error}" if self.errors else ""
        return (f"{self.name}: gesendet {self.sent}, verworfen {self.dropped} (Server {r.get('dropped', '-')}), "
                f"RTT {rtt} | {r.get('state') or '-'} {p}{err}")


def add_common_args(p):
    p.add_argument("--name", help="Name der Einsatzkraft (eindeutig je Laptop, Pflicht)")
    p.add_argument("--server", default=DEFAULT_SERVER, help=f"Server-Adresse (Standard {DEFAULT_SERVER})")
    p.add_argument("--queue", type=int, default=5, help="max. ungesendete Umdrehungen, aeltere werden verworfen")
    p.add_argument("--quiet", action="store_true", help="keine Statuszeile")
    comms.add_args(p)          # Funk (optional): --mic, --ptt/--vox, --mic-file, ...


def build_parser(argv):
    """Unterkommandos aus der Registry. Nur die gewaehlte Quelle wird importiert (der Live-Sender
    laeuft so ohne numpy); kann sie nicht geladen werden, bricht erst der Aufruf mit klarer Meldung ab."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="source", required=True, metavar="{" + ",".join(SOURCES) + "}")
    chosen = argv[0] if argv and argv[0] in SOURCES else None
    for name in SOURCES:
        cls, err = None, None
        if name == chosen:
            try:
                cls = load_source(name)
            except Exception as e:   # Modul fehlt / Abhaengigkeit fehlt
                err = f"{type(e).__name__}: {e}"
        p = sub.add_parser(name, help=f"Quelle '{name}' (Optionen: {name} -h)")
        add_common_args(p)
        if cls is not None:
            cls.add_args(p)
            p.set_defaults(source_cls=cls, load_error=None)
        else:
            p.set_defaults(source_cls=None, load_error=err)
    return ap


def run(src, sender, quiet=False, link=None):
    """Hauptschleife gemaess fleet/sources/base.py (link: Funk aus fleet/comms/client.py oder None)."""
    t_status = 0.0
    src.start()
    while not src.finished():
        for rev in src.poll():
            sender.put(rev)
        src.on_reply(sender.last_reply)
        if link is not None and link.poll():
            t_status = 0.0                       # Sprechtaste: Statuszeile sofort auffrischen
        if not quiet and time.monotonic() - t_status >= 1.0:
            t_status = time.monotonic()
            extra = src.status()
            line = sender.status() + (" | " + link.status() if link is not None else "") + (" | " + extra if extra else "")
            print("\r" + line[:170].ljust(170), end="", flush=True)
        if src.poll_interval > 0:
            time.sleep(src.poll_interval)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ap = build_parser(argv)
    args, unknown = ap.parse_known_args(argv)
    if args.source_cls is None:   # Optionen der Quelle sind unbekannt -> erst hier mit klarer Meldung abbrechen
        raise SystemExit(f"Quelle '{args.source}' nicht verfuegbar ({SOURCES[args.source]}): "
                         f"{args.load_error or 'Modul fehlt'}")
    if unknown:
        ap.error(f"unbekannte Argumente: {' '.join(unknown)}")
    if args.mic_list:
        return comms.list_devices()
    if not args.name:
        ap.error("--name fehlt")
    src = args.source_cls(args)
    meta = {"source": getattr(src, "name", args.source), "sim": bool(getattr(src, "sim", False))}
    meta.update(src.meta() or {})
    sender = Sender(args.server, args.name, max_queue=max(1, args.queue), kind=src.kind, meta=meta)
    print(f"Sende als '{args.name}' ({src.kind}, Quelle {meta['source']}) an {args.server} "
          f"(Sitzung {sender.session})", flush=True)
    link = comms.MicLink.from_args(args, args.server, args.name, sender.session)
    try:
        if link is not None:
            link.start()                         # vor src.start(): gemeinsamer Tastatur-Leser mit der Sim
        run(src, sender, args.quiet, link)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            src.close()
        finally:
            if link is not None:
                link.close()
            sender.close()
            print("\n" + sender.status(), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
