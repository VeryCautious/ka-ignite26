#!/usr/bin/env python3
"""Sender fuer fleet_server.py: schickt jede Lidar-Umdrehung als JSON an den Karten-Server.

Windows (Python 3.13 mit pyserial; "python" im PATH ist evtl. eine andere Version):
    py -3.13 fleet_client.py live --name A --server http://192.168.0.10:8765          # COM-Port automatisch
    py -3.13 fleet_client.py live --name B --port COM5 --server http://192.168.0.10:8765
    py -3.13 fleet_client.py live --list-ports                                        # serielle Ports zeigen

Aufnahme in Echtzeit abspielen (braucht zusaetzlich numpy):
    py -3.13 fleet_client.py replay captures/scan_20261204_211110.csv --name A
    py -3.13 fleet_client.py replay captures/scan_20261204_211110.csv --name B --start 11.5 --speed 1

Live-Weg ohne Lidar ausprobieren (Aufnahme ueber rplidar_c1.ReplaySource statt serieller Schnittstelle):
    py -3.13 fleet_client.py live --name C --fake captures/scan_20261204_210651.csv --duration 8

Abhaengigkeiten: live nur Standardbibliothek + pyserial (plus rplidar_c1.py daneben);
replay/--fake zusaetzlich numpy (rplidar_capture.load_capture).

Aufgabenteilung: der Sender schickt Rohwerte (Winkel in Grad, Distanz in mm, nur Punkte mit Echo,
in Messreihenfolge) plus Ende-Zeit und Dauer der Umdrehung auf SEINER Uhr. Umrechnung nach x/y,
Entfernungsfilter und Zeit je Punkt macht der Server (fleet_engine.py) - eine Stelle fuer alle
Konventionen. Nur der Sender kennt die Umdrehungsnummern, darum baut er die Zeitachse: live aus
Umdrehungsnummer x gemessener Umlaufdauer (Ankunftszeiten ueber USB kommen gebuendelt), bei
Aufnahmen aus den neu berechneten Zeiten von load_capture. Der Server haengt jede Sitzung einmal an
seine Uhr an, die Uhren der Laptops muessen also nicht synchron sein.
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

DEFAULT_SERVER = "http://127.0.0.1:8765"
C1_USB_IDS = {(0x10C4, 0xEA60)}  # Silicon Labs CP210x, USB-Adapter des RPLIDAR C1


class Sender:
    """Eigener Thread mit begrenzter Warteschlange: bei Netzproblemen werden die aeltesten
    Umdrehungen verworfen statt Verzoegerung aufzubauen. Haelt eine Keep-Alive-Verbindung."""

    def __init__(self, server, name, max_queue=5, max_batch=5):
        u = urlparse(server if "//" in server else "http://" + server)
        self.host, self.port = u.hostname, u.port or 80
        self.name = name
        self.session = os.urandom(6).hex()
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

    def put(self, seq, t_end, period, angle_deg, dist_mm):
        """Eine Umdrehung einreihen. angle_deg/dist_mm: Folgen von Zahlen (Liste, Tupel, numpy)."""
        scan = {"seq": int(seq), "t": round(float(t_end), 6), "period": round(float(period), 6),
                "angle": [round(float(a), 3) for a in angle_deg],
                "dist": [round(float(d), 1) for d in dist_mm]}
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
            body = json.dumps({"agent": self.name, "session": self.session, "scans": batch},
                              separators=(",", ":")).encode()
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


class RevClock:
    """Gleichmaessige Zeitachse aus Umdrehungsnummer und (gebuendelten / springenden) Ankunftszeiten.

    Der Lidar dreht sehr gleichmaessig, die Ankunftszeiten nicht (USB-Buendel, unter WSL Uhrspruenge).
    Umlaufdauer = Steigung der Ausgleichsgeraden ueber die letzten `window` Umdrehungen;
    Zeit = vorige Zeit + Umdrehungen x Umlaufdauer, nur sanft (gain) an die kleinste Verzoegerung
    der letzten Ankunftszeiten herangezogen; liegt sie nach der Ankunft, wird sie schnell zurueckgezogen;
    bei mehr als `jump` s Abweichung neu angesetzt. Nur Standardbibliothek.
    An den Ankunftszeiten der Aufnahmen geprueft (siehe fleet_test.py)."""

    def __init__(self, window=600, nominal=0.1, gain=0.005, jump=2.0):
        self.hist = deque(maxlen=window)
        self.delay = deque(maxlen=50)
        self.period, self.gain, self.jump = nominal, gain, jump
        self.last = self.last_seq = None

    def _slope(self):
        s0, t0 = self.hist[0]
        n = len(self.hist)
        xs = [s - s0 for s, _ in self.hist]
        ys = [t - t0 for _, t in self.hist]
        mx, my = sum(xs) / n, sum(ys) / n
        sxx = sum((x - mx) ** 2 for x in xs)
        return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx > 0 else None

    def __call__(self, seq, t_arrival):
        seq, t_arrival = int(seq), float(t_arrival)
        self.hist.append((seq, t_arrival))
        if len(self.hist) >= 8:
            p = self._slope()
            if p is not None and 0.04 < p < 0.25:
                self.period = p
        if self.last is None or seq <= self.last_seq:
            t = t_arrival
        else:
            t = self.last + (seq - self.last_seq) * self.period
            d = t_arrival - t                       # Verzoegerung der Ankunft (>= 0, wenn alles stimmt)
            if abs(d) > self.jump:
                t, self.delay = t_arrival, deque(maxlen=50)
            elif d < 0:                             # frueher angekommen als gemessen geht nicht -> schnell nachziehen
                t += 0.3 * d
            else:
                self.delay.append(d)
                t += self.gain * min(self.delay)    # untere Huelle der Verzoegerung langsam auf 0 ziehen
        self.last, self.last_seq = t, seq
        return t


class Status:
    def __init__(self, sender, every=1.0):
        self.sender, self.every, self.t = sender, every, 0.0

    def __call__(self):
        if time.monotonic() - self.t >= self.every:
            self.t = time.monotonic()
            print("\r" + self.sender.status()[:150].ljust(150), end="", flush=True)


# --- Aufnahme abspielen ---------------------------------------------------------------------
def run_replay(args, sender):
    from rplidar_capture import iter_revolutions, load_capture   # braucht numpy

    print(f"Lade {args.csv} ...", flush=True)
    data = load_capture(args.csv)
    revs = [(rev, t, a, d) for rev, t, a, d, _q in iter_revolutions(data) if len(t)]
    if not revs:
        raise SystemExit("keine vollstaendigen Umdrehungen in der Aufnahme")
    t_ends = [float(r[1][-1]) for r in revs]
    diffs = [b - a for a, b in zip(t_ends, t_ends[1:])]
    med = sorted(diffs)[len(diffs) // 2] if diffs else 0.1
    periods = [med] + [d if 0.3 * med < d < 3 * med else med for d in diffs]
    t_rec0 = float(data["t"][0]) + args.start
    sel = [k for k in range(len(revs)) if t_ends[k] >= t_rec0
           and (not args.duration or t_ends[k] <= t_rec0 + args.duration)]
    if not sel:
        raise SystemExit("--start/--duration liegen ausserhalb der Aufnahme")
    print(f"{len(sel)} Umdrehungen ab {args.start:g} s, Tempo x{args.speed:g}, Umlauf {med * 1000:.1f} ms", flush=True)

    status = Status(sender)
    clock0 = time.monotonic()   # monotone Uhr: die Unix-Uhr darf springen (WSL: +2 s beobachtet)
    first = t_ends[sel[0]]
    for k in sel:
        rev, t, a, d = revs[k]
        wait = clock0 + (t_ends[k] - first) / args.speed - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        # Senderzeit = Zeit der Aufnahme: bei --speed != 1 sieht die Engine trotzdem die echten Abstaende
        sender.put(rev, t_ends[k], periods[k], a, d)
        if not args.quiet:
            status()


# --- Live vom Lidar ------------------------------------------------------------------------
def find_port():
    """Seriellen Port des Lidars suchen (CP210x), sonst den einzigen vorhandenen."""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    c1 = [p for p in ports if (p.vid, p.pid) in C1_USB_IDS]
    if len(c1) == 1:
        return c1[0].device
    if not c1 and len(ports) == 1:
        return ports[0].device
    names = ", ".join(f"{p.device} ({p.description})" for p in ports) or "keine"
    raise SystemExit(f"Lidar-Port nicht eindeutig - bitte --port angeben. Gefunden: {names}")


def run_live(args, sender):
    if args.fake:
        from rplidar_c1 import ReplaySource   # braucht numpy

        lidar = ReplaySource(args.fake, 1.0)
        print(f"Kein Lidar: spiele {args.fake} ueber ReplaySource ab", flush=True)
    else:
        from rplidar_c1 import RPLidarC1

        port = args.port or find_port()
        lidar = RPLidarC1(port, args.baud)
        print(f"Lidar an {port}: {lidar.get_info()}  Health: {lidar.get_health()}", flush=True)
    clock = RevClock()
    status = Status(sender)
    lidar.start_scan()
    seq = 0
    t_start = time.monotonic()
    try:
        while True:
            for n, t_arr, pts in lidar.get_since(seq):
                seq = n
                if time.monotonic() - t_start < args.warmup:
                    continue                                # Motor laeuft hoch: Umlaufdauer aendert sich stark
                # pts: (Winkel, Distanz mm, Qualitaet) je Punkt, ohne Echo bereits entfernt
                t_end = clock(n, t_arr)                     # t_arr (monoton) = Ankunft des naechsten Startsignals
                if len(pts):
                    sender.put(n, t_end, clock.period, [p[0] for p in pts], [p[1] for p in pts])
            if args.fake and lidar.position()[0] >= lidar.position()[1]:
                break
            if args.duration and time.monotonic() - t_start >= args.duration:
                break
            if not args.quiet:
                status()
            time.sleep(0.01)
    finally:
        lidar.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)
    for p in (sub.add_parser("live", help="vom Lidar"), sub.add_parser("replay", help="Aufnahme abspielen")):
        p.add_argument("--name", help="Name der Einsatzkraft (eindeutig je Laptop, Pflicht)")
        p.add_argument("--server", default=DEFAULT_SERVER, help=f"Server-Adresse (Standard {DEFAULT_SERVER})")
        p.add_argument("--queue", type=int, default=5, help="max. ungesendete Umdrehungen, aeltere werden verworfen")
        p.add_argument("--quiet", action="store_true", help="keine Statuszeile")
    live, replay = sub.choices["live"], sub.choices["replay"]
    live.add_argument("--port", help="serieller Port, z.B. COM5 oder /dev/ttyUSB0 (ohne: automatisch suchen)")
    live.add_argument("--list-ports", action="store_true", help="serielle Ports auflisten und beenden")
    live.add_argument("--baud", type=int, default=460800)
    live.add_argument("--fake", metavar="CSV", help="Aufnahme statt Lidar (prueft den Live-Weg ohne Hardware)")
    live.add_argument("--duration", type=float, default=0.0, help="nach so vielen Sekunden beenden (0 = nie)")
    live.add_argument("--warmup", type=float, default=2.0, help="s nach dem Start verwerfen (Motor laeuft hoch)")
    replay.add_argument("csv", help="Aufnahme von rplidar_capture.py")
    replay.add_argument("--start", type=float, default=0.0, help="ab dieser Sekunde der Aufnahme beginnen")
    replay.add_argument("--duration", type=float, default=0.0, help="nur so viele Sekunden abspielen (0 = bis Ende)")
    replay.add_argument("--speed", type=float, default=1.0, help="Abspieltempo (2 = doppelt so schnell)")
    args = ap.parse_args()
    if args.mode == "replay" and args.speed <= 0:
        ap.error("--speed muss > 0 sein")
    if args.mode == "live" and args.list_ports:
        from serial.tools import list_ports

        for p in list_ports.comports():
            tag = "  <- RPLIDAR C1?" if (p.vid, p.pid) in C1_USB_IDS else ""
            print(f"{p.device}: {p.description}{tag}")
        return 0
    if not args.name:
        ap.error("--name fehlt")

    sender = Sender(args.server, args.name, max_queue=max(1, args.queue))
    print(f"Sende als '{args.name}' an {args.server} (Sitzung {sender.session})", flush=True)
    try:
        (run_live if args.mode == "live" else run_replay)(args, sender)
    except KeyboardInterrupt:
        pass
    finally:
        sender.close()
        print("\n" + sender.status(), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
