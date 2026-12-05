"""Quelle "live": RPLIDAR C1 waagrecht montiert (2D). Nur Standardbibliothek + pyserial + rplidar_c1.py.

    py -3.13 fleet_client.py live --name A --server http://192.168.0.10:8765          # COM-Port automatisch
    py -3.13 fleet_client.py live --name B --port COM5 --server http://192.168.0.10:8765
    py -3.13 fleet_client.py live --list-ports                                        # serielle Ports zeigen
    py -3.13 fleet_client.py live --name C --fake captures/scan_20261204_210651.csv --duration 8   # ohne Lidar

Frischer Laptop: fleet_client.py + rplidar_c1.py + Ordner fleet/ kopieren, py -3.13 -m pip install pyserial.
KEIN numpy beim echten Lidar (nur --fake braucht numpy, rplidar_c1.ReplaySource).

Zeitachse: der Treiber liefert je Umdrehung (Nummer, Ankunftszeit monoton, Punkte). Die Ankunftszeiten
kommen ueber USB gebuendelt; RevClock baut daraus eine gleichmaessige Zeitachse (siehe unten).
"""
import argparse
import time
from collections import deque

from fleet.protocol import Revolution
from fleet.sources.base import Source

C1_USB_IDS = {(0x10C4, 0xEA60)}  # Silicon Labs CP210x, USB-Adapter des RPLIDAR C1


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


class _ListPorts(argparse.Action):
    """--list-ports: sofort beim Einlesen der Kommandozeile ausfuehren und beenden (kein --name noetig)."""

    def __init__(self, option_strings, dest, **kw):
        super().__init__(option_strings, dest, nargs=0, **kw)

    def __call__(self, parser, namespace, values, option_string=None):
        from serial.tools import list_ports

        for p in list_ports.comports():
            tag = "  <- RPLIDAR C1?" if (p.vid, p.pid) in C1_USB_IDS else ""
            print(f"{p.device}: {p.description}{tag}")
        parser.exit(0)


class LiveSource(Source):
    kind = "scan2d"
    name = "live"
    poll_interval = 0.01

    @classmethod
    def add_args(cls, p):
        p.add_argument("--port", help="serieller Port, z.B. COM5 oder /dev/ttyUSB0 (ohne: automatisch suchen)")
        p.add_argument("--list-ports", action=_ListPorts, help="serielle Ports auflisten und beenden")
        p.add_argument("--baud", type=int, default=460800)
        p.add_argument("--fake", metavar="CSV", help="Aufnahme statt Lidar (prueft den Live-Weg ohne Hardware)")
        p.add_argument("--duration", type=float, default=0.0, help="nach so vielen Sekunden beenden (0 = nie)")
        p.add_argument("--warmup", type=float, default=2.0, help="s nach dem Start verwerfen (Motor laeuft hoch)")

    def __init__(self, args):
        super().__init__(args)
        self.lidar = None
        self.clock = RevClock()
        self.seq = 0
        self.t_start = None
        self.n_revs = 0

    def start(self):
        a = self.args
        if a.fake:
            from rplidar_c1 import ReplaySource   # braucht numpy

            self.lidar = ReplaySource(a.fake, 1.0)
            print(f"Kein Lidar: spiele {a.fake} ueber ReplaySource ab", flush=True)
        else:
            from rplidar_c1 import RPLidarC1

            port = a.port or find_port()
            self.lidar = RPLidarC1(port, a.baud)
            print(f"Lidar an {port}: {self.lidar.get_info()}  Health: {self.lidar.get_health()}", flush=True)
        self.lidar.start_scan()
        self.t_start = time.monotonic()

    def poll(self):
        out = []
        for n, t_arr, pts in self.lidar.get_since(self.seq):
            self.seq = n
            if time.monotonic() - self.t_start < self.args.warmup:
                continue                                # Motor laeuft hoch: Umlaufdauer aendert sich stark
            # pts: (Winkel, Distanz mm, Qualitaet) je Punkt, ohne Echo bereits entfernt
            t_end = self.clock(n, t_arr)                # t_arr (monoton) = Ankunft des naechsten Startsignals
            if len(pts):
                out.append(Revolution(n, t_end, self.clock.period, [p[0] for p in pts], [p[1] for p in pts]))
                self.n_revs += 1
        return out

    def finished(self):
        if self.lidar is None:
            return False
        if self.args.fake:
            pos, end = self.lidar.position()
            if pos >= end:
                return True
        return bool(self.args.duration) and time.monotonic() - self.t_start >= self.args.duration

    def status(self):
        return f"Umlauf {self.clock.period * 1000:.1f} ms"

    def close(self):
        if self.lidar is not None:
            self.lidar.close()
            self.lidar = None
