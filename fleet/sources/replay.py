"""Quelle "replay": Aufnahme von rplidar_capture.py in Echtzeit abspielen (braucht numpy).

    py -3.13 fleet_client.py replay captures/scan_20261204_211110.csv --name A
    py -3.13 fleet_client.py replay captures/scan_20261204_211110.csv --name B --start 11.5 --speed 1

Gesendet werden die neu berechneten Zeiten von load_capture (Zeit der Aufnahme): bei --speed != 1
sieht der Server trotzdem die echten Abstaende zwischen den Umdrehungen.
"""
import time

from fleet.protocol import Revolution
from fleet.sources.base import Source


class ReplaySource(Source):
    kind = "scan2d"
    name = "replay"
    poll_interval = 0.0      # poll() wartet selbst (hoechstens 40 ms) auf die naechste faellige Umdrehung

    @classmethod
    def add_args(cls, p):
        p.add_argument("csv", help="Aufnahme von rplidar_capture.py")
        p.add_argument("--start", type=float, default=0.0, help="ab dieser Sekunde der Aufnahme beginnen")
        p.add_argument("--duration", type=float, default=0.0, help="nur so viele Sekunden abspielen (0 = bis Ende)")
        p.add_argument("--speed", type=float, default=1.0, help="Abspieltempo (2 = doppelt so schnell)")

    def __init__(self, args):
        super().__init__(args)
        if args.speed <= 0:
            raise SystemExit("--speed muss > 0 sein")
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
        print(f"{len(sel)} Umdrehungen ab {args.start:g} s, Tempo x{args.speed:g}, Umlauf {med * 1000:.1f} ms",
              flush=True)
        self.items = [Revolution(revs[k][0], t_ends[k], periods[k], revs[k][2], revs[k][3]) for k in sel]
        self.k = 0
        self.clock0 = None

    def start(self):
        self.clock0 = time.monotonic()   # monotone Uhr: die Unix-Uhr darf springen (WSL: +2 s beobachtet)

    def _due(self, k):
        return self.clock0 + (self.items[k].t_end - self.items[0].t_end) / self.args.speed

    def poll(self):
        if self.k >= len(self.items):
            return []
        wait = self._due(self.k) - time.monotonic()
        if wait > 0:
            time.sleep(min(wait, 0.04))
        out = []
        now = time.monotonic()
        while self.k < len(self.items) and self._due(self.k) <= now:
            out.append(self.items[self.k])
            self.k += 1
        return out

    def finished(self):
        return self.k >= len(self.items)

    def status(self):
        return f"Umdrehung {self.k}/{len(self.items)}"
