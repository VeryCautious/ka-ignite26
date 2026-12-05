"""Quelle "hand3d": echter RPLIDAR C1 auf einem Brett mit Scharnier, VON HAND gekippt (scan3d, ohne Motor,
ohne Zusatzsensor). Der Kippwinkel wird je Umdrehung aus den Scandaten geschaetzt (fleet/handtilt, numpy).

    py -3.13 fleet_client.py hand3d --name H --mount-height 0.78 --server http://192.168.0.10:8765
    py -3.13 fleet_client.py hand3d --name H --mount-height 0.78 --lidar-offset 0,-0.03,0.045 --port COM5
    py -3.13 fleet_client.py hand3d --name H --fake captures/scan_xyz.csv --mount-height 0.78   # Aufnahme offline
    py -3.13 fleet_client.py hand3d --name H --sim office --duration 60                           # Simulation
    py -3.13 fleet_client.py hand3d --list-ports

Ablauf (HAND3D.md): erst --start-time s waagrecht still (Startphase, Raummodell), dann langsam 0..180 Grad
hin und her. Gesendet werden scan3d-Umdrehungen mit Halterung two_axis ["z","x"] (Gelenk 2 = geschaetzter
Kippwinkel, linear ueber die Umdrehung; Gelenk 1 = geschaetztes Verdrehen um die Hochachse, meist ~0).
Unsichere Umdrehungen werden NICHT gesendet. Um 90 Grad haelt der Schaetzer Umdrehungen kurz zurueck
(phi / 180 - phi) und gibt sie danach gemeinsam frei - poll() verteilt sie auf mehrere Aufrufe, damit
die Warteschlange des Senders nicht ueberlaeuft.

Lidar-Teil (Port-Suche, --port/--baud/--warmup/--duration/--fake, RevClock) kommt aus
fleet/sources/live.py (Unterklasse von LiveSource). Anders als "live" braucht "hand3d" numpy.
--sim: fleet/handtilt/sim.py (Welt aus worlds/, simulierte Hand); die Wahrheit geht NICHT an den
Schaetzer, sondern nur in die Statuszeile (Fehler) und als "truth" (Pose) an den Server.
"""
import math
import time
from collections import deque

from fleet.protocol import Revolution
from fleet.sources.live import LiveSource

RELEASE_PER_POLL = 1          # hoechstens so viele Umdrehungen je poll() (Freigabe nach der 90-Grad-Zone)
MIN_QUEUE = 30                # Sender-Warteschlange mindestens so lang (Standard von fleet_client: 5)
START_JOINT_EPS = 0.001       # Grad, siehe _joints()


def _floats(text, n, name):
    vals = [float(v) for v in str(text).replace(";", ",").split(",") if v.strip()]
    if len(vals) != n:
        raise SystemExit(f"{name}: {n} Zahlen mit Komma erwartet, z.B. 0,-0.03,0.045")
    return vals


class Hand3DSource(LiveSource):
    kind = "scan3d"
    name = "hand3d"
    sim = False
    poll_interval = 0.01

    @classmethod
    def add_args(cls, p):
        super().add_args(p)          # --port --list-ports --baud --fake --duration --warmup (wie live)
        g = p.add_argument_group("Handkippen (HAND3D.md)")
        g.add_argument("--start", choices=("horizontal", "vertical"), default="horizontal",
                       help="Startphase: horizontal = Brett liegt waagrecht still (Scharnier, Standard); vertical = "
                            "Lidar freihaendig Nase senkrecht nach UNTEN still, dann hochkippen (experimentell)")
        g.add_argument("--down", choices=("auto", "front", "back"), default="auto",
                       help="nur --start vertical: welche Lidar-Seite zeigt beim Start nach unten (front = 0 Grad); "
                            "auto = Boden ist die naehere Linie bzw. die zu --mount-height passende")
        g.add_argument("--mount-height", type=float, default=None,
                       help="m, Hoehe der Scharnierachse ueber dem Boden (Massband; Standard 0.78). Bei --start "
                            "vertical nur grobe Vorgabe (waehlt die Bodenlinie), gemessen wird sie aus dem Start.")
        g.add_argument("--lidar-offset", default="0,0,0",
                       help="m, optisches Zentrum relativ zur Scharnierachse bei waagrechtem Brett: x,y,z "
                            "(x rechts, y vorne, z oben; z.B. 0,-0.03,0.045)")
        g.add_argument("--ceiling", type=float, default=None,
                       help="m, Deckenhoehe, falls bekannt (sonst geschaetzt, Start 2.5)")
        g.add_argument("--start-time", type=float, default=2.5,
                       help="s, Dauer der waagrechten Startphase (still halten, Standard 2.5)")
        g.add_argument("--fix-height", action="store_true",
                       help="--mount-height genau gemessen: nicht nachkorrigieren (Standard: wird nahe 90 Grad geprueft)")
        g.add_argument("--table", action="store_true",
                       help="Scharnier an der Tischkante wie in HAND3D.md, Lidar-Nase zur Tischmitte: Tischplatte und "
                            "-vorderkante ins Modell nehmen (nur dann; sonst stoert es)")
        g.add_argument("--min-range", type=float, default=0.3,
                       help="m, naehere Punkte ignorieren (Hand, Brett, Kabel; Standard 0.3)")
        g.add_argument("--axis-deg", type=float, default=0.0,
                       help="Grad: Lidar-Winkel der Seite, die beim Kippen HOCHgeht (0 = C1-Nullrichtung, 180 = "
                            "gegenueber). Die Winkel werden vor Schaetzung und Senden darauf umgerechnet.")
        g.add_argument("--send-start", choices=("yes", "no"), default="yes",
                       help="Umdrehungen der Startphase mitsenden (2D-Einordnung, Standard yes)")
        g.add_argument("--sim", nargs="?", const="office", default=None, metavar="WELT",
                       help="Simulation statt Lidar: Welt aus worlds/ (Standard office)")
        g.add_argument("--sim-spawn", default=None,
                       help="Simulation: Scharnier-Pose x,y,theta_grad (Standard: zufaellig freie Stelle)")
        g.add_argument("--seed", type=int, default=1, help="Simulation: Zufallszahlen")
        g.add_argument("--sim-speed", type=float, default=90.0, help="Simulation: hoechstes Kipptempo Grad/s")
        g.add_argument("--sim-offset", default=None,
                       help="Simulation: WAHRER Achsversatz x,y,z (Standard = --lidar-offset)")
        g.add_argument("--sim-height", type=float, default=None,
                       help="Simulation: WAHRE Drehpunkthoehe (Standard = --mount-height)")

    def __init__(self, args):
        super().__init__(args)
        from fleet.handtilt.estimator import HandTiltEstimator

        # Nach der 90-Grad-Zone kommen bis ~50 Umdrehungen auf einmal frei; mit der Standard-Warteschlange
        # (5) wuerde der Sender sie verwerfen. fleet_client.py legt den Sender erst nach der Quelle an.
        if getattr(args, "queue", None) == 5:
            args.queue = MIN_QUEUE

        self.offset = _floats(args.lidar_offset, 3, "--lidar-offset")
        h_given = args.mount_height
        if args.mount_height is None:
            args.mount_height = 0.78
        self.est = HandTiltEstimator(mount_height=args.mount_height, lidar_offset=self.offset,
                                     start=args.start, down=args.down,
                                     h_prior=h_given if args.start == "vertical" else None,
                                     ceiling=args.ceiling, start_time=args.start_time,
                                     fixed_height=args.fix_height, table=args.table,
                                     min_range=args.min_range)
        self.mount = {"type": "two_axis", "axes": ["z", "x"], "lidar_offset": list(self.offset),
                      "height": float(args.mount_height)}
        self.handsim = None
        self.world_name = None
        self.revs = {}               # key -> Revolution (bis der Schaetzer entschieden hat)
        self.ready = deque()         # fertige Revolution zum Senden
        self.truth = {}              # nur Simulation: key -> Wahrheit
        self.errs = deque(maxlen=50)
        self.n_dropped = 0
        self._last_t = None
        self._sim_t0 = self._epoch = None
        if args.sim:
            self._init_sim(args)

    # -- Simulation -----------------------------------------------------------------------------
    def _init_sim(self, a):
        import numpy as np

        from fleet.handtilt.sim import HandSim, free_poses
        from fleet.sim.world import load_world

        world = load_world(a.sim)
        if a.sim_spawn:
            x, y, th = _floats(a.sim_spawn, 3, "--sim-spawn")
            pose = (x, y, math.radians(th))
        else:
            pose = free_poses(world, 1, np.random.default_rng(a.seed))[0]
        off = _floats(a.sim_offset, 3, "--sim-offset") if a.sim_offset else self.offset
        h = a.sim_height if a.sim_height is not None else a.mount_height
        length = (a.duration or 600.0) + 10.0
        if a.start == "vertical":      # Freihand: Nase nach unten, Bediener hinter dem Lidar, kein Tisch
            if a.sim_height is None:
                h = 1.0
            self.handsim = HandSim(world, pose=pose, mount_height=h, offset=off, seed=a.seed, table=False,
                                   person_behind=True, height_wobble=0.02, shift_wobble=0.03,
                                   angle_offset=float(self.rng_offset(a.seed)),
                                   motion_kw=dict(length=length, start=a.start_time + 1.5, vertical=True))
        else:
            self.handsim = HandSim(world, pose=pose, mount_height=h, offset=off, seed=a.seed,
                                   motion_kw=dict(length=length, start=a.start_time + 1.0, speed=(20.0, a.sim_speed)))
        self.world_name = world.name
        self.sim = True

    @staticmethod
    def rng_offset(seed):
        """Simulation: zufaellige Lage der Lidar-0-Grad-Richtung (der Nutzer kennt sie nicht)."""
        import numpy as np

        return np.random.default_rng(seed + 1000).uniform(0.0, 360.0)

    def meta(self):
        # Absichtlich dasselbe dict (keine Kopie): fleet_client.Sender legt es in seinen Nachrichtenkopf, der
        # bei jedem Senden neu serialisiert wird. Korrigiert der Schaetzer die Drehpunkthoehe, gilt sie so fuer
        # alle folgenden Nachrichten (der Server liest "mount" je Nachricht).
        m = {"mount": self.mount}
        if self.handsim is not None:
            m["world"] = self.world_name
        return m

    def start(self):
        if self.handsim is None:
            super().start()
            return
        x, y, th = self.handsim.pose
        print(f"Simulation Handkippen: Welt '{self.world_name}', Scharnier ({x:.2f}, {y:.2f}, "
              f"{math.degrees(th):.0f} Grad), Hoehe {self.handsim.h:.2f} m", flush=True)
        self._sim_t0 = self.t_start = time.monotonic()
        self._epoch = time.time()

    # -- Umdrehungen ----------------------------------------------------------------------------
    def _raw(self):
        """Neue Rohumdrehungen [(Revolution, Wahrheit oder None)] (Lidar ueber LiveSource, sonst Simulation)."""
        if self.handsim is None:
            return [(r, None) for r in super().poll()]
        target = time.monotonic() - self._sim_t0
        if self.args.duration:
            target = min(target, self.args.duration)
        if target - self.handsim.t > 1.0:            # Rechner hing: nicht alles nachholen
            self._sim_t0 += target - self.handsim.t - 0.5
            target = self.handsim.t + 0.5
        out = []
        for rev, tr in self.handsim.advance(target):
            rev.t_end += self._epoch
            out.append((rev, tr))
        return out

    @staticmethod
    def _joints(res):
        """Ergebnis -> (joints0, joints1). Startphase: Kippen 0, Ende +0.001 Grad - so rechnet die 2D-Engine
        (map2d.horizontal_xy) die Umdrehung ueber body_points MIT lidar_offset, genau wie spaetere
        (bewegte) waagrechte Umdrehungen; sonst laege die 2D-Pose um den Achsversatz daneben."""
        if res["phase"] == "start" and res.get("phi", 0.0) == 0.0:
            return (0.0, 0.0), (0.0, START_JOINT_EPS)
        if res["phase"] == "start":
            return (0.0, res["phi"]), (0.0, res["phi"])
        wz = round(float(res.get("wz") or 0.0), 3)
        return (wz, round(res["phi0"], 3)), (wz, round(res["phi1"], 3))

    def poll(self):
        for rev, tr in self._raw():
            if self.args.axis_deg:
                rev.angle_deg = [(float(a) - self.args.axis_deg) % 360.0 for a in rev.angle_deg]
            key = rev.seq
            self.revs[key] = rev
            if tr is not None:
                self.truth[key] = tr
            for res in self.est.process(rev.t_end, rev.period, rev.angle_deg, rev.dist_mm, key=key):
                self._decided(res)
        out = []
        while self.ready and len(out) < RELEASE_PER_POLL:
            out.append(self.ready.popleft())
        return out

    def _decided(self, res):
        rev = self.revs.pop(res["key"], None)
        tr = self.truth.pop(res["key"], None)
        if rev is None:
            return
        if tr is not None and res["phase"] == "kippen" and res.get("phi") is not None and res["send"]:
            self.errs.append(abs(res["phi"] - tr["phi_mid"]))
        if not res["send"] or (res["phase"] == "start" and self.args.send_start == "no"):
            self.n_dropped += 1
            return
        if self.est.h_known and abs(self.mount["height"] - self.est.h) > 0.002:
            self.mount["height"] = round(float(self.est.h), 4)
        j0, j1 = self._joints(res)
        ang = rev.angle_deg
        off = res.get("angle_offset") or 0.0
        if off:      # senkrechter Start: Kippachse aus den Daten -> Winkel so drehen, dass sie Lidar-x ist
            ang = [(float(a) - off) % 360.0 for a in ang]
        t_end = rev.t_end
        if self._last_t is not None and t_end <= self._last_t:
            t_end = self._last_t + 1e-4                  # streng steigend (Vertrag)
        self._last_t = t_end
        self.ready.append(Revolution(rev.seq, t_end, rev.period, ang, rev.dist_mm,
                                     joints0=j0, joints1=j1, truth=rev.truth))

    def finished(self):
        if self.handsim is not None:
            done = bool(self.args.duration) and self.handsim.t >= self.args.duration - 0.15
            return done and not self.ready
        return super().finished() and not self.ready

    def status(self):
        s = self.est.status_text()
        if self.errs:
            e = sorted(self.errs)
            s += f" | SIM Fehler med {e[len(e) // 2]:.1f} max {e[-1]:.1f}G"
        return s

    def close(self):
        for res in self.est.flush():
            self._decided(res)
        if self.handsim is None:
            super().close()
