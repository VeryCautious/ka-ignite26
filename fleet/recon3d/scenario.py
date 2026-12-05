"""Szenario-Generator fuer 3D-Experimente (offline, ohne Server, schneller als Echtzeit).

Welt + Bewegung + Sweep-Muster + Sim3D + C1-Rauschen -> Folge von fleet.protocol.Scan, genau so, wie der
Server sie baut (Revolution -> revolution_to_json -> parse_scan_entry -> Scan, inkl. Rundung im JSON und
linearer Gelenk-Interpolation), mit Wahrheit je Umdrehung.

    from fleet.recon3d.scenario import ScenarioConfig, make_scenario
    sc = make_scenario(ScenarioConfig(world="office", motion="walk", sweep="roll180", period=6, duration=40))
    for scan in sc.scans: ...           # scan.truth = wahre Pose (x, y, theta) bei t_end, Sim-Weltrahmen
    sc.truth                            # (N,3) dasselbe als Feld, sc.t (N,) Zeiten

Bewegung (motion):
    stand   stehen (Hand zittert ~0,8 Grad, kein Gehen)       tripod  stehen ohne Zittern (Stativ)
    slow    Autopilot 0,4..0,6 m/s                            walk    Autopilot 1,0..1,2 m/s
    Am Anfang steht die Einsatzkraft settle Sekunden still (Einschalten, erstes Rundum-Bild).
Kalibrier-/Hardwarefehler (nur in den GEMELDETEN Werten, die Strahlen benutzen die Wahrheit):
    joint_bias (j1, j2) Grad    konstanter Gelenkfehler (z.B. Servo-Nullpunkt 1-2 Grad daneben)
    lag_error  s                falsch ausgeglichener Servo-Nachlauf: gemeldet = wahr(t + lag_error)
    offset_error (x, y, z) m    gemeldetes lidar_offset weicht vom wahren ab
Bewegte Person (person=True): Quader 0,4 x 0,3 x 1,75 m geht vor der Einsatzkraft hin und her und
verschwindet nach person_until * duration - fuer den Test der Freiraum-Loeschung (Geisterspuren).
"""
import argparse
import math
from dataclasses import dataclass, field

import numpy as np

from fleet import kinematics as kin
from fleet.protocol import Revolution, Scan, parse_scan_entry, revolution_to_json
from fleet.sim.scan3d import Sim3D, add_args as sim3d_add_args

T0 = 1000.0     # s, Serveruhr = Simulationszeit + T0 (beliebige Epoche wie beim Server)
MOTIONS = {"stand": None, "tripod": None, "slow": (0.4, 0.6), "walk": (1.0, 1.2), "fast": (1.4, 1.6)}


@dataclass
class ScenarioConfig:
    world: str = "office"
    motion: str = "stand"
    speed: tuple = None                 # (vmin, vmax) m/s, ueberschreibt MOTIONS[motion]
    sweep: str = "roll180"
    period: float = None                # s, --sweep-period (None = Standard des Musters)
    tilt_min: float = None
    tilt_max: float = None
    pan_min: float = None
    pan_max: float = None
    pan_period: float = None
    duration: float = 40.0              # s Simulationszeit (inkl. settle)
    settle: float = 3.0                 # s Stehen am Anfang
    spawn: int = 0
    seed: int = 1
    noise: float = 1.0                  # C1Model noise_scale
    mount_height: float = 1.2
    lidar_offset: tuple = (0.0, 0.0, 0.0)
    offset_error: tuple = (0.0, 0.0, 0.0)
    joint_bias: tuple = (0.0, 0.0)
    lag_error: float = 0.0
    person: bool = False
    person_until: float = 0.6
    agent: str = "A"
    label: str = ""

    def name(self):
        if self.label:
            return self.label
        p = f"{self.period:g}s" if self.period else "std"
        s = f"{self.world}-{self.motion}-{self.sweep}{p}-n{self.noise:g}"
        if any(self.joint_bias):
            s += f"-jb{self.joint_bias[1]:g}"
        if any(self.offset_error):
            s += f"-off{max(abs(v) for v in self.offset_error) * 100:g}cm"
        if self.lag_error:
            s += f"-lag{self.lag_error * 1000:g}ms"
        if self.person:
            s += "-person"
        return s


@dataclass
class Scenario:
    config: ScenarioConfig
    world: object
    mount: dict                         # gemeldete Halterung (wie im Nachrichtenkopf)
    true_mount: dict
    scans: list
    truth: np.ndarray                   # (N,3) wahre Pose bei t_end
    t: np.ndarray                       # (N,) Serveruhr
    distance: float = 0.0               # m Gehstrecke
    person_box: tuple = None            # ((xmin, ymin, xmax, ymax), zmax) ueberstrichener Bereich der Person
    extra: dict = field(default_factory=dict)

    @property
    def mean_speed(self):
        moving = max(self.config.duration - self.config.settle, 1e-6)
        return self.distance / moving


def sim_args(cfg):
    ap = argparse.ArgumentParser()
    sim3d_add_args(ap)
    argv = ["--sweep", cfg.sweep, "--mount-height", str(cfg.mount_height),
            "--lidar-offset", ",".join(str(float(v)) for v in cfg.lidar_offset)]
    for flag, v in (("--sweep-period", cfg.period), ("--tilt-min", cfg.tilt_min), ("--tilt-max", cfg.tilt_max),
                    ("--pan-min", cfg.pan_min), ("--pan-max", cfg.pan_max), ("--pan-period", cfg.pan_period)):
        if v is not None:
            argv += [flag, str(v)]
    return ap.parse_args(argv)


class _PersonSim3D(Sim3D):
    """Sim3D mit einem bewegten Quader (Person) zusaetzlich zu den Weltsegmenten."""

    def __init__(self, world, args, path, t_until, speed=1.0, size=(0.4, 0.3), height=1.75):
        super().__init__(world, args)
        self._base_seg, self._base_z = self.segments.copy(), self.segment_z
        self._base_tops = list(self.tops)
        self.path = np.asarray(path, float)
        self.t_until, self.speed, self.size, self.pheight = t_until, speed, size, height

    def person_xy(self, t):
        a, b = self.path
        L = max(np.hypot(*(b - a)), 1e-6)
        s = (t * self.speed) % (2 * L)
        s = s if s <= L else 2 * L - s
        return a + (b - a) * s / L

    def revolution(self, angle_deg, t_pts, poses):
        t = float(np.median(t_pts)) if len(t_pts) else 0.0
        if t < self.t_until:
            c = self.person_xy(t)
            w, h = self.size
            pts = np.array([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]]) + c
            segs = np.c_[pts, np.roll(pts, -1, 0)]
            bz = self._base_z if self._base_z is not None else np.tile([0.0, self.height], (len(self._base_seg), 1))
            self.segments = np.vstack([self._base_seg, segs])
            self.segment_z = np.vstack([bz, np.tile([0.0, self.pheight], (4, 1))])
            self.tops = self._base_tops + [([tuple(p) for p in pts], self.pheight)]
        else:
            self.segments, self.segment_z, self.tops = self._base_seg, self._base_z, self._base_tops
        return super().revolution(angle_deg, t_pts, poses)


def _person_path(world, pose, max_len=4.0):
    """Gerade vor der Startpose mit moeglichst viel Platz: ab 1,2 m Abstand bis hoechstens max_len."""
    x, y, th = pose
    best = None
    for da in np.radians(np.arange(-90, 91, 15)):
        a = th + da
        d = np.array([-math.sin(a), math.cos(a)])
        r = float(world.raycast(np.array([[x, y]]), d[None, :], 12.0)[0])
        if not np.isfinite(r):
            r = 12.0
        if best is None or r > best[0]:
            best = (r, d)
    r, d = best
    p0 = np.array([x, y]) + d * 1.2
    p1 = np.array([x, y]) + d * max(1.6, min(max_len, r - 0.5))
    # quer zur Blickrichtung hin und her waere fuer die Loeschung schwerer; laengs ist der typische Fall
    return np.array([p0, p1])


def make_scenario(cfg, world=None, progress=None):
    """ScenarioConfig -> Scenario. world: optional schon geladene Welt (oder Duck-Typing-Objekt)."""
    from fleet.sim.lidar import C1Model
    from fleet.sim.simulator import Simulator
    from fleet.sim.world import load_world

    world = load_world(cfg.world) if world is None else world
    args = sim_args(cfg)
    rng_seed = int(cfg.seed)
    spawn_pose = world.spawns[int(cfg.spawn) % len(world.spawns)]
    person_box = None
    if cfg.person:
        path = _person_path(world, spawn_pose)
        sim3d = _PersonSim3D(world, args, path, cfg.person_until * cfg.duration)
        lo, hi = path.min(0) - 0.35, path.max(0) + 0.35
        person_box = ((float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1])), 1.75)
    else:
        sim3d = Sim3D(world, args)
    true_mount = sim3d.mount
    mount = kin.normalize_mount(dict(true_mount, lidar_offset=[a + b for a, b in zip(true_mount["lidar_offset"],
                                                                                     cfg.offset_error)]))
    speed = cfg.speed or MOTIONS.get(cfg.motion) or (1.0, 1.2)
    moving = cfg.motion not in ("stand", "tripod")
    sim = Simulator(world, spawn=cfg.spawn, seed=rng_seed, control="manual",
                    lidar=C1Model(noise_scale=cfg.noise), sim3d=sim3d,
                    wobble=cfg.motion != "tripod", speed=tuple(speed))
    revs = []
    t, dt = 0.0, 0.5
    switched = False
    while t < cfg.duration - 1e-9:
        t = min(t + dt, cfg.duration)
        if moving and not switched and t > cfg.settle:
            revs += sim.advance(cfg.settle)
            sim.set_mode("auto")
            switched = True
        revs += sim.advance(t)
        if progress:
            progress(t)
    dist = float(sim.walker.distance)
    scans, truth, ts = [], [], []
    bias = np.asarray(cfg.joint_bias, float)
    for rev in revs:
        j0 = np.asarray(rev.joints0, float)
        j1 = np.asarray(rev.joints1, float)
        if cfg.lag_error:
            v = (j1 - j0) / max(rev.period, 1e-3)
            j0, j1 = j0 + v * cfg.lag_error, j1 + v * cfg.lag_error
        j0, j1 = j0 + bias, j1 + bias
        r2 = Revolution(rev.seq, rev.t_end + T0, rev.period, rev.angle_deg, rev.dist_mm,
                        j0.tolist(), j1.tolist(), rev.truth)
        e = parse_scan_entry(revolution_to_json(r2), "scan3d")
        s = Scan(cfg.agent, "scan3d", e["seq"], e["t"], e["period"], e["angle"], e["dist"],
                 joints0=e["joints0"], joints1=e["joints1"], mount=mount, truth=e["truth"])
        scans.append(s)
        truth.append(e["truth"])
        ts.append(s.t_end)
    return Scenario(cfg, world, mount, true_mount, scans, np.asarray(truth, float).reshape(-1, 3),
                    np.asarray(ts, float), dist, person_box)


def synth_imu(sc, seed=0, gyro_bias_dps=0.3, gyro_noise_dps=0.5, acc_bias=0.05, acc_noise=0.1):
    """Simulierte IMU (heute nicht in der Hardware/im Protokoll - fuer das Experiment, ob sie sich lohnt):
    je Umdrehung mittlere Drehrate (rad/s) und Beschleunigung im Koerperrahmen (m/s^2) seit der letzten
    Umdrehung, aus der Wahrheit (inkl. Gangwackeln) + konstanter Bias + Rauschen. -> Liste von dicts."""
    rng = np.random.default_rng(seed + 777)
    T, t = sc.truth, sc.t
    gb = math.radians(gyro_bias_dps) * rng.choice([-1, 1])
    ab = rng.normal(0, acc_bias, 2)
    out = [None]
    v_prev = np.zeros(2)
    for k in range(1, len(T)):
        dt = max(t[k] - t[k - 1], 1e-3)
        dth = (T[k, 2] - T[k - 1, 2] + math.pi) % (2 * math.pi) - math.pi
        v = (T[k, :2] - T[k - 1, :2]) / dt
        a_w = (v - v_prev) / dt if k > 1 else np.zeros(2)
        v_prev = v
        c, s = math.cos(T[k - 1, 2]), math.sin(T[k - 1, 2])
        a_b = np.array([c * a_w[0] + s * a_w[1], -s * a_w[0] + c * a_w[1]])
        out.append({"gyro": dth / dt + gb + rng.normal(0, math.radians(gyro_noise_dps)),
                    "acc": tuple(a_b + ab + rng.normal(0, acc_noise, 2))})
    sc.extra["imu"] = out
    return out


def two_agent_stationary(duration=80.0, delay=5.0, sweep="roll180", period=None, seed3d=1, seed2d=2,
                         spawn3d=(15.75, 12.0, 180.0), spawn2d=(14.6, 11.4, 180.0), world="office", wobble=True):
    """Integrationsfall: ein STEHENDES 3D-Geraet ("Stativ", Standard-Sweep) und delay s spaeter eine gehende
    2D-Kraft ("Trupp-1", Autopilot) im selben Raum. -> (Scans zeitlich sortiert, {name: wahre Posen})."""
    from fleet.sim.lidar import C1Model
    from fleet.sim.simulator import Simulator
    from fleet.sim.world import load_world
    w = load_world(world)
    cfg = ScenarioConfig(world=world, sweep=sweep, period=period, motion="tripod")
    s3 = Sim3D(w, sim_args(cfg))
    mount = kin.normalize_mount(s3.mount)
    a = Simulator(w, spawn=spawn3d, seed=seed3d, control="manual", lidar=C1Model(), sim3d=s3, wobble=wobble)
    b = Simulator(w, spawn=spawn2d, seed=seed2d, control="auto", lidar=C1Model())
    out = []
    t = 0.0
    while t < duration:
        t += 0.5
        for rev in a.advance(t):
            e = parse_scan_entry(revolution_to_json(Revolution(rev.seq, rev.t_end + T0, rev.period, rev.angle_deg,
                                                               rev.dist_mm, rev.joints0, rev.joints1, rev.truth)), "scan3d")
            out.append(Scan("Stativ", "scan3d", e["seq"], e["t"], e["period"], e["angle"], e["dist"],
                            joints0=e["joints0"], joints1=e["joints1"], mount=mount, truth=e["truth"]))
        if t > delay:
            b.set_others([("Stativ", *a.truth()[:2])])
            a.set_others([("Trupp-1", *b.truth()[:2])])
            for rev in b.advance(t - delay):
                e = parse_scan_entry(revolution_to_json(Revolution(rev.seq, rev.t_end + T0 + delay, rev.period,
                                                                   rev.angle_deg, rev.dist_mm, truth=rev.truth)), "scan2d")
                out.append(Scan("Trupp-1", "scan2d", e["seq"], e["t"], e["period"], e["angle"], e["dist"],
                                truth=e["truth"]))
    out.sort(key=lambda s: s.t_end)
    return out, None
