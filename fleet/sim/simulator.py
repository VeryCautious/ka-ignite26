"""Eine simulierte Einsatzkraft: Bewegung + Lidar -> fleet.protocol.Revolution (nur numpy).

Ohne Uhr steppbar: advance(t) rechnet bis zur Simulationszeit t und liefert alle fertigen Umdrehungen.
Die Sim-Quelle (fleet/sources/sim.py) treibt das in Echtzeit, Tests beliebig schnell.

Je Umdrehung (wie in ARCHITECTURE.md): Winkel (C1Model) -> Zeit je Punkt (wie der Server sie aus dem
Winkel rechnet, fleet.protocol.point_times) -> wahre Sensorpose je Punkt (Historie, interpoliert ->
echte Bewegungsverzerrung) -> 2D-Raycast + andere Kraefte als Kreise | 3D: Sim3D.revolution ->
C1Model.measure -> Punkte ohne Echo entfernen -> Revolution(truth = wahre Pose bei t_end).
"""
import math

import numpy as np

from fleet.protocol import Revolution, point_times
from fleet.sim.lidar import C1Model, SAMPLE_RATE, carrier_occlusion
from fleet.sim.motion import Autopilot, ManualControl, Walker
from fleet.sim.world import load_world

OTHER_RADIUS = 0.25   # m, andere Einsatzkraefte als Kreise
OTHER_TTL = 1.0       # s, so lange gilt eine gemeldete Position


class Simulator:
    def __init__(self, world, spawn=0, seed=None, control="auto", lidar=None, noise_scale=1.0,
                 body_deg=65.0, sim3d=None, dt=0.01, wobble=True, speed=(1.0, 1.4)):
        self.world = load_world(world)
        self.rng = np.random.default_rng(seed)
        self.lidar = lidar or C1Model(noise_scale=noise_scale)
        self.body_deg = float(body_deg)
        self.sim3d = sim3d
        self.dt = float(dt)
        pose = self._spawn(spawn)
        self.walker = Walker(self.world, pose, self.rng, wobble=wobble)
        self.autopilot = None
        self.speed_range = speed
        self.manual = ManualControl()
        self.mode = control
        if control == "auto":
            self._ensure_autopilot()
        self.t = 0.0
        self.seq = 0
        self.others = {}          # name -> (x, y, t)
        self._next_rev()

    def _spawn(self, spawn):
        sp = self.world.spawns
        if spawn is None:
            spawn = 0
        if isinstance(spawn, (tuple, list)):
            x, y = float(spawn[0]), float(spawn[1])
            th = math.radians(float(spawn[2])) if len(spawn) > 2 else 0.0
            return x, y, th
        return sp[int(spawn) % len(sp)]

    def _ensure_autopilot(self):
        if self.autopilot is None:
            self.autopilot = Autopilot(self.world, self.rng, (self.walker.x, self.walker.y), speed=self.speed_range)

    def set_mode(self, mode):
        if mode == "auto":
            self._ensure_autopilot()
            self.autopilot.state = "PLANEN"
        else:
            self.manual.stop()
        self.mode = mode

    def toggle_mode(self):
        self.set_mode("manual" if self.mode == "auto" else "auto")
        return self.mode

    def set_others(self, others, t=None):
        """others: [(name, x, y), ...] wahre Positionen anderer Kraefte im Sim-Weltrahmen."""
        t = self.t if t is None else t
        for o in others or []:
            try:
                self.others[str(o[0])] = (float(o[1]), float(o[2]), t)
            except (TypeError, ValueError, IndexError):
                pass

    def _live_others(self):
        return [(x, y) for x, y, t0 in self.others.values() if self.t - t0 <= OTHER_TTL]

    # -- Umdrehungen ------------------------------------------------------------------------
    def _next_rev(self, t_start=None):
        ang = self.lidar.revolution_angles(self.rng)
        period = self.lidar.period
        au = ang + 360.0 * np.r_[0, np.cumsum(np.diff(ang) < -180.0)]
        span = (au[-1] - au[0]) / 360.0 * period
        t0 = self.t if t_start is None else t_start
        self._rev = (ang, period, t0 + span)

    def _build_rev(self):
        ang, period, t_end = self._rev
        t_pts = point_times(ang, t_end, period)
        poses = self.walker.poses_at(t_pts)
        if self.sim3d is not None:
            true_d, j0, j1 = self.sim3d.revolution(ang, t_pts, poses)
            inc = getattr(self.sim3d, "last_incidence_cos", None)
            if inc is not None and len(inc) != len(ang):
                inc = None
            mm = self.lidar.measure(np.asarray(true_d, float), self.rng, inc)
        else:
            a = np.radians(ang)
            sx, sy = np.sin(a), np.cos(a)              # Lidar: x = d sin a, y = d cos a
            c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
            dirs = np.c_[c * sx - s * sy, s * sx + c * sy]
            circles = [(x, y, OTHER_RADIUS) for x, y in self._live_others()]
            d, cos_inc, seg = self.world.raycast_ex(poses[:, :2], dirs, self.lidar.max_range,
                                                    circles if circles else None)
            refl = np.where(seg >= 0, self.world.reflectivity[np.maximum(seg, 0)], 0.8)
            d = carrier_occlusion(ang, d, self.rng, width_deg=self.body_deg)
            body = np.isfinite(d) & (d < 0.5)
            cos_inc = np.where(body, 1.0, cos_inc)
            mm = self.lidar.measure(d, self.rng, cos_inc, refl)
            j0 = j1 = None
        keep = mm > 0
        truth = tuple(float(v) for v in self.walker.pose_at(t_end))
        self.seq += 1
        return Revolution(self.seq, t_end, period, ang[keep], mm[keep], j0, j1, truth)

    def advance(self, t_target):
        """Simulation bis t_target (s) rechnen -> Liste fertiger Revolution (t_end in Simulationszeit)."""
        out = []
        while self.t + self.dt <= t_target + 1e-12:
            ctrl = self.autopilot if self.mode == "auto" else self.manual
            self.walker.others = self._live_others()
            self.walker.set_command(*ctrl.control(self.walker, self.t))
            self.walker.step(self.dt)
            self.t = self.walker.t
            while self.t >= self._rev[2]:
                rev = self._build_rev()
                out.append(rev)
                self._next_rev(rev.t_end + 1.0 / SAMPLE_RATE)
        return out

    def truth(self):
        return self.walker.sensor_pose()
