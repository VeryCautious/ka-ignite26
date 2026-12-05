"""Simulation des Handkippens: menschliche Kippbewegung + RPLIDAR C1 in einer Sim-Welt (nur numpy).

HandMotion   Kippwinkel phi(t) wie von Hand: Startphase waagrecht still, dann hin und her mit
             ungleichmaessigem Tempo (Grundtempo je Zug 20..90 Grad/s, Schwankung +-30 %, weiche Anfahrt
             und Bremsung), Pausen an den Enden und zwischendrin, Umkehr an zufaelligen Enden (meist
             nahe 0 bzw. 150..181 Grad, manchmal frueher), Zittern (+-0,5 Grad, 4..9 Hz) und Wackeln in
             den anderen Achsen (+-1 Grad um Lidar-y und Hochachse, 0,2..1,5 Hz). Auf dem Tisch
             (phi <= 0) liegt das Brett auf: kein Zittern, kein Wackeln.
HandSim      Lidar am Scharnier an einer festen Pose der Welt. Aufbau wie HAND3D.md: Scharnier an der
             Tischkante, das Brett liegt bei phi = 0 auf dem Tisch, die Lidar-Nase (+y) zeigt zur Tischmitte,
             "Nase hoch" hebt das freie Brettende; bei 180 Grad haengt das Brett kopfueber vor der Kante.
             Tisch (Koerper y 0..0,8 m, Platte 1 cm unter der Achse) und die kippende Person daneben werden
             als zusaetzliche Hindernisse eingebaut. Strahlen mit der WAHREN Stellung je Punkt (inkl. Zittern/Wackeln, optional
             anderer Achsversatz/Hoehe als angegeben) -> fleet.sim.scan3d.cast_extruded ->
             fleet.sim.lidar.C1Model.measure. Die Wahrheit kommt getrennt zurueck (nie an den Schaetzer).

    sim = HandSim("office", pose=(2.0, 3.0, 0.0), mount_height=0.78, seed=1)
    rev, truth = sim.next_revolution()      # Revolution ohne joints; truth: phi0, phi1, phi_mid, ...
"""
import math

import numpy as np

from fleet import kinematics as kin
from fleet.protocol import Revolution, point_times
from fleet.sim.lidar import C1Model, SAMPLE_RATE
from fleet.sim.scan3d import cast_extruded


class HandMotion:
    """phi(t), wobble(t) in Grad auf einem 2-ms-Raster (vorab berechnet, length s)."""

    DT = 0.002

    def __init__(self, rng, start=3.5, length=120.0, speed=(20.0, 90.0), tremor=0.5, wobble=1.0,
                 pause=(0.0, 0.8), mid_pause_p=0.2, hi_range=(150.0, 181.0), lo_range=(0.0, 12.0),
                 partial_p=0.25, vertical=False):
        """vertical=True: senkrechter Start (Nase nach unten, phi = -90), dann langsam bis waagrecht oder
        weiter bis +90 und zurueck (hi_range/lo_range/speed werden dafuer ersetzt), freihaendig gehalten."""
        self.rng = rng
        if vertical:
            hi_range, lo_range, partial_p = (60.0, 95.0), (-95.0, -80.0), 0.35
            if speed == (20.0, 90.0):
                speed = (5.0, 20.0)
        n = int(length / self.DT) + 2
        t = np.arange(n) * self.DT
        cur, up = (-90.0 if vertical else 0.0), True
        phi = np.full(n, cur)
        i = int(start / self.DT)
        while i < n - 1:
            if vertical:     # bis waagrecht (manchmal) oder bis nahe senkrecht nach oben, zurueck nach unten
                tgt = ((rng.uniform(-5.0, 10.0) if rng.random() < partial_p else rng.uniform(*hi_range)) if up
                       else rng.uniform(*lo_range))
            elif up:
                tgt = rng.uniform(*hi_range) if rng.random() > partial_p else rng.uniform(60.0, 150.0)
            else:
                tgt = rng.uniform(*lo_range) if rng.random() > partial_p else rng.uniform(15.0, 60.0)
            v0 = rng.uniform(*speed)
            f, ph0 = rng.uniform(0.3, 1.2), rng.uniform(0, 2 * math.pi)
            mid = rng.uniform(0.3, 0.7) if rng.random() < mid_pause_p else None
            mid_len = rng.uniform(0.2, 0.7)
            dist = abs(tgt - cur)
            sgn = 1.0 if tgt > cur else -1.0
            done, v, tt = 0.0, 0.0, 0.0
            paused = False
            while done < dist and i < n - 1:
                rest = dist - done
                vt = v0 * (1.0 + 0.3 * math.sin(2 * math.pi * f * tt + ph0))
                vt = min(vt, speed[1])
                vt = min(vt, math.sqrt(2.0 * 300.0 * rest) + 2.0)      # weich abbremsen (300 Grad/s^2)
                acc = 400.0 * self.DT                                    # weich anfahren
                v = min(vt, v + acc) if vt > v else vt
                if mid is not None and not paused and done >= mid * dist:
                    k = int(mid_len / self.DT)
                    phi[i:i + k] = cur
                    i += k
                    paused, v = True, 0.0
                    continue
                step = min(v * self.DT, rest)
                cur += sgn * step
                done += step
                tt += self.DT
                i += 1
                if i < n:
                    phi[i] = cur
            k = int(rng.uniform(*pause) / self.DT)
            phi[i:i + k + 1] = cur
            i += k
            up = not up
        if not vertical:
            phi = np.maximum(phi, 0.0)
        self.t, self.phi_base = t, phi
        hold = np.ones_like(phi) if vertical else np.clip(phi / 3.0, 0.0, 1.0)   # auf dem Tisch: ruhig
        hold[t < start] = 0.3 if vertical else 0.0                                # Freihand: nie ganz ruhig
        self.tremor = hold * self._noise(t, (4.0, 9.0), tremor)
        self.wy = hold * self._noise(t, (0.2, 1.5), wobble)
        self.wz = hold * self._noise(t, (0.2, 1.5), wobble)
        self.phi = phi + self.tremor if vertical else np.maximum(phi + self.tremor, 0.0)
        self.start = start

    def _noise(self, t, band, amp):
        if amp <= 0:
            return np.zeros_like(t)
        out = np.zeros_like(t)
        for _ in range(3):
            out += np.sin(2 * math.pi * self.rng.uniform(*band) * t + self.rng.uniform(0, 2 * math.pi))
        return out * (amp / 3.0)

    def at(self, tq):
        """-> (phi, wy, wz) Grad je Zeitpunkt (Felder)."""
        tq = np.asarray(tq, float)
        return (np.interp(tq, self.t, self.phi), np.interp(tq, self.t, self.wy), np.interp(tq, self.t, self.wz))


def _box(cx, cy, w, d, th):
    """Rechteck (Koerperrahmen, Mitte cx,cy, Breite w in x, Tiefe d in y) -> Ecken im Weltrahmen (th rad)."""
    c = np.array([[-w / 2, -d / 2], [w / 2, -d / 2], [w / 2, d / 2], [-w / 2, d / 2]]) + (cx, cy)
    return c


class HandSim:
    """Lidar am Scharnier einer festen Pose; next_revolution() liefert (Revolution ohne joints, Wahrheit)."""

    def __init__(self, world, pose=None, mount_height=0.78, offset=(0.0, 0.0, 0.0), seed=0, motion=None,
                 table=True, person=True, noise_scale=1.0, drop_scale=1.0, motion_kw=None,
                 person_behind=False, height_wobble=0.0, shift_wobble=0.0, angle_offset=0.0):
        """person_behind: Bedienerkoerper hinter dem Lidar (Freihand); height_wobble/shift_wobble: m,
        langsame Hoehen-/Seitenverschiebung des Drehpunkts (Freihand); angle_offset: Grad, so viel ist die
        0-Grad-Richtung des Lidars gegen die Geometrie verdreht (Nutzer weiss nicht, wo vorne ist)."""
        from fleet.sim.world import load_world

        self.world = load_world(world) if isinstance(world, str) else world
        self.rng = np.random.default_rng(seed)
        if pose is None:
            pose = self.world.spawns[0]
        self.pose = (float(pose[0]), float(pose[1]), float(pose[2]))
        self.h = float(mount_height)
        self.off = np.asarray(offset, float).reshape(3)
        self.lidar = C1Model(noise_scale=noise_scale, drop_scale=drop_scale)
        self.motion = motion or HandMotion(self.rng, **(motion_kw or {}))
        seg = [np.asarray(self.world.segments, float).reshape(-1, 4)]
        sz = [np.asarray(getattr(self.world, "segment_z", np.tile([0, self.world.wall_height],
                                                                  (len(seg[0]), 1))), float).reshape(-1, 2)]
        tops = list(getattr(self.world, "tops", []) or [])
        extra = []
        if table:      # Tisch VOR dem Lidar (Koerper +y), Scharnier an seiner Kante y = 0, Platte 1 cm unter der Achse
            extra.append((_box(0.0, 0.40, 1.4, 0.8, 0), 0.0, self.h - 0.01, True))
        if person and person_behind:   # Bediener steht hinter dem Lidar (Koerper -y), Freihand
            extra.append((_box(0.0, -0.50, 0.45, 0.28, 0), 0.0, 1.80, True))
        elif person:   # Person rechts neben dem Tisch, haelt das Brett
            extra.append((_box(1.0, 0.30, 0.45, 0.28, 0), 0.0, 1.75, True))
        self.height_wobble, self.shift_wobble = float(height_wobble), float(shift_wobble)
        self.angle_offset = float(angle_offset)
        self._wf = self.rng.uniform(0.05, 0.2, 3)
        self._wp = self.rng.uniform(0, 2 * math.pi, 3)
        x, y, th = self.pose
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        for corners, z0, z1, top in extra:
            cw = corners @ R.T + (x, y)
            s = np.c_[cw, np.roll(cw, -1, axis=0)]
            seg.append(s)
            sz.append(np.tile([z0, z1], (4, 1)))
            if top:
                tops.append(([tuple(p) for p in cw.tolist()], z1))
        self.segments = np.concatenate(seg)
        self.segment_z = np.concatenate(sz)
        self.tops = tops
        self.H = float(self.world.wall_height)
        self.t = 0.0
        self.seq = 0
        self._next()

    def _next(self):
        ang = self.lidar.revolution_angles(self.rng)
        period = self.lidar.period
        au = ang + 360.0 * np.r_[0, np.cumsum(np.diff(ang) < -180.0)]
        span = (au[-1] - au[0]) / 360.0 * period
        self._rev = (ang, period, self.t + span)

    def next_end(self):
        return self._rev[2]

    def rays(self, angle_deg, phi, wy, wz):
        """Ursprung/Richtung im Weltrahmen je Punkt (wahre Stellung inkl. Wackeln)."""
        R = kin.rot("z", np.radians(wz)) @ kin.rot("y", np.radians(wy)) @ kin.rot("x", np.radians(phi))
        a = np.radians(angle_deg)
        l = np.c_[np.sin(a), np.cos(a), np.zeros_like(a)]
        d_b = np.einsum("nij,nj->ni", R, l)
        o_b = R @ self.off
        o_b[:, 2] += self.h
        if self.height_wobble or self.shift_wobble:      # Freihand: Drehpunkt wandert langsam
            tt = self._tq
            o_b[:, 2] += self.height_wobble * np.sin(2 * math.pi * self._wf[0] * tt + self._wp[0])
            o_b[:, 0] += self.shift_wobble * np.sin(2 * math.pi * self._wf[1] * tt + self._wp[1])
            o_b[:, 1] += self.shift_wobble * np.sin(2 * math.pi * self._wf[2] * tt + self._wp[2])
        x, y, th = self.pose
        Rz = kin.rot("z", th)
        o_w = o_b @ Rz.T
        o_w[:, :2] += (x, y)
        return o_w, d_b @ Rz.T

    def next_revolution(self):
        ang, period, t_end = self._rev
        t_pts = point_times(ang, t_end, period)
        phi, wy, wz = self.motion.at(t_pts)
        self._tq = t_pts
        o, d = self.rays(ang, phi, wy, wz)
        dist, cos_inc = cast_extruded(self.segments, self.H, o, d, self.lidar.max_range, self.segment_z, self.tops)
        mm = self.lidar.measure(dist, self.rng, cos_inc)
        keep = mm > 0
        self.seq += 1
        p0, _, _ = self.motion.at([t_end - period])
        p1, _, _ = self.motion.at([t_end])
        pm, _, _ = self.motion.at([t_end - period / 2])
        truth = {"phi0": float(p0[0]), "phi1": float(p1[0]), "phi_mid": float(pm[0]),
                 "phi_pts": phi[keep], "t_end": t_end, "period": period,
                 "moving": bool(t_end > self.motion.start)}
        ang_out = (ang[keep] + self.angle_offset) % 360.0 if self.angle_offset else ang[keep]
        rev = Revolution(self.seq, t_end, period, ang_out, mm[keep], truth=self.pose)
        self.t = t_end + 1.0 / SAMPLE_RATE
        self._next()
        return rev, truth

    def advance(self, t_target):
        """Alle Umdrehungen bis Simulationszeit t_target -> [(Revolution, Wahrheit)]."""
        out = []
        while self._rev[2] <= t_target:
            out.append(self.next_revolution())
        return out


def free_poses(world, n, rng, clearance=1.2):
    """Zufaellige Scharnier-Posen mit Platz fuer Tisch + Person (Abstand zu allen Segmenten)."""
    b = world.bounds
    out = []
    for _ in range(5000):
        if len(out) >= n:
            break
        x, y = rng.uniform(b[0], b[2]), rng.uniform(b[1], b[3])
        if world.is_free((x, y), radius=clearance):
            out.append((x, y, rng.uniform(-math.pi, math.pi)))
    return out
