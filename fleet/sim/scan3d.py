"""3D-Teil der Simulation: Lidar auf der Zwei-Motor-Halterung in einer extrudierten 2D-Welt.

Welt (Duck-Typing, fleet.sim.world.World): segments (M,4) x1 y1 x2 y2 in m = senkrechte Flaechen von
segment_z[:,0] bis segment_z[:,1] (fehlt das Feld: 0..wall_height), waagrechte Deckel tops
[(polygon, z), ...] (Tischplatten; optional), Boden z = 0 und Decke z = wall_height (unendliche Ebenen).
Gelenkbewegung: fleet.motors.SimMotors auf der Simulationsuhr (clock=None) mit dem Sweep-Muster aus
der Kommandozeile; die Strahlen benutzen die WAHRE Gelenkstellung je Punkt (inkl. abgerundeter
Umkehrpunkte), gemeldet werden nur joints0/joints1 - genau wie bei echter Hardware, der Server
interpoliert linear dazwischen.

    sim = Sim3D(world, args)          # args aus einem Parser mit add_args(parser)
    true_d, j0, j1 = sim.revolution(angle_deg, t_pts, poses)
    sim.last_incidence_cos            # |cos| Einfallswinkel je Strahl der letzten Umdrehung (optional)
"""
import numpy as np

from fleet import kinematics as kin
from fleet import motors as M

MAX_RANGE = 12.0


def add_args(parser):
    """--sweep, --pan, --tilt, --tilt-min, --tilt-max, --pan-min, --pan-max, --sweep-period, --pan-period,
    --mount-height, --mount-axes, --lidar-offset, --motor-vmax, --motor-amax"""
    M.add_sweep_args(parser)
    M.add_mount_args(parser)
    M._add_arg(parser, "--motor-vmax", type=float, default=300.0, help="Grad/s, Grenze der simulierten Motoren")
    M._add_arg(parser, "--motor-amax", type=float, default=1500.0, help="Grad/s^2, Grenze der simulierten Motoren")


def points_in_polygon(x, y, poly):
    """Gerade-Ungerade-Regel, vektorisiert ueber die Punkte: (N,), (N,), [(x,y),...] -> (N,) bool."""
    p = np.asarray(poly, float).reshape(-1, 2)
    inside = np.zeros(len(x), bool)
    if len(p) < 3:
        return inside
    q = np.roll(p, -1, axis=0)
    for (x1, y1), (x2, y2) in zip(p, q):
        if y1 == y2:
            continue
        cross = (y1 > y) != (y2 > y)
        xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
        inside ^= cross & (x < xc)
    return inside


def cast_extruded(segments, height, origins, dirs, max_range=MAX_RANGE, segment_z=None, tops=()):
    """Strahlen (N,3) Ursprung, (N,3) Einheitsrichtung gegen senkrecht extrudierte Segmente
    (segment_z (M,2) z_min..z_max je Segment, Standard 0..height), waagrechte Deckel
    tops [(polygon [(x,y),...], z), ...], Boden z=0 und Decke z=height.
    -> (dist (N,) m, inf = nichts innerhalb max_range; cos_inc (N,) |cos| des Einfallswinkels)"""
    o = np.asarray(origins, float)
    d = np.asarray(dirs, float)
    n = len(o)
    ox, oy, oz = o[:, 0], o[:, 1], o[:, 2]
    dx, dy, dz = d[:, 0], d[:, 1], d[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        s_floor = np.where(dz < -1e-9, -oz / dz, np.inf)
        s_ceil = np.where(dz > 1e-9, (height - oz) / dz, np.inf)
    s_floor[s_floor < 0] = np.inf
    s_ceil[s_ceil < 0] = np.inf
    best = np.minimum(s_floor, s_ceil)
    cos_inc = np.abs(dz).copy()
    if tops:
        polys = [np.asarray(pg, float).reshape(-1, 2) for pg, _ in tops]
        zt = np.array([float(z) for _, z in tops])
        bb = np.array([(pg[:, 0].min(), pg[:, 1].min(), pg[:, 0].max(), pg[:, 1].max()) for pg in polys])
        with np.errstate(divide="ignore", invalid="ignore"):
            st = (zt[None, :] - oz[:, None]) / dz[:, None]                   # (N,T)
        hx = ox[:, None] + st * dx[:, None]
        hy = oy[:, None] + st * dy[:, None]
        cand = ((np.abs(dz)[:, None] > 1e-9) & (st > 1e-9) & (st < best[:, None])
                & (hx >= bb[None, :, 0]) & (hx <= bb[None, :, 2]) & (hy >= bb[None, :, 1]) & (hy <= bb[None, :, 3]))
        for t in np.flatnonzero(cand.any(0)):                                   # nur Deckel mit Kandidaten
            idx = np.flatnonzero(cand[:, t])
            hit = idx[points_in_polygon(hx[idx, t], hy[idx, t], polys[t])]
            closer = st[hit, t] < best[hit]
            best[hit[closer]] = st[hit[closer], t]
    seg = np.asarray(segments, float).reshape(-1, 4)
    if segment_z is None:
        z_lo, z_hi = np.zeros(len(seg)), np.full(len(seg), float(height))
    else:
        sz = np.asarray(segment_z, float).reshape(-1, 2)
        z_lo, z_hi = sz[:, 0], sz[:, 1]
    if len(seg):
        # Segmente ausser Reichweite aller Strahlen weglassen (Urspruenge liegen dicht beieinander)
        c = o[:, :2].mean(0)
        r = np.sqrt(((o[:, :2] - c) ** 2).sum(1).max())
        p0, e0 = seg[:, :2], seg[:, 2:] - seg[:, :2]
        uu = np.clip(((c - p0) * e0).sum(1) / np.maximum((e0 ** 2).sum(1), 1e-18), 0, 1)
        near = np.flatnonzero(np.hypot(*(p0 + uu[:, None] * e0 - c).T) <= max_range + r)
        seg, z_lo, z_hi = seg[near], z_lo[near], z_hi[near]
    if len(seg):
        px, py = seg[:, 0], seg[:, 1]
        ex, ey = seg[:, 2] - px, seg[:, 3] - py
        # o + s d = p + u e  (2D, s = Laenge entlang des 3D-Einheitsstrahls); s = num_s/den, u = num_u/den
        den = np.multiply.outer(dx, ey)
        den -= np.multiply.outer(dy, ex)
        wx = px[None, :] - ox[:, None]
        wy = py[None, :] - oy[:, None]
        num_s = wx * ey[None, :]
        num_s -= wy * ex[None, :]
        num_u = wx * dy[:, None]
        num_u -= wy * dx[:, None]
        sg = np.sign(den)
        num_s *= sg
        num_u *= sg
        ad = np.abs(den, out=den)
        ok = (ad > 1e-12) & (num_s > 1e-9 * ad) & (num_u >= 0) & (num_u <= ad)
        i, j = np.nonzero(ok)
        if len(i):
            sv = num_s[i, j] / ad[i, j]
            zz = oz[i] + sv * dz[i]
            keep = (zz >= z_lo[j]) & (zz <= z_hi[j]) & (sv < best[i])
            i, j, sv = i[keep], j[keep], sv[keep]
        if len(i):
            order = np.lexsort((sv, i))                      # je Strahl der naechste Treffer zuerst
            i, j, sv = i[order], j[order], sv[order]
            first = np.r_[True, i[1:] != i[:-1]]
            i, j, sv = i[first], j[first], sv[first]
            best[i] = sv
            el = np.hypot(ex[j], ey[j])
            cos_inc[i] = np.abs(dx[i] * (-ey[j] / el) + dy[i] * (ex[j] / el))   # Normale des Segments
    best[best > max_range] = np.inf
    return best, np.clip(cos_inc, 0.0, 1.0)


class Sim3D:
    def __init__(self, world, args):
        self.world = world
        self.mount = kin.normalize_mount(M.mount_from_args(args))
        self.sweep = M.sweep_from_args(args)
        self.vmax = float(getattr(args, "motor_vmax", None) or 300.0)
        self.amax = float(getattr(args, "motor_amax", None) or 1500.0)
        self.max_range = MAX_RANGE
        self.segments = np.asarray(world.segments, float).reshape(-1, 4)
        self.height = float(getattr(world, "wall_height", 2.5) or 2.5)
        sz = getattr(world, "segment_z", None)          # optional (aeltere Welten: raumhohe Waende)
        self.segment_z = None if sz is None else np.asarray(sz, float).reshape(-1, 2)
        if self.segment_z is not None and len(self.segment_z) != len(self.segments):
            self.segment_z = None
        self.tops = list(getattr(world, "tops", None) or [])
        self.last_incidence_cos = None
        self._new_motors()

    def _new_motors(self):
        self.motors = M.SimMotors(vmax=self.vmax, amax=self.amax, clock=None)
        self.motors.start_sweep(self.sweep, snap=True)

    def joints_at(self, t):
        """Wahre Gelenkstellung (j1, j2) zur Simulationszeit t (Skalar)."""
        return self.motors.angles_at(float(t))

    def rays(self, angle_deg, j1, j2, poses):
        """Strahl-Ursprung und -Richtung im Weltrahmen je Punkt -> ((N,3), (N,3))."""
        m = self.mount
        R = kin.mount_rotation(m, j1, j2)                               # (N,3,3) Lidar -> Koerper
        a = np.radians(np.asarray(angle_deg, float))
        l = np.c_[np.sin(a), np.cos(a), np.zeros_like(a)]
        d_b = np.einsum("nij,nj->ni", R, l)
        o_b = R @ np.asarray(m["lidar_offset"], float)
        o_b[:, 2] += m["height"]
        P = np.asarray(poses, float)
        Rz = kin.rot("z", P[:, 2])
        d_w = np.einsum("nij,nj->ni", Rz, d_b)
        o_w = np.einsum("nij,nj->ni", Rz, o_b)
        o_w[:, :2] += P[:, :2]
        return o_w, d_w

    def revolution(self, angle_deg, t_pts, poses):
        """angle_deg (N,), t_pts (N,) s, poses (N,3) wahre Koerperpose je Punkt
        -> (wahre Distanz (N,) m, inf = nichts; joints0; joints1)"""
        a = np.asarray(angle_deg, float)
        t = np.asarray(t_pts, float)
        if len(a) == 0:
            j = self.joints_at(0.0 if self.motors._t is None else self.motors._t)
            return np.zeros(0), j, j
        # Umlaufdauer wie der Server (fleet.protocol.point_times): Winkelspanne <-> Zeitspanne
        au = a + 360.0 * np.r_[0, np.cumsum(np.diff(a) < -180.0)]
        span = au[-1] - au[0]
        period = (t[-1] - t[0]) * 360.0 / span if span > 1.0 and t[-1] > t[0] else 0.1
        t_end, t_start = float(t[-1]), float(t[-1]) - period
        if self.motors._t is not None and t_start < self.motors._t - 2.0:
            self._new_motors()                                  # Simulationsuhr zurueckgesetzt
        self.motors.angles_at(min(t_start, float(t[0])))       # Uhr starten / Verlauf sichern
        joints1 = self.motors.angles_at(t_end)
        joints0 = self.motors.angles_at(t_start)
        th, h1, h2 = self.motors.history(t_start - 0.01)
        th = np.asarray(th)
        j1 = np.interp(t, th, np.asarray(h1))
        j2 = np.interp(t, th, np.asarray(h2))
        o_w, d_w = self.rays(a, j1, j2, poses)
        dist, cos_inc = cast_extruded(self.segments, self.height, o_w, d_w, self.max_range,
                                       self.segment_z, self.tops)
        self.last_incidence_cos = cos_inc
        return dist, joints0, joints1
