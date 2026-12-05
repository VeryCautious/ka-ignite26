"""Posenschaetzung fuer einen gekippten/geschwenkten Lidar (scan3d) - das Kernproblem beim Gehen.

Drei Verfahren mit derselben Schnittstelle  loc.process(scan[, imu]) -> Estimate(pose, good, state, info):

Baseline2D     heute: Pose der 2D-Engine (scan.pose_hint). Die 2D-Engine ordnet nur Umdrehungen mit waagrechter
               Messebene ein (roll180: ~2 je Periode); dazwischen bleibt ihre Pose stehen.
Virtual2D      "virtueller 2D-Scan": 3D-Punkte jeder Umdrehung im Hoehenband [z_lo, z_hi] (Standard 0,3..2,0 m,
               senkrechte Strukturen ohne Boden/Decke) ueber ein kurzes Zeitfenster (0,4 s) mit
               Bewegungsvorhersage gesammelt und als 2D-Scan einer eigenen fleetmap.FleetMap gegeben.
               Ergebnis: schwach - steile Messebenen liefern nur zwei Wandstreifen, und die 2D-Freiraumlogik
               stimmt fuer projizierte 3D-Strahlen nicht (ein Strahl ueber ein Regal hinweg loescht es).
ICP3D          3D-Scan-zu-Karte mit Filter (Standard):
               Karte      Voxel 10 cm (Schwerpunkte); Teilkarte um die Kraft (cKDTree, alle 0,5 s neu) mit Normalen
                          (PCA); senkrechte ebene Stellen, dazu einzelne waagrechte Streifen als senkrechte Wand
                          (entfernte Waende sieht eine Umdrehung oft nur auf einer Hoehe); waagrechte Flaechen
                          (Boden/Decke/Tisch) separat, Scanpunkte dort werden ignoriert.
               Abgleich   icp6: Punkt-zu-Ebene-ICP jeder Umdrehung (ein Faecher im Raum) ueber Pose UND
                          Geschwindigkeit (x, y, theta, vx, vy, omega) - die Geschwindigkeit entzerrt die Umdrehung;
                          Zuordnung nur, wenn die Scanlinie in der Kartenflaeche liegt; Huber-Gewichte.
                          Entartung: Richtungen, die eine Umdrehung kaum festlegt (z.B. Messebene quer zur
                          Gehrichtung bei roll180 um 90 Grad), werden der Vorhersage ueberlassen (_clip_info).
               Filter     Zustand (x, y, theta, vx, vy, omega), konstante Geschwindigkeit mit Abklingen, Messung =
                          ICP-Information (Informationsform, Mindest-Messunsicherheit). Optional IMU (Drehrate +
                          Beschleunigung) als Steuergroesse - heute nicht im Protokoll, als Experiment.
               Torwaechter (wie fleetmap.process): erklaerte Punkte, Restfehler, Mahalanobis-Sprung,
                          Geschwindigkeitssprung, Freiraum-Widerspruch (Punkte in beobachtetem freiem Raum),
                          Eindeutigkeit entlang der unsichersten Richtung, Wiederfinden erst nach zwei
                          bestaetigenden Umdrehungen. Nur gute Umdrehungen kommen in die Karte.
               Zustand    VERFOLGT nur bei sigma_pos <= 15 cm und frischem gutem Abgleich, sonst UNSICHER bzw.
                          VERLOREN (sigma > 60 cm) - eine unsichere Pose wird nicht als sicher gemeldet.
               Start      Pose der 2D-Engine (pose_hint), damit alle Engines denselben Kartenrahmen haben; ohne
                          2D-Pose und bei leerer Karte nach 2 s (0, 0, 0).

Koordinaten wie fleet.kinematics: Koerper x rechts, y vorne, z oben; Pose (x, y, theta), p_welt = Rz p + t.
"""
import math
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from fleet import kinematics as kin

MIN_RANGE, MAX_RANGE = 0.3, 12.0
SELF_RADIUS = 0.3


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], float(wrap(a[2] + b[2])))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), float(wrap(-a[2])))


def transform3(pose, pts):
    """(N,3) Koerper -> Welt."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    out = np.empty_like(pts)
    out[:, 0] = c * pts[:, 0] - s * pts[:, 1] + pose[0]
    out[:, 1] = s * pts[:, 0] + c * pts[:, 1] + pose[1]
    out[:, 2] = pts[:, 2]
    return out


def scan_body(scan, min_range=MIN_RANGE, max_range=MAX_RANGE, self_radius=SELF_RADIUS):
    """scan3d -> (Koerperpunkte (N,3), dt (N,) = t_pts - t_end <= 0, Distanz (N,)). Eigene Abschattung
    (Zylinder self_radius unterhalb des Drehpunkts) wird verworfen."""
    d = scan.dist_mm / 1000.0
    keep = (d >= min_range) & (d <= max_range)
    if scan.joints is None or not keep.any():
        return np.zeros((0, 3)), np.zeros(0), np.zeros(0)
    jt = scan.joints[keep]
    body = kin.body_points(scan.mount, scan.angle_deg[keep], d[keep], jt[:, 0], jt[:, 1])
    dt = scan.t_pts[keep] - scan.t_end
    dk = d[keep]
    if self_radius > 0:
        own = (body[:, 0] ** 2 + body[:, 1] ** 2 < self_radius ** 2) & (body[:, 2] < scan.mount["height"] + 0.1)
        body, dt, dk = body[~own], dt[~own], dk[~own]
    return body, dt, dk


def deskew(body, dt, vel):
    """Punkte (Koerperrahmen zur Messzeit) -> Koerperrahmen bei t_end, konstante Geschwindigkeit
    vel = (vx, vy, omega) im Koerperrahmen."""
    if vel is None or not np.any(vel) or len(body) == 0:
        return body
    a = vel[2] * dt
    c, s = np.cos(a), np.sin(a)
    out = body.copy()
    out[:, 0] = c * body[:, 0] - s * body[:, 1] + vel[0] * dt
    out[:, 1] = s * body[:, 0] + c * body[:, 1] + vel[1] * dt
    return out


def voxel_down3(p, size):
    if len(p) == 0:
        return p
    keys = np.floor(p / size).astype(np.int64)
    k = (keys[:, 0] << 42) ^ (keys[:, 1] << 21) ^ keys[:, 2]
    _, idx, inv = np.unique(k, return_index=True, return_inverse=True)
    cnt = np.bincount(inv)
    out = np.stack([np.bincount(inv, weights=p[:, i]) for i in range(3)], 1) / cnt[:, None]
    return out


def predict(pose, vel, dt):
    return compose(pose, (vel[0] * dt, vel[1] * dt, vel[2] * dt))


def body_velocity(p0, p1, dt):
    """Geschwindigkeit im Koerperrahmen von p0 nach p1."""
    rel = compose(inverse(p0), p1)
    return np.array([rel[0] / dt, rel[1] / dt, rel[2] / dt])


@dataclass
class Estimate:
    pose: tuple = None          # (x, y, theta) oder None
    good: bool = False          # Abgleich bestanden (Torwaechter)
    state: str = "WARTET"       # WARTET / VERFOLGT / UNSICHER
    info: dict = None


# ==========================================================================================
class Baseline2D:
    """Heute: Pose der 2D-Engine (pose_hint)."""
    name = "baseline2d"

    def process(self, scan):
        h = scan.pose_hint
        if h is None:
            return Estimate(None, False, "WARTET")
        return Estimate(tuple(float(v) for v in h[:3]), True, "VERFOLGT")


# ==========================================================================================
class Virtual2D:
    """Virtueller 2D-Scan aus dem Hoehenband, eigene FleetMap."""
    name = "virtual2d"

    def __init__(self, z_lo=0.3, z_hi=2.0, window=0.4, min_r=0.5, min_sectors=5):
        import fleetmap
        self.fm = fleetmap.FleetMap()
        self.min_sectors = min_sectors
        self.z_lo, self.z_hi, self.window, self.min_r = z_lo, z_hi, window, min_r
        self.hist = {}         # name -> [(t_end, pose, pts2 (N,2) Koerper bei t_end)]
        self.vel = {}
        self.last = {}         # name -> (t, pose)

    def process(self, scan):
        name = scan.agent
        body, dt, _ = scan_body(scan, min_range=self.min_r)
        vel = self.vel.get(name, np.zeros(3))
        b = deskew(body, dt, vel)
        sel = (b[:, 2] >= self.z_lo) & (b[:, 2] <= self.z_hi)
        pts = b[sel, :2]
        t = scan.t_end
        last = self.last.get(name)
        pred = predict(last[1], vel, t - last[0]) if last is not None and last[1] is not None else (0.0, 0.0, 0.0)
        hist = [h for h in self.hist.get(name, []) if t - h[0] <= self.window + 1e-6]
        allp = [pts]
        if last is not None and last[1] is not None:
            inv = inverse(pred)
            for (tk, pk, ptk) in hist:
                rel = compose(inv, pk)
                c, s = math.cos(rel[2]), math.sin(rel[2])
                allp.append(np.c_[c * ptk[:, 0] - s * ptk[:, 1] + rel[0], s * ptk[:, 0] + c * ptk[:, 1] + rel[1]])
        P = np.vstack(allp)
        a = self.fm.agents.get(name)
        # nur Scans mit genug Rundumsicht an fleetmap geben (steile Messebene: nur zwei Wandstreifen links/rechts)
        sectors = len(np.unique((np.degrees(np.arctan2(P[:, 0], P[:, 1])) // 45).astype(int))) if len(P) else 0
        if len(P) >= 30 and sectors >= self.min_sectors:
            self.fm.process(name, np.full(len(P), t), P)
            a = self.fm.agents[name]
        pose = a.pose if a is not None else None
        state = a.state if a is not None else "WARTET"
        if pose is not None:
            pose = tuple(float(v) for v in pose)
            if last is not None and last[1] is not None and t > last[0]:
                v_new = body_velocity(last[1], pose, t - last[0])
                if np.hypot(v_new[0], v_new[1]) < 3.0 and abs(v_new[2]) < 4.0:
                    self.vel[name] = 0.5 * vel + 0.5 * v_new
            self.last[name] = (t, pose)
            hist.append((t, pose, pts))
        self.hist[name] = hist
        return Estimate(pose, state == "VERFOLGT", state)


# ==========================================================================================
class LocMap3D:
    """Gemeinsame Lokalisierungskarte: Voxel (Schwerpunkt + Zaehler), Teilkarten mit Normalen."""

    def __init__(self, voxel=0.1, max_voxels=3_000_000):
        self.voxel = voxel
        self.max_voxels = max_voxels
        self.index = {}
        self.cnt = np.zeros(1 << 15, np.int32)
        self.sum = np.zeros((1 << 15, 3), np.float64)
        self.n = 0
        self.version = 0

    def add(self, pts):
        if len(pts) == 0:
            return
        ijk = np.floor(pts / self.voxel).astype(np.int64) + (1 << 20)
        keys = (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2]
        uk, inv = np.unique(keys, return_inverse=True)
        cnt = np.bincount(inv, minlength=len(uk))
        sums = np.stack([np.bincount(inv, weights=pts[:, k], minlength=len(uk)) for k in range(3)], 1)
        rows = np.empty(len(uk), np.int64)
        idx, n = self.index, self.n
        for i, k in enumerate(uk.tolist()):
            r = idx.get(k)
            if r is None:
                if n >= self.max_voxels:
                    r = -1
                else:
                    r = idx[k] = n
                    n += 1
            rows[i] = r
        if n > len(self.cnt):
            size = max(2 * len(self.cnt), n)
            self.cnt = np.concatenate([self.cnt, np.zeros(size - len(self.cnt), np.int32)])
            self.sum = np.concatenate([self.sum, np.zeros((size - len(self.sum), 3))])
        self.n = n
        ok = rows >= 0
        self.cnt[rows[ok]] += cnt[ok].astype(np.int32)
        self.sum[rows[ok]] += sums[ok]
        self.version += 1

    def points(self, center=None, radius=None):
        c = self.cnt[:self.n]
        p = self.sum[:self.n] / np.maximum(c, 1)[:, None]
        if center is not None:
            near = (p[:, 0] - center[0]) ** 2 + (p[:, 1] - center[1]) ** 2 <= radius ** 2
            p, c = p[near], c[near]
        return p, c

    def floor_ceiling(self, p=None):
        """Grobe Boden-/Deckenhoehe aus der Karte (Quantile der z-Werte), fuer die Linienklassifikation."""
        if p is None:
            p, _ = self.points()
        if len(p) < 50:
            return -0.5, 10.0
        return float(np.percentile(p[:, 2], 0.5)), float(np.percentile(p[:, 2], 99.5))

    def submap(self, center, radius, k=12, max_nb=0.35, vertical_max_nz=0.6):
        """Teilkarte fuer den ICP: senkrechte, ebene Stellen -> SubMap oder None."""
        p, c = self.points(center, radius)
        if len(p) < 30:
            return None
        tree = cKDTree(p)
        kk = min(k, len(p))
        d, idx = tree.query(p, k=kk, workers=-1)
        valid = d <= max_nb
        w = valid[..., None].astype(float)
        nv = np.maximum(valid.sum(1), 1)[:, None]
        nb = p[idx]
        mean = (nb * w).sum(1) / nv
        q = (nb - mean[:, None, :]) * w
        cov = np.einsum("mki,mkj->mij", q, q) / nv[..., None]
        ev, evec = np.linalg.eigh(cov)
        n = evec[:, :, 0]
        enough = valid.sum(1) >= 5
        planar = (ev[:, 0] < 0.08 * np.maximum(ev[:, 1], 1e-12)) & enough & (ev[:, 1] > (0.03) ** 2)
        vert = planar & (np.abs(n[:, 2]) < vertical_max_nz)
        # Einzelne waagrechte Streifen (weit entfernte Waende sieht eine Umdrehung oft nur auf einer Hoehe):
        # linienfoermig, Richtung waagrecht -> Annahme senkrechte Wand, Normale waagrecht quer zur Linie.
        # Nicht am Boden/an der Decke (dort sind waagrechte Linien Boden-/Deckenstreifen).
        dirv = evec[:, :, 2]
        zlo, zhi = self.floor_ceiling(p)
        line = (~planar & enough & (ev[:, 1] < 0.15 * ev[:, 2]) & (np.abs(dirv[:, 2]) < 0.35)
                & (p[:, 2] > zlo + 0.12) & (p[:, 2] < zhi - 0.12))
        n = n.copy()
        n[line] = np.c_[-dirv[line, 1], dirv[line, 0], np.zeros(line.sum())]
        vert |= line
        if vert.sum() < 30:
            return None
        P, N = p[vert], n[vert]
        N[:, 2] = 0.0
        N /= np.maximum(np.linalg.norm(N, axis=1), 1e-9)[:, None]
        hor = planar & (np.abs(n[:, 2]) > 0.85)
        htree = cKDTree(p[hor]) if hor.sum() >= 10 else None
        return SubMap(P, N, cKDTree(P), center, self.version, htree)


class SubMap:
    def __init__(self, points, normals, tree, center, version, htree=None):
        self.points, self.normals, self.tree, self.center, self.version = points, normals, tree, center, version
        self.htree = htree           # waagrechte Flaechen (Boden, Decke, Tische): Scanpunkte dort ignorieren


def scan_tangents(body, max_gap=0.25):
    """Richtung der Scanlinie je Punkt (Messreihenfolge, Nachbarn i-1/i+1), (N,3), 0 = unbekannt
    (Tiefensprung). Fuer die Zuordnung: auf einer Flaeche liegt die Scanlinie IN der Flaeche (t . n ~ 0)."""
    n = len(body)
    t = np.zeros((n, 3))
    if n < 3:
        return t
    d = body[2:] - body[:-2]
    L = np.linalg.norm(d, axis=1)
    rng = np.linalg.norm(body[1:-1], axis=1)
    ok = (L > 1e-6) & (L < max_gap + 0.03 * rng)
    t[1:-1][ok] = d[ok] / L[ok, None]
    return t


SCALE6 = np.array([1.0, 1.0, 1.0, 0.15, 0.15, 0.15])
# Geschwindigkeits-Richtungen werden im Massstab u = v * 0.15 s geprueft: mit h_min_sigma 1,5 cm traegt eine
# Umdrehung nur dann zur Geschwindigkeit bei, wenn sie sie auf ~0,1 m/s festlegt (sonst springt sie)


def _clip_info(H, g, h_min, scale=None):
    """Entartung: Richtungen, die die Umdrehung kaum festlegt (Eigenwert < h_min, im skalierten Raum),
    ganz der Vorhersage ueberlassen (Information und Gradient dort 0) - sonst ziehen wenige Kanten oder
    Fehlzuordnungen die Pose entlang eines Flurs davon."""
    if h_min <= 0:
        return H, g
    S = np.ones(len(g)) if scale is None else 1.0 / scale   # Ableitung nach u = v * scale
    Hs = H * S[:, None] * S[None, :]
    ev, V = np.linalg.eigh(Hs)
    keep = ev >= h_min
    if keep.all():
        return H, g
    Vk = V[:, keep]
    Hs2 = (Vk * ev[keep]) @ Vk.T
    gs2 = Vk @ (Vk.T @ (g * S))
    return Hs2 / S[:, None] / S[None, :], gs2 / S


def _residuals(x6, src, dt, tan, has_t, sub, max_d, tan_max):
    """Weltpunkte mit konstanter Geschwindigkeit: Pose zur Messzeit = (x + vx dt, y + vy dt, th + w dt).
    -> (maske, r, J (M,6)) fuer die zugeordneten Punkte."""
    x, y, th, vx, vy, w = x6
    thi = th + w * dt
    c, s = np.cos(thi), np.sin(thi)
    lx = c * src[:, 0] - s * src[:, 1]
    ly = s * src[:, 0] + c * src[:, 1]
    wx = lx + x + vx * dt
    wy = ly + y + vy * dt
    pw = np.c_[wx, wy, src[:, 2]]
    d, j = sub.tree.query(pw, distance_upper_bound=max_d)
    m = np.isfinite(d)
    if m.any():
        jj = np.where(m, j, 0)
        nrm = sub.normals[jj]
        tx = c * tan[:, 0] - s * tan[:, 1]
        ty = s * tan[:, 0] + c * tan[:, 1]
        m &= ~(has_t & (np.abs(tx * nrm[:, 0] + ty * nrm[:, 1]) > tan_max))   # Scanlinie in der Flaeche?
    if not m.any():
        return m, np.zeros(0), np.zeros((0, 6))
    jj = j[m]
    nrm = sub.normals[jj]
    q = sub.points[jj]
    r = nrm[:, 0] * (wx[m] - q[:, 0]) + nrm[:, 1] * (wy[m] - q[:, 1])
    dth = -nrm[:, 0] * ly[m] + nrm[:, 1] * lx[m]
    dtm = dt[m]
    J = np.c_[nrm[:, 0], nrm[:, 1], dth, nrm[:, 0] * dtm, nrm[:, 1] * dtm, dth * dtm]
    return m, r, J


def icp6(src, dt, tan, sub, x_pred, P_pred, max_dists=(0.4, 0.2, 0.1), iters=(6, 5, 5), huber=0.03,
         sigma2=0.02 ** 2, tan_max=0.5, h_min=0.0):
    """Punkt-zu-Ebene-ICP (MAP) ueber Pose UND Geschwindigkeit (x, y, theta, vx, vy, omega; Weltrahmen):
    die Geschwindigkeit entzerrt die Umdrehung (0,1 s, bei 1 m/s 10 cm) und wird dabei mitgeschaetzt.
    src (N,3) Koerperpunkte zur Messzeit, dt (N,) Messzeit - t_end (<= 0), tan (N,3) Scanlinien-Richtung,
    x_pred (6,), P_pred (6,6) Vorhersage. -> (x (6,), H (6,6) Scan-Information, g (6,) Scan-Gradient, m)"""
    x = np.array(x_pred, float)
    Pinv = np.linalg.inv(P_pred)
    has_t = np.abs(tan).sum(1) > 0
    H, g = np.zeros((6, 6)), np.zeros(6)
    m = np.zeros(len(src), bool)
    for max_d, n_it in zip(max_dists, iters):
        for _ in range(n_it):
            m, r, J = _residuals(x, src, dt, tan, has_t, sub, max_d, tan_max)
            if m.sum() < 10:
                return x, np.zeros((6, 6)), np.zeros(6), m
            ar = np.abs(r)
            w = np.where(ar <= huber, 1.0, huber / np.maximum(ar, 1e-12)) / sigma2
            H, g = _clip_info(J.T @ (J * w[:, None]), J.T @ (w * r), h_min, SCALE6)
            dpr = x - x_pred
            dpr[2] = wrap(dpr[2])
            try:
                delta = -np.linalg.solve(H + Pinv, g + Pinv @ dpr)
            except np.linalg.LinAlgError:
                return x, np.zeros((6, 6)), np.zeros(6), m
            x = x + delta
            if np.abs(delta[:3]).max() < 2e-4 and np.abs(delta[3:]).max() < 2e-3:
                break
    m, r, J = _residuals(x, src, dt, tan, has_t, sub, max_dists[-1], tan_max)
    if m.sum() >= 3:
        ar = np.abs(r)
        w = np.where(ar <= huber, 1.0, huber / np.maximum(ar, 1e-12)) / sigma2
        H, g = _clip_info(J.T @ (J * w[:, None]), J.T @ (w * r), h_min, SCALE6)
    x[2] = wrap(x[2])
    return x, H, g, m


def world_at_times(x6, body, dt):
    """Koerperpunkte zur Messzeit -> Welt mit konstanter Geschwindigkeit (wie icp6)."""
    x, y, th, vx, vy, w = x6
    thi = th + w * dt
    c, s = np.cos(thi), np.sin(thi)
    return np.c_[c * body[:, 0] - s * body[:, 1] + x + vx * dt, s * body[:, 0] + c * body[:, 1] + y + vy * dt, body[:, 2]]


class _Track:
    def __init__(self):
        self.x = None               # Zustand (px, py, theta, vx, vy, omega), Geschwindigkeit im Weltrahmen
        self.P = None
        self.t = None
        self.state = "WARTET"
        self.good_streak = 0
        self.last_good_t = None
        self.sub = None
        self.sub_t = -1e9
        self.n = 0
        self.integrated = 0
        self.wait_since = None
        self.last_hint = None
        self.relock = None
        self.moving_until = -1e9
        self.info = {}

    @property
    def pose(self):
        return None if self.x is None else (float(self.x[0]), float(self.x[1]), float(self.x[2]))

    def sigma_pos(self):
        return float(math.sqrt(max(np.linalg.eigvalsh(self.P[:2, :2])[-1], 0.0)))


class ICP3D:
    """3D-Scan-zu-Karte-Abgleich mit Filter (siehe Modulkopf). Eine gemeinsame Karte fuer alle Kraefte.

    Filter: Zustand (x, y, theta, vx, vy, omega), konstante Geschwindigkeit, Prozessrauschen fuer Gehen.
    Messung: icp6 (Pose + Geschwindigkeit, entzerrt die Umdrehung) mit seiner Informationsmatrix. In
    Richtungen, die eine Umdrehung nicht festlegt (z.B. Messebene quer zur Gehrichtung bei roll180 um
    90 Grad), traegt die Vorhersage - ihre Unsicherheit waechst, bis eine passende Umdrehung sie wieder
    einfaengt (Fangbereich waechst mit der Unsicherheit).
    Zustand nach aussen: VERFOLGT nur bei sigma_pos <= track_sigma und frischem gutem Abgleich, sonst
    UNSICHER bzw. VERLOREN - eine unsichere Pose wird nicht als sicher gemeldet.
    """
    name = "icp3d"

    def __init__(self, voxel=0.1, radius=10.0, rebuild_s=0.5, rebuild_move=0.5, min_map=150,
                 sigma_r=0.02, kappa=8.0, sigma_acc=1.0, sigma_alpha=2.0, sigma_jit=0.02, sigma_jit_th_deg=1.0,
                 gate_frac=0.5, gate_matched=20, gate_rms=0.04, gate_maha=20.0, min_z=0.15, max_src=300,
                 use_hint="init", hint_wait=2.0, integrate_sigma=0.3, track_sigma=0.15, lost_sigma=0.6,
                 good_timeout=1.5, init_sigma=0.02, init_vel_sigma=0.3, hint_sigma=0.05, h_min_sigma=0.015,
                 r_floor=(0.02, 0.5), recapture=0.25, imu_acc_sigma=0.3, imu_gyro_sigma=0.02, unique_sigma=0.15,
                 unique_min=20, relock_sigma=0.4, relock_tol=0.15, d0_k=2.0, d0_max=0.35,
                 free_check=True, gate_contra=0.15, gate_dv=0.5, vel_tau=1.5, vel_tau_lost=0.4, vel_tau_imu=1e9,
                 still_speed=0.15, still_hold=3.0):
        self.map = LocMap3D(voxel)
        self.radius, self.rebuild_s, self.rebuild_move = radius, rebuild_s, rebuild_move
        self.min_map = min_map
        self.sigma2 = sigma_r ** 2 * kappa          # kappa: Punkte einer Umdrehung sind nicht unabhaengig
        self.h_min = 1.0 / h_min_sigma ** 2         # Richtung gilt als festgelegt, wenn sigma dort <= h_min_sigma
        self.r_floor = np.diag([r_floor[0] ** 2, r_floor[0] ** 2, math.radians(r_floor[1]) ** 2]) if r_floor else None
        self.recapture = recapture
        self.imu_acc_sigma, self.imu_gyro_sigma, self.unique_sigma = imu_acc_sigma, imu_gyro_sigma, unique_sigma
        self.unique_min, self.relock_sigma, self.relock_tol = unique_min, relock_sigma, relock_tol
        self.d0_k, self.d0_max = d0_k, d0_max
        # Freiraum-Pruefung wie fleetmap.explained: Punkte in als frei beobachtetem Raum widersprechen der Pose
        self.free_check, self.gate_contra, self.gate_dv = free_check, gate_contra, gate_dv
        self.vel_tau, self.vel_tau_lost, self.vel_tau_imu = vel_tau, vel_tau_lost, vel_tau_imu
        self.still_speed, self.still_hold = still_speed, still_hold
        if free_check:
            from fleet.recon3d.voxels import OccVoxels
            self.occ = OccVoxels(voxel)
        self.sigma_acc, self.sigma_alpha = sigma_acc, sigma_alpha
        self.sigma_jit, self.sigma_jit_th = sigma_jit, math.radians(sigma_jit_th_deg)
        self.gate_frac, self.gate_matched, self.gate_rms, self.gate_maha = gate_frac, gate_matched, gate_rms, gate_maha
        self.min_z, self.max_src = min_z, max_src
        self.use_hint = use_hint            # "init" (nur Start), "fuse" (frische 2D-Posen als Messung), None
        self.hint_wait, self.hint_sigma = hint_wait, hint_sigma
        self.integrate_sigma, self.track_sigma, self.lost_sigma = integrate_sigma, track_sigma, lost_sigma
        self.good_timeout = good_timeout
        self.init_sigma, self.init_vel_sigma = init_sigma, init_vel_sigma
        self.tracks = {}
        self.rng = np.random.default_rng(0)

    def reset_agent(self, name):
        self.tracks.pop(name, None)

    def _submap(self, tr, center, t):
        s = tr.sub
        moved = s is None or math.hypot(center[0] - s.center[0], center[1] - s.center[1]) > self.rebuild_move
        if moved or (t - tr.sub_t >= self.rebuild_s and s.version != self.map.version):
            tr.sub = self.map.submap(center, self.radius)
            tr.sub_t = t
        return tr.sub

    def _Q(self, dt, imu=False):
        q = np.zeros((6, 6))
        a2, al2 = self.sigma_acc ** 2, self.sigma_alpha ** 2
        if imu:
            a2, al2 = self.imu_acc_sigma ** 2, 0.0
        for i, s2 in ((0, a2), (1, a2), (2, al2)):
            q[i, i] = s2 * dt ** 3 / 3
            q[i, i + 3] = q[i + 3, i] = s2 * dt ** 2 / 2
            q[i + 3, i + 3] = s2 * dt
        q[0, 0] += self.sigma_jit ** 2 * dt
        q[1, 1] += self.sigma_jit ** 2 * dt
        q[2, 2] += self.sigma_jit_th ** 2 * dt
        return q

    def _start(self, tr, pose, t):
        tr.x = np.array([pose[0], pose[1], pose[2], 0.0, 0.0, 0.0])
        s0, sv = self.init_sigma, self.init_vel_sigma
        tr.P = np.diag([s0 ** 2, s0 ** 2, math.radians(1.0) ** 2, sv ** 2, sv ** 2, math.radians(20) ** 2])
        tr.t, tr.state, tr.last_good_t, tr.good_streak = t, "VERFOLGT", t, 0

    def process(self, scan, body_pack=None, imu=None):
        """imu (optional): {"gyro": Drehrate rad/s, "acc": (ax, ay) m/s^2 im Koerperrahmen}, Mittel seit der
        letzten Umdrehung (heute nicht im Protokoll - Experiment, ob sich eine IMU lohnt)."""
        name = scan.agent
        tr = self.tracks.get(name)
        if tr is None:
            tr = self.tracks[name] = _Track()
        t = scan.t_end
        body, dt_pts, _ = body_pack if body_pack is not None else scan_body(scan)
        hint = tuple(float(v) for v in scan.pose_hint[:3]) if scan.pose_hint is not None else None
        hint_fresh = hint is not None and hint != tr.last_hint
        tr.last_hint = hint
        # --- Start ---
        if tr.x is None:
            if tr.wait_since is None:
                tr.wait_since = t
            if hint is not None and self.use_hint:
                self._start(tr, hint, t)
            elif not self.use_hint or (t - tr.wait_since >= self.hint_wait and self.map.n == 0):
                self._start(tr, (0.0, 0.0, 0.0), t)
            else:
                return Estimate(None, False, "WARTET")
        # --- Vorhersage (mit IMU: Drehrate und Beschleunigung als Steuergroessen) ---
        dtt = max(t - tr.t, 0.0)
        F = np.eye(6)
        F[0, 3] = F[1, 4] = F[2, 5] = dtt
        x0, P0 = tr.x.copy(), tr.P.copy()
        if imu is not None:
            x0[5] = imu["gyro"]
            P0[5, :] = 0.0
            P0[:, 5] = 0.0
            P0[5, 5] = self.imu_gyro_sigma ** 2
        if dtt > 0:
            # Geschwindigkeit klingt ab (Personen bleiben stehen; ohne Abgleich keine Dauerfahrt ins Leere;
            # mit IMU langsamer - sonst fuehrt der Beschleunigungs-Bias weg)
            lost = tr.sigma_pos() > self.lost_sigma
            tau = self.vel_tau_imu if imu is not None else (self.vel_tau_lost if lost else self.vel_tau)
            f = math.exp(-dtt / tau)
            x0[3:] *= f
            P0[3:, :] *= f
            P0[:, 3:] *= f
        xp = F @ x0
        if imu is not None:
            c, s_ = math.cos(x0[2]), math.sin(x0[2])
            ax, ay = imu["acc"]
            a = np.array([c * ax - s_ * ay, s_ * ax + c * ay])
            xp[:2] += 0.5 * a * dtt ** 2
            xp[3:5] += a * dtt
        xp[2] = wrap(xp[2])
        Pp = F @ P0 @ F.T + self._Q(dtt, imu is not None)
        pred = (float(xp[0]), float(xp[1]), float(xp[2]))
        tr.x, tr.P, tr.t = xp, Pp, t
        tan = scan_tangents(body)
        keep = body[:, 2] >= self.min_z
        src, dts, tan = body[keep], dt_pts[keep], tan[keep]
        sub = self._submap(tr, pred, t)
        ready = sub is not None and len(sub.points) >= self.min_map
        lost_far = not ready and self.map.n >= 20 * self.min_map and tr.integrated >= 10
        if lost_far:                   # grosse Karte, aber hier nichts: verirrt, nicht neu anfangen
            ready = True
        good, info = False, {}
        if ready and len(src) >= 20 and sub is not None:
            if sub.htree is not None:          # Punkte auf waagrechten Flaechen (Boden/Decke/Tisch) weglassen
                dh, _ = sub.htree.query(world_at_times(xp, src, dts), distance_upper_bound=0.08)
                hz = np.isfinite(dh)
                src, dts, tan = src[~hz], dts[~hz], tan[~hz]
            if len(src) > self.max_src:
                sel = np.sort(self.rng.choice(len(src), self.max_src, replace=False))
                src, dts, tan = src[sel], dts[sel], tan[sel]
        if ready and len(src) >= 20 and sub is not None and len(sub.points) >= self.min_map:
            sig = math.sqrt(max(np.linalg.eigvalsh(Pp[:2, :2])[-1], 0.0))
            d0 = float(np.clip(self.d0_k * sig, 0.25, self.d0_max))
            stages = tuple(sorted({round(v, 3) for v in (d0, d0 / 2, 0.2, 0.1) if v <= d0 + 1e-9}, reverse=True))
            its = tuple([6] * (len(stages) - 1) + [5])
            est, H, g, m = icp6(src, dts, tan, sub, xp, Pp, max_dists=stages, iters=its, sigma2=self.sigma2,
                                h_min=self.h_min)
            if self.recapture and sig > self.recapture:
                est, H, g = self._recapture(src, dts, tan, sub, xp, Pp, est, H, g, sig)
            ambiguous = False
            if self.unique_sigma and sig > self.unique_sigma:
                H, g, ambiguous = self._uniqueness(src, dts, sub, Pp, est, H, g, sig)
            # Torwaechter: erklaerte Punkte (<= 10 cm) gegen Punkte mit Karte in der Naehe (<= 40 cm)
            pw = world_at_times(est, src, dts)
            d, j = sub.tree.query(pw, distance_upper_bound=0.4)
            near = np.isfinite(d)
            jj = j[near]
            rr = np.abs(((pw[near] - sub.points[jj])[:, :2] * sub.normals[jj, :2]).sum(1))
            matched = rr <= 0.1
            n_m = int(matched.sum())
            frac = n_m / max(int(near.sum()), 1)
            rms_m = float(np.sqrt(np.mean(rr[matched] ** 2))) if n_m else np.inf
            dp = est - xp
            dp[2] = wrap(dp[2])
            try:
                maha = float(dp[:3] @ np.linalg.solve(Pp[:3, :3], dp[:3]))
            except np.linalg.LinAlgError:
                maha = np.inf
            gate_maha = self.gate_maha if sig <= 0.2 else min(self.gate_maha, 9.0)
            contra = 0.0
            if self.free_check:
                v = self.occ.value(world_at_times(est, body, dt_pts))
                known = np.abs(v) >= 5
                if known.sum() >= 30:
                    contra = float((v[known] <= -5).mean())
            dv = float(np.hypot(est[3] - xp[3], est[4] - xp[4]))
            good = (n_m >= self.gate_matched and frac >= self.gate_frac and rms_m <= self.gate_rms
                    and maha <= gate_maha and contra <= self.gate_contra and dv <= self.gate_dv)
            info = {"matched": n_m, "frac": round(frac, 3), "rms": rms_m, "maha": maha, "ambiguous": ambiguous,
                    "contra": round(contra, 3),
                    "jump": float(math.hypot(dp[0], dp[1])), "d0": d0}
            if good and sig > self.relock_sigma and not ambiguous:
                # Wiederfinden nach grosser Unsicherheit: erst uebernehmen, wenn zwei Umdrehungen
                # hintereinander dieselbe Lage bestaetigen (gegen Einrasten auf einer falschen Tuer/Nische)
                prev = tr.relock
                tr.relock = (t, est.copy())
                if prev is None or t - prev[0] > 0.5:
                    good = False
                else:
                    pr = prev[1].copy()
                    pr[:2] += pr[3:5] * (t - prev[0])
                    if math.hypot(pr[0] - est[0], pr[1] - est[1]) > self.relock_tol:
                        good = False
                info["relock"] = good
            elif sig <= self.relock_sigma:
                tr.relock = None
            if good:
                self._update(tr, xp, Pp, est, H, g)
        if hint_fresh and self.use_hint == "fuse":
            self._fuse_hint(tr, hint)
        sigma = tr.sigma_pos()
        if imu is None and math.hypot(tr.x[3], tr.x[4]) > self.still_speed:
            # ohne IMU ist die Pose beim Gehen nicht verlaesslich (Messung: keine Bewegungsart unter 30 cm):
            # nach Bewegung erst wieder VERFOLGT, wenn die Kraft hold_s lang stillsteht
            tr.moving_until = t + self.still_hold
        if good:
            tr.good_streak += 1
            tr.last_good_t = t
        elif ready:
            tr.good_streak = 0
        if not ready:
            # Kartenaufbau (Anfang, Stehen): Pose festhalten, Unsicherheit klein
            sv = self.init_vel_sigma
            tr.x[3:] = 0.0
            tr.P = np.diag([self.init_sigma ** 2] * 2 + [math.radians(1) ** 2] + [sv ** 2] * 2 + [math.radians(20) ** 2])
            tr.state = "VERFOLGT"
        elif (sigma <= self.track_sigma and t - tr.last_good_t <= self.good_timeout
              and (imu is not None or tr.moving_until < t)):
            tr.state = "VERFOLGT"
        elif sigma <= self.lost_sigma:
            tr.state = "UNSICHER"
        else:
            tr.state = "VERLOREN"
        integrate = (good and tr.sigma_pos() <= self.integrate_sigma) or not ready
        tr.world_pts = world_at_times(tr.x, body, dt_pts) if len(body) else np.zeros((0, 3))
        if integrate and len(body):
            self.map.add(tr.world_pts)
            if self.free_check:
                from fleet.recon3d.voxels import free_samples
                h = scan.mount["height"]
                self.occ.update(tr.world_pts, free_samples((tr.x[0], tr.x[1], h), tr.world_pts, self.occ.voxel))
            tr.integrated += 1
        tr.n += 1
        info["sigma"] = sigma
        info["integrated"] = bool(integrate)
        tr.info = info
        return Estimate(tr.pose, good or not ready, tr.state, info)

    def _score(self, src, dts, sub, x6, u=None):
        """Anzahl erklaerter Punkte (<= 8 cm); mit Richtung u nur Punkte, deren Flaeche u festlegt (|n.u| > 0.5)."""
        pw = world_at_times(x6, src, dts)
        d, j = sub.tree.query(pw, distance_upper_bound=0.4)
        near = np.isfinite(d)
        nrm = sub.normals[j[near], :2]
        rr = np.abs(((pw[near] - sub.points[j[near]])[:, :2] * nrm).sum(1))
        ok = rr <= 0.08
        if u is not None:
            ok &= np.abs(nrm @ u) > 0.5
        return int(ok.sum())

    def _recapture(self, src, dts, tan, sub, xp, Pp, est, H, g, sig):
        """Grosse Unsicherheit (nach entarteten Umdrehungen): zusaetzliche Startwerte entlang der
        unsichersten Richtung (bis 2,5 sigma); nur wenn die Umdrehung diese Richtung festlegt, und das
        Ergebnis mit deutlich mehr erklaerten Punkten gewinnt."""
        ev, V = np.linalg.eigh(Pp[:2, :2])
        u = V[:, -1]
        best = (self._score(src, dts, sub, est), est, H, g)
        span = min(2.5 * sig, 2.5)
        for o in np.arange(-span, span + 1e-9, max(0.3, span / 4)):
            if abs(o) < 0.15:
                continue
            x0 = xp.copy()
            x0[:2] += o * u
            P0 = Pp.copy()
            P0[:2, :] = 0.0
            P0[:, :2] = 0.0
            P0[:2, :2] = np.diag([0.15 ** 2, 0.15 ** 2])
            e2, H2, g2, _ = icp6(src, dts, tan, sub, x0, P0, max_dists=(0.4, 0.2, 0.1), iters=(5, 4, 4),
                                 sigma2=self.sigma2, h_min=self.h_min)
            if u @ H2[:2, :2] @ u < 4 * self.h_min:     # Umdrehung legt die Suchrichtung nicht fest
                continue
            sc = self._score(src, dts, sub, e2)
            if sc > best[0] * 1.15 + 5:
                best = (sc, e2, H2, g2)
        return best[1], best[2], best[3]

    def _uniqueness(self, src, dts, sub, Pp, est, H, g, sig):
        """Eindeutigkeit entlang der unsichersten Richtung u: erklaerte Punkte fuer Verschiebungen bis 3 sigma.
        Gibt es ein zweites, fast gleich gutes Maximum (>= 90 %, > 0,3 m entfernt), traegt die Umdrehung in
        Richtung u nichts bei (Information dort entfernt) - gegen falsches Einrasten in Fluren."""
        ev, V = np.linalg.eigh(Pp[:2, :2])
        u = V[:, -1]
        span = min(3.0 * sig, 2.0)
        offs = np.arange(-span, span + 1e-9, 0.1)
        sc = np.empty(len(offs))
        for i, o in enumerate(offs):
            x6 = est.copy()
            x6[:2] += o * u
            sc[i] = self._score(src, dts, sub, x6, u)
        ib = int(np.argmax(sc))
        far = np.abs(offs - offs[ib]) > 0.3
        if sc[ib] >= self.unique_min and not (far.any() and sc[far].max() >= 0.8 * sc[ib]):
            return H, g, False
        Pr = np.eye(len(g))
        Pr[:2, :2] -= np.outer(u, u)
        if len(g) == 6:
            Pr[3:5, 3:5] -= np.outer(u, u)
        return Pr @ H @ Pr, Pr @ g, True

    def _update(self, tr, xp, Pp, est, H, g):
        """Filter-Update mit dem ICP-Ergebnis (Informationsform). H, g: Scan-Information/-Gradient bei est
        (6x6 oder 3x3 nur Pose). Mindest-Messunsicherheit r_floor auf dem Posenteil."""
        n = len(g)
        E = np.zeros((n, 6))
        E[np.arange(n), np.arange(n)] = 1.0
        try:
            Pinv = np.linalg.inv(Pp)
        except np.linalg.LinAlgError:
            return
        dlin = (np.asarray(est, float) - xp)[:n]
        dlin[2] = wrap(dlin[2])
        if self.r_floor is not None and np.any(H):
            # Messung im festgelegten Raum: z = dlin - H^+ g, Kovarianz H^+ + R (R auf dem Posenteil)
            ev, V = np.linalg.eigh(H)
            k = ev > 1e-9 * max(ev.max(), 1.0)
            Vk = V[:, k]
            R = np.zeros((n, n))
            R[:3, :3] = self.r_floor
            Rk = Vk.T @ R @ Vk
            try:
                Hn = np.linalg.inv(np.diag(1.0 / ev[k]) + Rk)
                zk = Vk.T @ dlin - (Vk.T @ g) / ev[k]
                H = Vk @ Hn @ Vk.T
                g = Vk @ (Hn @ (Vk.T @ dlin - zk))
            except np.linalg.LinAlgError:
                pass
        Lam = Pinv + E.T @ H @ E
        rhs = E.T @ (H @ dlin - g)
        try:
            dx = np.linalg.solve(Lam, rhs)
            P = np.linalg.inv(Lam)
        except np.linalg.LinAlgError:
            return
        x = xp + dx
        x[2] = wrap(x[2])
        tr.x, tr.P = x, 0.5 * (P + P.T)

    def _fuse_hint(self, tr, hint):
        """Frische Pose der 2D-Engine (waagrechte Umdrehung) als Messung, mit Plausibilitaetspruefung."""
        Hh = np.diag([1 / self.hint_sigma ** 2] * 2 + [1 / math.radians(1.5) ** 2])
        dh = np.array([hint[0] - tr.x[0], hint[1] - tr.x[1], wrap(hint[2] - tr.x[2])])
        maha_h = float(dh @ np.linalg.solve(tr.P[:3, :3] + np.linalg.inv(Hh), dh))
        if maha_h < 25.0:
            est = tr.x.copy()
            est[:3] += dh
            self._update(tr, tr.x.copy(), tr.P.copy(), est, Hh, np.zeros(3))

    def agent_pose(self, name):
        tr = self.tracks.get(name)
        return None if tr is None else tr.pose


LOCALIZERS = {"baseline2d": Baseline2D, "virtual2d": Virtual2D, "icp3d": ICP3D}
