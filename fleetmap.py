#!/usr/bin/env python3
"""Gemeinsame 2D-Karte fuer mehrere Einsatzkraefte mit je einem Lidar.

Bausteine
---------
LocalOdometry  je Einsatzkraft: eigene Bewegung relativ zum eigenen Start (Scan-zu-Teilkarte-ICP).
               Kurzfristig genau, driftet langfristig.
OccGrid        gemeinsame Belegungskarte mit Log-Odds: eine Wand braucht mehrere Treffer, ein
               Loeschen braucht mehrere Durchsichten -> einzelne schlechte Scans richten nichts an.
FleetMap       verwaltet alle Einsatzkraefte:
                 - Einordnung neuer Kraefte: Grob-zu-fein-Suche (Wahrscheinlichkeitsfeld) der
                   lokalen Teilkarte in der gemeinsamen Karte, ICP-Verfeinerung, nur eindeutige
                   Treffer werden akzeptiert
                 - laufend: jeder Scan wird gegen die gemeinsame Karte ausgerichtet und korrigiert
                   die Drift der Odometrie (T_global_lokal)
                 - Torwaechter: nur gute, plausible Scans duerfen in die Karte
                   (Hinknien, Kippen, Verdecken -> Scan wird verworfen, Pose aus Vorhersage)
                 - andere Einsatzkraefte werden aus den Scans ausmaskiert

Koordinaten: Sensor x rechts, y vorne; Pose (x, y, theta) mit theta mathematisch positiv;
Welt = R(theta) * p + (x, y). Die erste eingeordnete Einsatzkraft legt das Weltsystem fest.
"""
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from rplidar_odometry import LocalMap, estimate_normals, icp, rot, voxel_down

# --- Parameter -----------------------------------------------------------------
RES = 0.05            # m, Zellgroesse der gemeinsamen Karte
L_HIT, L_MISS = 0.9, -0.4
L_MIN, L_MAX = -2.0, 3.5
L_OCC = 1.2           # ab hier "Wand" -> mind. 2 Treffer; Loeschen einer bestaetigten Wand ~6 Durchsichten
L_FREE = -0.5         # ab hier "abgesucht / frei"

GATE_INLIER = 0.5     # globaler Abgleich: Mindestanteil zugeordneter Punkte
GATE_RMS = 0.05       # m, maximaler Restfehler
GATE_JUMP = (0.4, np.radians(15))   # max. Korrektur gegenueber der Vorhersage
GOOD_STREAK = 3       # so viele gute Scans in Folge, bevor wieder in die Karte geschrieben wird
LOST_AFTER = 3.0      # s ohne guten Abgleich -> neu einordnen
OTHER_AGENT_MASK = 0.7  # m Radius um andere Einsatzkraefte, der aus Scans entfernt wird
REG_MIN_KEYFRAMES = 3   # Teilkarte braucht so viele Schluessel-Scans vor dem Einordnungsversuch
REG_RETRY = 1.0         # s zwischen Einordnungsversuchen
RECOVER_AFTER = 0.5     # s ohne guten Abgleich -> im Umkreis der letzten sicheren Position suchen
MAX_SPEED = 2.0         # m/s, bestimmt wie schnell der Suchradius waechst


# --- Posen-Helfer ---------------------------------------------------------------
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), wrap(-a[2]))


def transform(pose, pts):
    return pts @ rot(pose[2]).T + np.array(pose[:2])


# --- Lokale Odometrie (inkrementell) -----------------------------------------------
class LocalOdometry:
    def __init__(self, voxel=0.05, kf_dist=0.25, kf_rot=10.0, max_keyframes=30):
        self.voxel, self.kf_dist, self.kf_rot = voxel, kf_dist, np.radians(kf_rot)
        self.map = LocalMap(voxel, max_keyframes)
        self.pose = None
        self.vel = np.zeros(3)  # vx, vy im Sensorrahmen, omega
        self.t = None
        self.kf_pose = None
        self.n_keyframes = 0

    def step(self, t_pts, pts):
        """pts: Sensorpunkte (bereits nach Entfernung gefiltert), t_pts ihre Zeitstempel.
        Gibt (pose, ok, src) zurueck; src = bewegungskorrigierte, ausgeduennte Punkte."""
        t_end = float(t_pts[-1]) if len(t_pts) else (self.t or 0.0)
        if self.t is not None and len(pts):  # Deskew mit der letzten Geschwindigkeit
            dt_i = t_pts - t_end
            a = self.vel[2] * dt_i
            c, s = np.cos(a), np.sin(a)
            pts = np.c_[c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]] + np.outer(dt_i, self.vel[:2])
        src = voxel_down(pts, self.voxel)

        if self.pose is None:
            self.pose, self.t, self.kf_pose = (0.0, 0.0, 0.0), t_end, (0.0, 0.0, 0.0)
            if len(src) >= 30:
                self.map.add(src)
                self.n_keyframes = 1
            return self.pose, len(src) >= 30, src

        dt = max(t_end - self.t, 1e-3)
        x, y, th = self.pose
        dp = rot(th) @ (self.vel[:2] * dt)
        guess = (x + dp[0], y + dp[1], th + self.vel[2] * dt)
        ok = False
        if len(src) >= 30 and self.n_keyframes:
            pose, inl, rms = icp(src, self.map, guess)
            jump = np.hypot(pose[0] - guess[0], pose[1] - guess[1])
            ok = inl > 0.5 and rms < 0.08 and jump < 0.5 and abs(wrap(pose[2] - guess[2])) < np.radians(20)
        if ok:
            step = rot(th).T @ (np.array(pose[:2]) - np.array([x, y]))
            self.vel = 0.5 * self.vel + 0.5 * np.r_[step / dt, wrap(pose[2] - th) / dt]
            moved = np.hypot(pose[0] - self.kf_pose[0], pose[1] - self.kf_pose[1])
            if moved > self.kf_dist or abs(wrap(pose[2] - self.kf_pose[2])) > self.kf_rot:
                self.map.add(transform(pose, src))
                self.kf_pose = pose
                self.n_keyframes += 1
        else:
            pose = guess
            self.vel *= 0.5  # unsicher -> eher stehen bleiben (z.B. beim Hinknien)
        self.pose, self.t = pose, t_end
        return pose, ok, src


# --- Gemeinsame Belegungskarte ------------------------------------------------------
class OccGrid:
    def __init__(self, res=RES, size_m=100.0):
        self.res = res
        self.n = int(size_m / res)
        self.off = self.n // 2
        self.L = np.zeros((self.n, self.n), np.float32)
        self.version = 0

    def _lin(self, xy):
        ij = np.floor(xy / self.res).astype(np.int64) + self.off
        ok = (ij >= 0).all(1) & (ij < self.n).all(1)
        return ij[ok, 0] * self.n + ij[ok, 1]

    def integrate(self, sensor_xy, world_pts):
        if len(world_pts) == 0:
            return
        flat = self.L.ravel()
        hits = np.unique(self._lin(world_pts))
        # Freiraum entlang jedes Strahls bis kurz vor den Treffer
        vec = world_pts - sensor_xy
        d = np.hypot(vec[:, 0], vec[:, 1])
        u = vec / np.maximum(d, 1e-9)[:, None]
        step = self.res * 0.7
        s = np.arange(0.0, d.max(), step)
        mask = s[None, :] < (d[:, None] - 2 * self.res)
        samples = sensor_xy + u[:, None, :] * s[None, :, None]
        miss = np.setdiff1d(np.unique(self._lin(samples[mask])), hits, assume_unique=True)
        flat[miss] += L_MISS
        flat[hits] += L_HIT
        np.clip(self.L, L_MIN, L_MAX, out=self.L)
        self.version += 1

    def cells_xy(self, mask):
        i, j = np.nonzero(mask)
        return np.c_[(i - self.off + 0.5) * self.res, (j - self.off + 0.5) * self.res]

    def occupied_points(self):
        return self.cells_xy(self.L > L_OCC)


class MapView:
    """Punkte + KD-Baum + Normalen der belegten Zellen, fuer ICP."""

    def __init__(self, grid):
        self.points = grid.occupied_points()
        self.version = grid.version
        if len(self.points) >= 10:
            self.tree = cKDTree(self.points)
            self.normals, self.flat = estimate_normals(self.points, self.tree)


# --- Einsatzkraft ---------------------------------------------------------------
class Agent:
    def __init__(self, name):
        self.name = name
        self.odo = LocalOdometry()
        self.state = "WARTET"      # WARTET -> VERFOLGT <-> UNSICHER -> (neu) WARTET
        self.T_gl = None           # lokales -> globales System
        self.pose = None           # aktuelle globale Pose
        self.last_good_t = None
        self.good_streak = 0
        self.last_reg_try = -1e9
        self.registered_at = None
        self.started = None         # Beginn der aktuellen Teilkarte
        self.last_good_pose = None
        self.log = []              # (t, state, x, y, theta, inl, rms, integrated)


class FleetMap:
    def __init__(self, robust=True):
        self.robust = robust
        self.grid = OccGrid()
        self.view = None
        self.agents = {}
        self.events = []  # (t, text)

    # -- Karte fuer ICP aktuell halten (nicht bei jedem Scan neu bauen) --
    def _view(self):
        if self.view is None or self.grid.version - self.view.version >= 5:
            self.view = MapView(self.grid)
        return self.view

    def _map_ready(self):
        v = self._view()
        return len(v.points) >= 200

    # -- Einordnung: wo liegt die lokale Teilkarte in der gemeinsamen Karte? --
    def register(self, sub_pts, hint=None, radius=None):
        """Sucht die Pose, die sub_pts (lokales System bzw. Sensorrahmen) in die Karte legt.
        Mit hint/radius nur im Umkreis um die Position hint (Ursprung von sub_pts).
        Gibt (pose, inl, rms, eindeutig) oder None zurueck."""
        view = self._view()
        occ = view.points
        if len(occ) < 200 or len(sub_pts) < 50:
            return None
        # Grob: Wahrscheinlichkeitsfeld auf 10-cm-Raster, Suche ueber Richtung x Verschiebung
        cres, sigma = 0.10, 0.25
        lo = occ.min(0) - 3.0
        hi = occ.max(0) + 3.0
        shape = np.ceil((hi - lo) / cres).astype(int) + 1
        mask = np.zeros(shape, bool)
        ij = np.floor((occ - lo) / cres).astype(int)
        mask[ij[:, 0], ij[:, 1]] = True
        dist = ndimage.distance_transform_edt(~mask) * cres
        field = np.exp(-0.5 * (dist / sigma) ** 2).astype(np.float32)

        rng = np.random.default_rng(0)
        sp = voxel_down(sub_pts, 0.2)
        if len(sp) > 250:
            sp = sp[rng.choice(len(sp), 250, replace=False)]
        center = sp.mean(0)
        sp = sp - center  # Suche um den Schwerpunkt -> Verschiebung = Lage des Schwerpunkts
        if hint is None:  # ganze Karte
            tx = np.arange(occ[:, 0].min() - 1.0, occ[:, 0].max() + 1.0, 0.4)
            ty = np.arange(occ[:, 1].min() - 1.0, occ[:, 1].max() + 1.0, 0.4)
            T_all = np.stack(np.meshgrid(tx, ty, indexing="ij"), -1).reshape(-1, 2)
        else:             # Umkreis um hint (Lage des Ursprungs), feiner
            o = np.arange(-radius, radius + 1e-9, 0.2)
            off = np.stack(np.meshgrid(o, o, indexing="ij"), -1).reshape(-1, 2)
            off = off[np.hypot(off[:, 0], off[:, 1]) <= radius]
        cands = []
        for th in np.radians(np.arange(0, 360, 5)):
            rp = sp @ rot(th).T
            T = T_all if hint is None else np.asarray(hint) + rot(th) @ center + off
            idx = np.floor((rp[None, :, :] + T[:, None, :] - lo) / cres).astype(np.int32)
            ok = (idx[..., 0] >= 0) & (idx[..., 0] < shape[0]) & (idx[..., 1] >= 0) & (idx[..., 1] < shape[1])
            vals = np.where(ok, field[np.clip(idx[..., 0], 0, shape[0] - 1), np.clip(idx[..., 1], 0, shape[1] - 1)], 0)
            score = vals.mean(1)
            for k in np.argsort(score)[-4:]:
                cands.append((score[k], T[k, 0], T[k, 1], th))
        cands.sort(key=lambda c: -c[0])

        # Fein: die besten Kandidaten mit ICP verfeinern
        results = []
        for score, x, y, th in cands[:25]:
            t_ = np.array([x, y]) - rot(th) @ center  # Schwerpunkt-Verschiebung -> Posen-Verschiebung
            pose, inl, rms = icp(sub_pts, view, (t_[0], t_[1], th))
            if np.isfinite(rms):
                results.append((inl - 2 * rms, pose, inl, rms))
        if not results:
            return None
        results.sort(key=lambda r: -r[0])
        best = results[0]
        # Eindeutigkeit: beste deutlich andere Loesung muss klar schlechter sein
        second = next((r for r in results[1:]
                       if np.hypot(r[1][0] - best[1][0], r[1][1] - best[1][1]) > 1.0
                       or abs(wrap(r[1][2] - best[1][2])) > np.radians(20)), None)
        unique = second is None or second[2] < best[2] - 0.1
        return best[1], best[2], best[3], unique

    # -- ein Scan einer Einsatzkraft --
    def process(self, name, t_pts, pts):
        a = self.agents.setdefault(name, Agent(name))
        t = float(t_pts[-1]) if len(t_pts) else 0.0
        if a.started is None:
            a.started = t

        # andere Einsatzkraefte ausmaskieren (Vorhersage der eigenen Pose reicht dafuer)
        others = [b.pose[:2] for b in self.agents.values() if b is not a and b.pose is not None]
        lpose, lok, src = a.odo.step(t_pts, pts)
        if others and a.T_gl is not None and len(src):
            w = transform(compose(a.T_gl, lpose), src)
            near = np.zeros(len(src), bool)
            for o in others:
                near |= np.hypot(*(w - np.array(o)).T) < OTHER_AGENT_MASK
            src = src[~near]

        # 1) noch nicht eingeordnet
        if a.T_gl is None:
            registered = [b for b in self.agents.values() if b.T_gl is not None]
            if not registered:  # erste Kraft legt das Weltsystem fest
                a.T_gl = (0.0, 0.0, 0.0)
                a.state, a.registered_at, a.last_good_t = "VERFOLGT", t, t
                self.events.append((t, f"{name}: legt die Karte an"))
            elif ((a.odo.n_keyframes >= REG_MIN_KEYFRAMES or (a.odo.n_keyframes >= 1 and t - a.started >= 2.0))
                  and t - a.last_reg_try >= REG_RETRY and self._map_ready()):
                a.last_reg_try = t
                r = self.register(a.odo.map.points)
                if r is not None:
                    pose, inl, rms, unique = r
                    if inl >= 0.5 and rms <= 0.06 and unique:
                        a.T_gl, a.state, a.registered_at, a.last_good_t = pose, "VERFOLGT", t, t
                        a.good_streak = 0
                        self.events.append((t, f"{name}: eingeordnet ({inl * 100:.0f} % Uebereinstimmung)"))
                    else:
                        self.events.append((t, f"{name}: Einordnung unsicher ({inl * 100:.0f} %, "
                                               f"{'eindeutig' if unique else 'mehrdeutig'}) - warte"))
            if a.T_gl is None:
                a.log.append((t, "WARTET", np.nan, np.nan, np.nan, np.nan, np.nan, False))
                return

        # 2) Vorhersage aus Odometrie, Korrektur gegen die gemeinsame Karte
        gpred = compose(a.T_gl, lpose)
        gpose, inl, rms, good = gpred, np.nan, np.nan, False
        bootstrapping = not self._map_ready()
        if bootstrapping:
            good = lok
        elif len(src) >= 30:
            gpose, inl, rms = icp(src, self._view(), gpred)
            jump = np.hypot(gpose[0] - gpred[0], gpose[1] - gpred[1])
            good = (inl >= GATE_INLIER and rms <= GATE_RMS and jump <= GATE_JUMP[0]
                    and abs(wrap(gpose[2] - gpred[2])) <= GATE_JUMP[1])
            if not self.robust:
                good = np.isfinite(rms)
        if good:
            a.T_gl = compose(gpose, inverse(lpose))  # Drift der Odometrie korrigieren
            a.good_streak += 1
            a.last_good_t = t
            a.last_good_pose = gpose
            if a.state != "VERFOLGT":
                self.events.append((t, f"{name}: wieder sicher verfolgt"))
            a.state = "VERFOLGT"
        else:
            gpose = gpred
            a.good_streak = 0
            if a.state == "VERFOLGT":
                self.events.append((t, f"{name}: Scan passt nicht (Hinknien? Verdeckt?) - Karte geschuetzt"))
            a.state = "UNSICHER"
            # Wiederfinden: nach RECOVER_AFTER s im Umkreis der letzten sicheren Position suchen
            since = t - a.last_good_t
            if (self.robust and since >= RECOVER_AFTER and t - a.last_reg_try >= RECOVER_AFTER
                    and len(src) >= 100 and a.last_good_pose is not None):
                a.last_reg_try = t
                r = self.register(src, hint=a.last_good_pose[:2], radius=min(1.0 + MAX_SPEED * since, 8.0))
                if r is not None and r[1] >= 0.6 and r[2] <= GATE_RMS and r[3]:
                    gpose = r[0]
                    a.odo.pose, a.odo.vel = compose(inverse(a.T_gl), gpose), np.zeros(3)  # Odometrie nachziehen
                    a.state, a.last_good_t = "VERFOLGT", t
                    self.events.append((t, f"{name}: im Umkreis wiedergefunden ({r[1] * 100:.0f} %, "
                                           f"{np.hypot(gpose[0] - gpred[0], gpose[1] - gpred[1]):.1f} m korrigiert)"))
            if self.robust and t - a.last_good_t > LOST_AFTER:
                a.T_gl, a.state = None, "WARTET"
                a.last_reg_try = -1e9
                a.odo, a.started = LocalOdometry(), None  # frische Teilkarte statt der verfaelschten
                self.events.append((t, f"{name}: Position verloren - ordne neu ein"))
        a.pose = gpose

        # 3) in die gemeinsame Karte schreiben - nur mit gutem, bestaetigtem Abgleich
        integrate = (good and lok and a.good_streak >= GOOD_STREAK) or bootstrapping and lok
        if not self.robust:
            integrate = len(src) > 0
        if integrate and len(src):
            self.grid.integrate(np.array(gpose[:2]), transform(gpose, src))
        a.log.append((t, a.state, gpose[0], gpose[1], gpose[2], inl, rms, bool(integrate)))
