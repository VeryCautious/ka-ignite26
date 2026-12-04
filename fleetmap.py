#!/usr/bin/env python3
"""Gemeinsame 2D-Karte fuer mehrere Einsatzkraefte mit je einem Lidar.

Bausteine
---------
LocalOdometry  je Einsatzkraft: eigene Bewegung relativ zum eigenen Start (Scan-zu-Teilkarte-ICP).
               Kurzfristig genau, driftet langfristig.
OccGrid        gemeinsame Belegungskarte mit Log-Odds: eine Wand braucht mehrere Treffer, ein
               Loeschen braucht mehrere Durchsichten -> einzelne schlechte Scans richten nichts an.
               Jede Zelle merkt sich die mittlere Lage ihrer Treffer (Waende als duenne Linien statt
               Zell-Treppen); Strahlen, die flach an einer Wand entlangstreifen, loeschen sie nicht.
FleetMap       verwaltet alle Einsatzkraefte:
                 - Einordnung neuer Kraefte: Grob-zu-fein-Suche (Wahrscheinlichkeitsfeld) der
                   lokalen Teilkarte in der gemeinsamen Karte, ICP-Verfeinerung, nur eindeutige
                   Treffer werden akzeptiert
                 - laufend: jeder Scan wird gegen die gemeinsame Karte ausgerichtet und korrigiert
                   die Drift der Odometrie (T_global_lokal); die Vorhersage der Odometrie zaehlt dabei
                   als schwache Messung, damit die Pose in glatten Fluren nicht laengs gleitet
                 - Torwaechter: nur gute, plausible Scans duerfen in die Karte
                   (Hinknien, Kippen, Verdecken -> Scan wird verworfen, Pose aus Vorhersage).
                   Bewertet wird, was die Karte erklaeren kann: Punkte in unbekanntem Gebiet zaehlen
                   neutral (Erkunden neuer Raeume), Punkte in als frei beobachtetem Raum dagegen
                 - andere Einsatzkraefte werden aus den Scans ausmaskiert

Waende und Grundriss aus der Karte: siehe floorplan.py (extract_walls).

Koordinaten: Sensor x rechts, y vorne; Pose (x, y, theta) mit theta mathematisch positiv;
Welt = R(theta) * p + (x, y). Die erste eingeordnete Einsatzkraft legt das Weltsystem fest.
"""
import numpy as np
from scipy import fft as sfft
from scipy import ndimage
from scipy.spatial import cKDTree

from rplidar_odometry import LocalMap, estimate_normals, icp, polar_to_xy, rot, voxel_down

# --- Parameter -----------------------------------------------------------------
RES = 0.05            # m, Zellgroesse der gemeinsamen Karte
L_HIT, L_MISS = 0.9, -0.4
L_MIN, L_MAX = -2.0, 3.5
L_OCC = 1.2           # ab hier "Wand" -> mind. 2 Treffer; Loeschen einer bestaetigten Wand ~6 Durchsichten
L_FREE = -0.5         # ab hier "abgesucht / frei"

GATE_INLIER = 0.5     # globaler Abgleich: Mindestanteil erklaerter Punkte (siehe FleetMap.explained);
                      # gemessen: Hinknien hoechstens 0.41, Erkunden neuer Raeume mindestens 0.65
GATE_MIN_MATCHED = 40 # ... und so viele Punkte muessen mindestens auf bekannten Waenden liegen
MATCH_DIST = 0.15     # m, so nah an einem Kartenpunkt gilt ein Scanpunkt als erklaert
EXPLORE_GATE = True   # Punkte in unbekanntem Gebiet zaehlen neutral (Erkunden wird nicht bestraft)
GATE_RMS = 0.05       # m, maximaler Restfehler
GATE_JUMP = (0.4, np.radians(15))   # max. Korrektur gegenueber der Vorhersage
GOOD_STREAK = 3       # so viele gute Scans in Folge, bevor wieder in die Karte geschrieben wird
LOST_AFTER = 3.0      # s ohne guten Abgleich -> neu einordnen
OTHER_AGENT_MASK = 0.7  # m Radius um andere Einsatzkraefte, der aus Scans entfernt wird
REG_MIN_KEYFRAMES = 3   # Teilkarte braucht so viele Schluessel-Scans vor dem Einordnungsversuch
REG_RETRY = 1.0         # s zwischen Einordnungsversuchen
REG_RES = 0.2           # m, Raster der Grobsuche beim Einordnen
REG_ANG_STEP = 6.0      # Grad, Winkelschritt der Grobsuche
REG_REFINE = 10         # so viele getrennte Kandidaten verfeinert ICP
RECOVER_AFTER = 0.5     # s ohne guten Abgleich -> im Umkreis der letzten sicheren Position suchen
SUBCELL = True          # Kartenpunkte = Mittel der echten Treffer je Zelle (statt Zellmitte)
MAX_HIT_WEIGHT = 40.0   # gleitendes Mittel der Trefferlage ueber hoechstens so viele Treffer
GRAZE_SIN = 0.34        # Strahlen flacher als ~20 Grad zur Wand loeschen deren Zellen nicht (0 = aus)
PRIOR_LOCAL = 0.1       # Gewicht der Vorhersage im Abgleich der Odometrie (gegen Gleiten in Fluren)
PRIOR_GLOBAL = 0.1      # ... und im Abgleich gegen die gemeinsame Karte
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
            # nach einer Luecke (verlorene Scans) kann die Vorhersage weiter danebenliegen:
            # Fangbereich und Tore wachsen mit der Zeit ueber den normalen Scan-Abstand hinaus
            late = min(max(dt - 0.15, 0.0), 2.0)
            stages = (1.0, 0.6, 0.3, 0.15) if late > 0.2 else (0.6, 0.3, 0.15)
            pose, inl, rms = icp(src, self.map, guess, max_dists=stages, prior=PRIOR_LOCAL if late == 0 else 0.0)
            jump = np.hypot(pose[0] - guess[0], pose[1] - guess[1])
            ok = (inl > 0.5 and rms < 0.08 and jump < 0.5 + 1.5 * late
                  and abs(wrap(pose[2] - guess[2])) < np.radians(20 + 120 * late))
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
    """Belegungskarte (Log-Odds). Jede Zelle merkt sich zusaetzlich die mittlere Lage ihrer Treffer,
    damit Waende als duenne Linien statt als Zell-Treppen vorliegen."""

    def __init__(self, res=RES, size_m=100.0):
        self.res = res
        self.n = int(size_m / res)
        self.off = self.n // 2
        shape = (self.n, self.n)
        self.L = np.zeros(shape, np.float32)
        self.w = np.zeros(shape, np.float32)    # Gewicht der Treffer
        self.sx = np.zeros(shape, np.float64)   # Summe der Trefferlagen
        self.sy = np.zeros(shape, np.float64)
        self.nx = np.zeros(shape, np.float32)   # Wandnormale je Zelle (0,0 = unbekannt), fuer den Streifschuss-Schutz
        self.ny = np.zeros(shape, np.float32)
        self._normal_cells = np.empty(0, np.int64)
        self.version = 0

    def _lin(self, xy):
        """-> (lineare Zellindizes, Maske der Punkte innerhalb der Karte)"""
        ij = np.floor(xy / self.res).astype(np.int64) + self.off
        ok = (ij >= 0).all(1) & (ij < self.n).all(1)
        return ij[ok, 0] * self.n + ij[ok, 1], ok

    def integrate(self, sensor_xy, world_pts):
        if len(world_pts) == 0:
            return
        L, w, sx, sy = self.L.ravel(), self.w.ravel(), self.sx.ravel(), self.sy.ravel()
        lin_h, ok_h = self._lin(world_pts)
        hits = np.unique(lin_h)
        # Freiraum entlang jedes Strahls bis kurz vor den Treffer
        vec = world_pts - sensor_xy
        d = np.hypot(vec[:, 0], vec[:, 1])
        u = vec / np.maximum(d, 1e-9)[:, None]
        step = self.res * 0.7
        s = np.arange(0.0, d.max(), step)
        mask = s[None, :] < (d[:, None] - 2 * self.res)
        samples = (sensor_xy + u[:, None, :] * s[None, :, None])[mask]
        lin_m, ok_m = self._lin(samples)
        if GRAZE_SIN > 0:  # flach an einer bekannten Wand entlang: kein Beweis, dass sie weg ist
            ray = np.nonzero(mask)[0][ok_m]
            nx, ny = self.nx.ravel()[lin_m], self.ny.ravel()[lin_m]
            graze = ((nx != 0) | (ny != 0)) & (np.abs(u[ray, 0] * nx + u[ray, 1] * ny) < GRAZE_SIN)
            lin_m = lin_m[~graze]
        miss = np.setdiff1d(np.unique(lin_m), hits, assume_unique=True)
        L[miss] += L_MISS
        gone = miss[L[miss] < 0]            # abgebaute Zellen vergessen ihre Trefferlage
        w[gone] = 0
        sx[gone] = 0
        sy[gone] = 0
        L[hits] += L_HIT
        np.clip(L, L_MIN, L_MAX, out=L)
        p = world_pts[ok_h]
        np.add.at(w, lin_h, 1.0)
        np.add.at(sx, lin_h, p[:, 0])
        np.add.at(sy, lin_h, p[:, 1])
        big = hits[w[hits] > MAX_HIT_WEIGHT]
        f = MAX_HIT_WEIGHT / w[big]
        sx[big] *= f
        sy[big] *= f
        w[big] = MAX_HIT_WEIGHT
        self.version += 1

    def cells_xy(self, mask):
        i, j = np.nonzero(mask)
        return np.c_[(i - self.off + 0.5) * self.res, (j - self.off + 0.5) * self.res]

    def occupied_points(self):
        mask = self.L > L_OCC
        if not SUBCELL:
            return self.cells_xy(mask)
        w = self.w[mask]
        pts = self.cells_xy(mask)
        has = w > 0
        pts[has, 0] = self.sx[mask][has] / w[has]
        pts[has, 1] = self.sy[mask][has] / w[has]
        return pts

    def is_free(self, xy):
        """Je Punkt: wurde die Zelle als frei beobachtet?"""
        xy = np.atleast_2d(xy)
        out = np.zeros(len(xy), bool)
        lin, ok = self._lin(xy)
        out[ok] = self.L.ravel()[lin] < L_FREE
        return out

    def set_normals(self, points, normals, valid):
        """Wandnormalen der aktuellen Kartenpunkte in die Zellen schreiben."""
        nx, ny = self.nx.ravel(), self.ny.ravel()
        nx[self._normal_cells] = 0
        ny[self._normal_cells] = 0
        lin, ok = self._lin(points[valid])
        nx[lin] = normals[valid][ok, 0]
        ny[lin] = normals[valid][ok, 1]
        self._normal_cells = lin


class MapView:
    """Punkte + KD-Baum + Normalen der belegten Zellen, fuer ICP."""

    def __init__(self, grid):
        self.points = grid.occupied_points()
        self.version = grid.version
        if len(self.points) >= 10:
            self.tree = cKDTree(self.points)
            self.normals, self.flat = estimate_normals(self.points, self.tree)
            if GRAZE_SIN > 0:
                grid.set_normals(self.points, self.normals, self.flat)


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
        self.last_src = np.empty((0, 2))  # zuletzt verarbeitete Scanpunkte (Sensorrahmen, bewegungskorrigiert)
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

    def reset_agent(self, name):
        """Einsatzkraft vergessen (z.B. Sender neu gestartet): Odometrie und Einordnung beginnen neu,
        die Karte bleibt."""
        a = self.agents.pop(name, None)
        if a is not None:
            self.events.append((a.log[-1][0] if a.log else 0.0, f"{name}: zurueckgesetzt (Sender neu gestartet)"))

    def _map_ready(self):
        v = self._view()
        return len(v.points) >= 200

    def explained(self, pose, src, view=None):
        """Wie gut erklaert die Karte den Scan an dieser Pose?
        erklaert   = Punkt liegt auf einer bekannten Wand
        Widerspruch = Punkt liegt in Raum, der als frei beobachtet wurde (Hinknien, Kippen, falsche Pose)
        neutral    = Punkt liegt in unbekanntem Gebiet (neuer Raum) - zaehlt nicht mit
        Gibt (erklaert / (erklaert + Widerspruch), Anzahl erklaert) zurueck."""
        view = view or self._view()
        w = transform(pose, src)
        d, _ = view.tree.query(w, distance_upper_bound=MATCH_DIST)
        matched = np.isfinite(d)
        if not EXPLORE_GATE:
            return float(matched.mean()), int(matched.sum())
        contra = ~matched & self.grid.is_free(w)
        n_m, n_c = int(matched.sum()), int(contra.sum())
        return n_m / max(n_m + n_c, 1), n_m

    # -- Einordnung: wo liegt die lokale Teilkarte in der gemeinsamen Karte? --
    def register(self, sub_pts, hint=None, radius=None):
        """Sucht die Pose, die sub_pts (lokales System bzw. Sensorrahmen) in die Karte legt.
        Mit hint/radius nur im Umkreis um die Position hint (Ursprung von sub_pts).
        Gibt (pose, inl, rms, eindeutig) oder None zurueck.

        Grobsuche: Wahrscheinlichkeitsfeld der Karte auf REG_RES-Raster; je Drehwinkel werden die
        Punkte gerastert und per FFT mit dem Feld korreliert - das bewertet alle Verschiebungen
        auf einmal. Die besten raeumlich getrennten Kandidaten verfeinert ICP."""
        view = self._view()
        occ = view.points
        if len(occ) < 200 or len(sub_pts) < 50:
            return None
        cres, sigma = REG_RES, 0.25
        sp = voxel_down(sub_pts, cres)
        center = sp.mean(0)
        sp = sp - center  # Suche um den Schwerpunkt -> Verschiebung = Lage des Schwerpunkts
        lo = occ.min(0) - 1.0
        shape = np.ceil((occ.max(0) + 1.0 - lo) / cres).astype(int) + 1
        mask = np.zeros(shape, bool)
        ij = np.floor((occ - lo) / cres).astype(int)
        mask[ij[:, 0], ij[:, 1]] = True
        field = np.exp(-0.5 * (ndimage.distance_transform_edt(~mask) * cres / sigma) ** 2).astype(np.float32)

        reach = int(np.ceil(np.hypot(sp[:, 0], sp[:, 1]).max() / cres)) + 1
        fshape = [sfft.next_fast_len(int(n + 2 * reach), real=True) for n in shape]
        F = sfft.rfft2(field, fshape)
        gx = lo[0] + (np.arange(shape[0]) + 0.5) * cres   # Schwerpunkt-Lage je Feldzelle
        gy = lo[1] + (np.arange(shape[1]) + 0.5) * cres
        cands = []
        for th in np.radians(np.arange(0.0, 360.0, REG_ANG_STEP)):
            R = rot(th)
            c = np.round(sp @ R.T / cres).astype(int)
            k0 = c.min(0)
            K = np.zeros(fshape, np.float32)
            np.add.at(K, (c[:, 0] - k0[0], c[:, 1] - k0[1]), 1.0)
            corr = sfft.irfft2(F * np.conj(sfft.rfft2(K)), fshape)
            score = corr[np.ix_((np.arange(shape[0]) + k0[0]) % fshape[0],
                                (np.arange(shape[1]) + k0[1]) % fshape[1])] / len(sp)
            if hint is not None:  # nur Posen, deren Ursprung im Umkreis des Hinweises liegt
                oc = R @ center
                far = ((gx[:, None] - oc[0] - hint[0]) ** 2 + (gy[None, :] - oc[1] - hint[1]) ** 2) > radius ** 2
                score = np.where(far, -1.0, score)
            peaks = np.flatnonzero((score == ndimage.maximum_filter(score, size=5)) & (score > 0))
            for k in peaks[np.argsort(score.ravel()[peaks])[-5:]]:
                i, j = divmod(int(k), shape[1])
                cands.append((float(score[i, j]), gx[i], gy[j], th))
        cands.sort(key=lambda cnd: -cnd[0])

        # die besten raeumlich getrennten Kandidaten mit ICP verfeinern
        picked = []
        for cnd in cands:
            if all(np.hypot(cnd[1] - p[1], cnd[2] - p[2]) > 0.6 or abs(wrap(cnd[3] - p[3])) > np.radians(12)
                   for p in picked):
                picked.append(cnd)
                if len(picked) >= REG_REFINE:
                    break
        results = []
        for score, x, y, th in picked:
            t_ = np.array([x, y]) - rot(th) @ center  # Schwerpunkt-Verschiebung -> Posen-Verschiebung
            pose, _, rms = icp(sub_pts, view, (t_[0], t_[1], th))
            if np.isfinite(rms):
                inl, n_m = self.explained(pose, sub_pts, view)
                if n_m >= max(GATE_MIN_MATCHED, 0.25 * len(sub_pts)):  # genug echte Ueberdeckung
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
        a.last_src = src

        # 1) noch nicht eingeordnet
        if a.T_gl is None:
            if not self._map_ready() and not any(b.T_gl is not None for b in self.agents.values()):
                # noch keine Karte: die erste Kraft legt das Weltsystem fest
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
            gpose, _, rms = icp(src, self._view(), gpred, prior=PRIOR_GLOBAL)
            inl, n_matched = self.explained(gpose, src)
            jump = np.hypot(gpose[0] - gpred[0], gpose[1] - gpred[1])
            good = (inl >= GATE_INLIER and n_matched >= GATE_MIN_MATCHED and rms <= GATE_RMS
                    and jump <= GATE_JUMP[0] and abs(wrap(gpose[2] - gpred[2])) <= GATE_JUMP[1])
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
        a.pose = gpose if a.T_gl is not None else None  # verloren -> keine veraltete Position melden

        # 3) in die gemeinsame Karte schreiben - nur mit gutem, bestaetigtem Abgleich
        integrate = (good and lok and a.good_streak >= GOOD_STREAK) or bootstrapping and lok
        if not self.robust:
            integrate = len(src) > 0
        if integrate and len(src):
            self.grid.integrate(np.array(gpose[:2]), transform(gpose, src))
        a.log.append((t, a.state, gpose[0], gpose[1], gpose[2], inl, rms, bool(integrate)))


# --- Bequemlichkeit: eine einzelne Aufnahme kartieren -------------------------------
def capture_scans(path, min_range=0.5, max_range=12.0):
    """Aufnahme -> Liste (rev, t_pts, pts) je Umdrehung (Sensorpunkte nach Entfernung gefiltert)."""
    from rplidar_capture import iter_revolutions, load_capture

    out = []
    for rev, t, ang, dist_mm, _q in iter_revolutions(load_capture(path)):
        d = dist_mm / 1000.0
        keep = (d >= min_range) & (d <= max_range)
        if keep.sum() >= 30:
            out.append((rev, t[keep], polar_to_xy(ang[keep], d[keep])))
    return out


def map_capture(path, name="A", on_scan=None, keep_scans=False):
    """Kartiert eine Aufnahme als einzelne Einsatzkraft.
    Gibt (FleetMap, posen) zurueck; posen = Liste (t, x, y, theta, rev) der verfolgten Scans.
    Mit keep_scans=True zusaetzlich je Pose (scanpunkte im Sensorrahmen, in_karte_eingetragen).
    on_scan(fm, k, t) wird nach jedem Scan aufgerufen (z.B. fuer Momentaufnahmen)."""
    fm = FleetMap()
    poses, scans = [], []
    for k, (rev, t_pts, pts) in enumerate(capture_scans(path)):
        fm.process(name, t_pts, pts)
        a = fm.agents[name]
        log = a.log[-1]
        if np.isfinite(log[2]):
            poses.append((log[0], log[2], log[3], log[4], rev))
            if keep_scans:
                scans.append((a.last_src, log[7]))
        if on_scan is not None:
            on_scan(fm, k, log[0])
    return (fm, poses, scans) if keep_scans else (fm, poses)
