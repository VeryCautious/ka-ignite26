"""Voxelkarte mit Freiraum-Loeschung fuer das 3D-Modell.

Zwei Teile:
    OccVoxels   Log-Odds je Voxel (int8, Einheit 0.1), in Bloecken zu 16^3 Voxeln nur dort gespeichert, wo
                Strahlen hinkamen. Treffer +0.9, Durchsicht -0.4, Grenzen -2.0..3.5 (wie fleetmap.OccGrid):
                eine Wand braucht mehrere Treffer, Loeschen mehrere Durchsichten -> Personen/Tueren, die sich
                bewegen, hinterlassen keine Geisterspuren, einzelne Fehlmessungen richten nichts an.
                Streifschuss-Schutz: ein Strahl loescht nur bis kurz vor seinen Treffer; je flacher er auf die
                Flaeche trifft (Richtung der Scanlinie aus den Nachbarpunkten), desto frueher hoert er auf
                (sonst wuerden flache Strahlen Boden/Waende neben ihrem Treffer wegradieren).
    HitStats    Trefferzahl + Summe der Trefferlagen je Voxel (Schwerpunkt = Punkt fuer das Modell).
Ausgabe: Schwerpunkte der Voxel mit Log-Odds > l_occ und >= min_hits Treffern.

    m = ReconMap(voxel=0.05)
    m.integrate(origin_xyz, world_pts)      # Punkte in Messreihenfolge (fuer die Scanlinien-Richtung)
    pts, cnt = m.occupied()
"""
import numpy as np

from fleet.recon3d.localize import LocMap3D, scan_tangents

CH = 16                      # Voxel je Blockkante
CH3 = CH ** 3
L_HIT, L_MISS = 9, -4        # Einheit 0.1
L_MIN, L_MAX = -20, 35
L_OCC = 5                    # > 0.5: mehr Treffer als Durchsichten (ein Treffer allein reicht nicht ganz)
L_FREE = -5
_OFF = 1 << 19


class OccVoxels:
    def __init__(self, voxel=0.05, max_chunks=60000):
        self.voxel = float(voxel)
        self.index = {}                                   # Blockschluessel -> Zeile
        self.L = np.zeros((256, CH3), np.int8)
        self.n = 0
        self.max_chunks = max_chunks
        self.full = False

    def _flat(self, ijk, create):
        """Voxelindizes (N,3) int -> flache Indizes in self.L (N,), -1 = Block fehlt/voll."""
        cijk = ijk >> 4
        loc = ((ijk[:, 0] & 15) << 8) | ((ijk[:, 1] & 15) << 4) | (ijk[:, 2] & 15)
        ck = ((cijk[:, 0] + _OFF) << 40) | ((cijk[:, 1] + _OFF) << 20) | (cijk[:, 2] + _OFF)
        uk, inv = np.unique(ck, return_inverse=True)
        rows = np.empty(len(uk), np.int64)
        for i, k in enumerate(uk.tolist()):
            r = self.index.get(k)
            if r is None:
                if not create or self.n >= self.max_chunks:
                    r = -1
                    self.full = self.full or create
                else:
                    r = self.index[k] = self.n
                    self.n += 1
                    if self.n > len(self.L):
                        self.L = np.concatenate([self.L, np.zeros((len(self.L), CH3), np.int8)])
            rows[i] = r
        row = rows[inv]
        return np.where(row >= 0, row * CH3 + loc, -1)

    def ijk(self, pts):
        return np.floor(np.asarray(pts, float) / self.voxel).astype(np.int64)

    def update(self, hit_pts, free_pts):
        Lf = self.L.reshape(-1)
        if len(free_pts):
            f = self._flat(self.ijk(free_pts), True)
            h = self._flat(self.ijk(hit_pts), True) if len(hit_pts) else np.zeros(0, np.int64)
            f = np.setdiff1d(np.unique(f[f >= 0]), h[h >= 0])
            Lf = self.L.reshape(-1)
            Lf[f] = np.maximum(Lf[f].astype(np.int16) + L_MISS, L_MIN).astype(np.int8)
        if len(hit_pts):
            h = self._flat(self.ijk(hit_pts), True)
            h = np.unique(h[h >= 0])
            Lf = self.L.reshape(-1)
            Lf[h] = np.minimum(Lf[h].astype(np.int16) + L_HIT, L_MAX).astype(np.int8)

    def value(self, pts):
        """Log-Odds (Einheit 0.1) an Punkten (N,3); unbekannt = 0."""
        if len(pts) == 0:
            return np.zeros(0, np.int16)
        f = self._flat(self.ijk(pts), False)
        out = np.zeros(len(f), np.int16)
        ok = f >= 0
        out[ok] = self.L.reshape(-1)[f[ok]]
        return out

    def copy(self):
        c = OccVoxels.__new__(OccVoxels)
        c.voxel, c.index, c.L, c.n = self.voxel, dict(self.index), self.L[:self.n].copy(), self.n
        c.max_chunks, c.full = self.max_chunks, self.full
        return c


def free_samples(origin, pts, voxel, min_d=0.3, graze_sin=0.15, max_margin=1.0):
    """Stuetzpunkte im freien Raum entlang der Strahlen origin -> pts (Messreihenfolge).
    Abbruch vor dem Treffer: margin = clip(1.5 voxel / sin(Einfallswinkel in der Messebene), 2 voxel, max_margin);
    Strahlen, die flacher als graze_sin auf die Flaeche treffen, loeschen gar nicht."""
    o = np.asarray(origin, float).reshape(3)
    v = pts - o
    d = np.linalg.norm(v, axis=1)
    u = v / np.maximum(d, 1e-9)[:, None]
    t = scan_tangents(pts)
    has = np.abs(t).sum(1) > 0
    g = np.abs((u * t).sum(1))
    sin_in = np.where(has, np.sqrt(np.clip(1 - g ** 2, 0, 1)), 1.0)
    margin = np.clip(1.5 * voxel / np.maximum(sin_in, 1e-3), 2 * voxel, max_margin)
    end = d - margin
    ok = (end > min_d) & (sin_in >= graze_sin)
    if not ok.any():
        return np.zeros((0, 3))
    u, end = u[ok], end[ok]
    step = 0.9 * voxel
    n = np.ceil((end - min_d) / step).astype(int)
    tot = int(n.sum())
    if tot == 0:
        return np.zeros((0, 3))
    ray = np.repeat(np.arange(len(n)), n)
    first = np.r_[0, np.cumsum(n)[:-1]]
    s = min_d + (np.arange(tot) - np.repeat(first, n)) * step
    return o + u[ray] * s[:, None]


class ReconMap:
    """Treffer-Schwerpunkte (HitStats) + Freiraum (OccVoxels)."""

    def __init__(self, voxel=0.05, carve=True, min_hits=2, l_occ=L_OCC):
        self.voxel = voxel
        self.hits = LocMap3D(voxel)
        self.occ = OccVoxels(voxel)
        self.carve, self.min_hits, self.l_occ = carve, min_hits, l_occ
        self.scans = 0

    def integrate(self, origin, pts):
        if len(pts) == 0:
            return
        self.hits.add(pts)
        free = free_samples(origin, pts, self.voxel) if self.carve else np.zeros((0, 3))
        self.occ.update(pts, free)
        self.scans += 1

    def occupied(self, min_hits=None, l_occ=None):
        """-> (Schwerpunkte (V,3), Trefferzahl (V,)) der belegten Voxel."""
        p, c = self.hits.points()
        mh = self.min_hits if min_hits is None else min_hits
        keep = c >= mh
        if self.carve:
            lo = self.l_occ if l_occ is None else l_occ
            keep &= self.occ.value(p) > lo
        return p[keep], c[keep]
