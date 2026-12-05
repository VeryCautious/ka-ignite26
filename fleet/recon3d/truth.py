"""Wahrheit aus der Sim-Welt fuer die Bewertung: Flaechen, Objekte, Tueren, Sichtbarkeit.

Flaechen-Primitive (alle im Sim-Weltrahmen, m):
    senkrechte Rechtecke  je Weltsegment: Strecke (x1,y1)-(x2,y2), z0..z1 (World.segments/segment_z)
    waagrechte Vielecke   World.tops (Tischplatten, Regalboeden, Unterseiten) + Boden z=0 + Decke z=wall_height
Objekte / Tueren werden zusaetzlich aus der Welt-JSON gelesen (boxes/circles/polygons mit "name", "doors"),
weil World nur Segmente kennt. Fehlt die JSON (Duck-Typing-Welt), gibt es nur Flaechen.

    tm = TruthModel(world)
    d = tm.distance(points)              # (N,) Abstand Punkt -> naechste wahre Flaeche
    tm.objects, tm.doors, tm.wall_faces  # Listen von dicts
"""
import json
import math
import os

import numpy as np
from scipy.spatial import cKDTree

from fleet.sim.scan3d import points_in_polygon


def _rect(cx, cy, w, h, ang=0.0):
    a = math.radians(ang)
    c, s = math.cos(a), math.sin(a)
    pts = [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in pts]


def _circle(cx, cy, r, seg_len=0.15):
    n = max(8, int(math.ceil(2 * math.pi * r / seg_len)))
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def _world_json(world):
    path = getattr(world, "path", None)
    if not path or not os.path.isfile(path) or not path.endswith(".json"):
        return None
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    return d if "walls" in d else None


class TruthModel:
    def __init__(self, world, sample=0.1):
        self.world = world
        self.H = float(getattr(world, "wall_height", 2.5) or 2.5)
        seg = np.asarray(world.segments, float).reshape(-1, 4)
        sz = getattr(world, "segment_z", None)
        sz = np.tile([0.0, self.H], (len(seg), 1)) if sz is None else np.asarray(sz, float).reshape(-1, 2)
        self.seg, self.segz = seg, sz
        self.tops = [(np.asarray(p, float).reshape(-1, 2), float(z)) for p, z in (getattr(world, "tops", None) or [])]
        b = world.bounds
        self.bounds = tuple(float(v) for v in b)
        self.objects, self.doors = [], []
        d = _world_json(world)
        if d is not None:
            self._parse_json(d)
        self.wall_faces = self._wall_faces(d)
        self._build_index(sample)

    # --- Objekte / Tueren aus der JSON ---------------------------------------------------
    def _parse_json(self, d):
        H = self.H
        for kind in ("boxes", "circles", "polygons"):
            for v in d.get(kind, []):
                if isinstance(v, dict):
                    p, z, name = v["p"], v.get("z", [0.0, H]), v.get("name", kind)
                else:
                    p, z, name = v, [0.0, H], kind
                if kind == "boxes":
                    poly = _rect(*p)
                elif kind == "circles":
                    poly = _circle(*p)
                else:
                    poly = [tuple(q) for q in p]
                poly = np.asarray(poly, float)
                z0, z1 = float(z[0]), float(z[1])
                area = 0.5 * abs(np.dot(poly[:, 0], np.roll(poly[:, 1], -1)) - np.dot(poly[:, 1], np.roll(poly[:, 0], -1)))
                self.objects.append({"name": name, "poly": poly, "z0": z0, "z1": z1,
                                     "center": poly.mean(0), "area": float(area),
                                     "table": z1 <= 1.05 and z0 < 0.05 and area >= 0.3})
        dh = float(d.get("door_height", 2.0))
        for w in d.get("doors", []):
            a, b = np.array(w[:2], float), np.array(w[2:4], float)
            self.doors.append({"p0": a, "p1": b, "center": (a + b) / 2, "width": float(np.hypot(*(b - a))),
                               "lintel": dh if dh < H else None})

    def _wall_faces(self, d):
        """Senkrechte Rechtecke, die zu Raumwaenden gehoeren (raumhoch, aus "walls"), als Index-Maske."""
        full = (self.segz[:, 0] <= 0.01) & (self.segz[:, 1] >= self.H - 0.01)
        if d is None:
            return full
        # Moebel bis zur Decke (Pfeiler, Regale bis H) zaehlen nicht als Wand: Segmente innerhalb eines Objekts
        is_obj = np.zeros(len(self.seg), bool)
        mid = (self.seg[:, :2] + self.seg[:, 2:]) / 2
        for o in self.objects:
            pg = o["poly"]
            lo, hi = pg.min(0) - 0.02, pg.max(0) + 0.02
            near = (mid >= lo).all(1) & (mid <= hi).all(1)
            is_obj |= near
        return full & ~is_obj

    # --- Abstand Punkt -> Flaechen ------------------------------------------------------
    def _build_index(self, step):
        """Stuetzpunkte aller Primitive (fuer die Kandidatensuche), Primitiv-Index je Stuetzpunkt."""
        pts, ids = [], []
        for k, ((x1, y1, x2, y2), (z0, z1)) in enumerate(zip(self.seg, self.segz)):
            L = math.hypot(x2 - x1, y2 - y1)
            s = np.linspace(0, 1, max(2, int(L / step) + 1))
            z = np.linspace(z0, z1, max(2, int((z1 - z0) / step) + 1))
            S, Z = np.meshgrid(s, z)
            P = np.c_[x1 + S.ravel() * (x2 - x1), y1 + S.ravel() * (y2 - y1), Z.ravel()]
            pts.append(P)
            ids.append(np.full(len(P), k))
        nseg = len(self.seg)
        for t, (pg, z) in enumerate(self.tops):
            lo, hi = pg.min(0), pg.max(0)
            gx, gy = np.meshgrid(np.arange(lo[0], hi[0] + step, step), np.arange(lo[1], hi[1] + step, step))
            gx, gy = gx.ravel(), gy.ravel()
            ins = points_in_polygon(gx, gy, pg)
            P = np.c_[np.r_[gx[ins], pg[:, 0]], np.r_[gy[ins], pg[:, 1]], np.full(ins.sum() + len(pg), z)]
            pts.append(P)
            ids.append(np.full(len(P), nseg + t))
        self._pts = np.vstack(pts)
        self._ids = np.concatenate(ids)
        self._tree = cKDTree(self._pts)
        self._step = step

    def _dist_seg(self, p, k):
        x1, y1, x2, y2 = self.seg[k].T
        z0, z1 = self.segz[k].T
        ex, ey = x2 - x1, y2 - y1
        L2 = np.maximum(ex * ex + ey * ey, 1e-12)
        u = np.clip(((p[:, 0] - x1) * ex + (p[:, 1] - y1) * ey) / L2, 0, 1)
        dxy = np.hypot(p[:, 0] - (x1 + u * ex), p[:, 1] - (y1 + u * ey))
        dz = np.maximum(0, np.maximum(z0 - p[:, 2], p[:, 2] - z1))
        return np.hypot(dxy, dz)

    def _dist_top(self, p, t):
        pg, z = self.tops[t]
        ins = points_in_polygon(p[:, 0], p[:, 1], pg)
        q = np.roll(pg, -1, 0)
        e = q - pg
        L2 = np.maximum((e ** 2).sum(1), 1e-12)
        u = np.clip(((p[:, None, :2] - pg[None]) * e[None]).sum(2) / L2[None], 0, 1)
        dxy = np.linalg.norm(p[:, None, :2] - (pg[None] + u[..., None] * e[None]), axis=2).min(1)
        dxy = np.where(ins, 0.0, dxy)
        return np.hypot(dxy, p[:, 2] - z)

    def distance(self, points, k=8):
        """(N,3) -> (N,) Abstand zur naechsten wahren Flaeche (Boden/Decke als Ebenen innerhalb bounds)."""
        p = np.asarray(points, float).reshape(-1, 3)
        if len(p) == 0:
            return np.zeros(0)
        best = np.minimum(np.abs(p[:, 2]), np.abs(p[:, 2] - self.H))
        _, nn = self._tree.query(p, k=k)
        cand = self._ids[nn]                                     # (N,k)
        nseg = len(self.seg)
        for prim in np.unique(cand):
            rows = np.flatnonzero((cand == prim).any(1))
            dd = self._dist_seg(p[rows], prim) if prim < nseg else self._dist_top(p[rows], prim - nseg)
            best[rows] = np.minimum(best[rows], dd)
        return best

    # --- Sichtbarkeit -------------------------------------------------------------------
    def visible_columns(self, xy, positions, max_range=8.0, tol=0.08):
        """(K,2) Punkte auf Flaechen, (P,2) Standorte -> (K,) bool: von mindestens einem Standort im 2D-Raycast
        (Segmente auf Sensorhoehe) frei sichtbar und naeher als max_range."""
        xy = np.asarray(xy, float).reshape(-1, 2)
        vis = np.zeros(len(xy), bool)
        for o in np.asarray(positions, float).reshape(-1, 2):
            v = xy - o
            d = np.hypot(v[:, 0], v[:, 1])
            cand = np.flatnonzero(~vis & (d < max_range) & (d > 0.3))
            if len(cand) == 0:
                continue
            dirs = v[cand] / d[cand, None]
            r = self.world.raycast(np.broadcast_to(o, (len(cand), 2)), dirs, max_range + 1.0)
            vis[cand] = r >= d[cand] - tol
        return vis

    def wall_samples(self, step=0.1):
        """Stuetzpunkte der wahren Wandflaechen (raumhohe Waende) -> (pts (K,3), Spalten-Index (K,), Spalten-xy).
        Je Spalte (Lage entlang der Wand) mehrere Hoehen."""
        cols, pts, colid = [], [], []
        for k in np.flatnonzero(self.wall_faces):
            x1, y1, x2, y2 = self.seg[k]
            z0, z1 = self.segz[k]
            L = math.hypot(x2 - x1, y2 - y1)
            n = max(1, int(L / step))
            s = (np.arange(n) + 0.5) / n
            z = np.arange(z0 + step / 2, z1, step)
            # Normale der Flaeche (2D), Spalte leicht vor die Flaeche legen fuer den Raycast (beide Seiten)
            for i, si in enumerate(s):
                c = np.array([x1 + si * (x2 - x1), y1 + si * (y2 - y1)])
                cols.append(c)
                cid = len(cols) - 1
                pts.append(np.c_[np.full(len(z), c[0]), np.full(len(z), c[1]), z])
                colid.append(np.full(len(z), cid))
        if not cols:
            return np.zeros((0, 3)), np.zeros(0, int), np.zeros((0, 2))
        return np.vstack(pts), np.concatenate(colid), np.asarray(cols)
