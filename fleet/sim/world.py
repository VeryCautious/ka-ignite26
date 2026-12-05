"""Simulierte Welt aus senkrechten Wandsegmenten mit Hoehenbereich (nur numpy).

Weltformat worlds/<name>.json (alle Laengen in m, Winkel in Grad):
{
  "name": "office",
  "wall_height": 2.6,                     # m, Boden z=0, Decke z=wall_height
  "sensor_z": 1.2,                        # optional: Hoehe des waagrechten Lidars (2D-Raycast)
  "wall_thickness": 0.12,                 # optional: "walls" werden zu Quadern dieser Dicke (0 = Linien)
  "walls":    [[x1, y1, x2, y2], [x1, y1, x2, y2, z0, z1], ...],   # Wandlinien (Mittellinie), raumhoch
  "doors":    [[x1, y1, x2, y2], ...],    # optional: Tueroeffnung (Linie quer durch die Luecke) -> Sturz
  "door_height": 2.0,                     #   von door_height bis wall_height, so dick wie die Wand
  "lines":    [[x1, y1, x2, y2], ...],    # optional: duenne Kanten (Glas, Gelaender ...), nie verdickt
  "boxes":    [[cx, cy, w, h], [cx, cy, w, h, winkel], ...],   # Moebel/Schraenke (Rechteck, gedreht)
  "polygons": [[[x, y], [x, y], ...], ...],                    # geschlossene Vielecke
  "circles":  [[cx, cy, r], ...],                              # Saeulen, Pflanzen, Tonnen (als Vieleck)
  "spawns":   [[x, y, theta], ...],       # Startposen, theta = Posenwinkel in Grad (0 = Blick nach +y, + = links)
  "floorplan": "captures/scan_..._floorplan.json"   # optional: Waende einer Aufnahme uebernehmen
}
Hoehen: jedes Element in boxes/polygons/circles/lines darf statt der Liste ein Objekt sein:
  {"p": [cx, cy, w, h], "z": [0, 0.75], "name": "Tisch"}   (Standard z = [0, wall_height])
Elemente, die nicht bis zur Decke reichen, bekommen eine Deckflaeche (tops: Polygon auf z1); haengende
Elemente (z0 > 0, z.B. Unterzug, Oberschrank) zusaetzlich eine Unterseite auf z0.
Der waagrechte Lidar (2D-Raycast) sieht nur Segmente mit z0 <= sensor_z <= z1 - Tische (0.75 m) und
Sofas (0.9 m) sind fuer ihn unsichtbar, wie in echt. Gegen Kollision zaehlt alles, was unter
BODY_HEIGHT beginnt (Tische ja, Tuerstuerze nein).
Ein captures/*_floorplan.json kann auch direkt geladen werden (Segmente mit "wall": true, raumhoch).

Koordinaten wie im Kartenrahmen: Pose (x, y, theta), theta mathematisch positiv, Koerper-y = Blickrichtung,
p_welt = R(theta) p_koerper + (x, y) -> theta = 0 heisst Blick nach +y, Blickrichtung (-sin theta, cos theta).
"""
import json
import math
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
WORLD_DIR = os.path.join(ROOT, "worlds")
CAPTURE_DIR = os.path.join(ROOT, "captures")
CIRCLE_SEG_LEN = 0.15   # m, Kantenlaenge, mit der Kreise als Vieleck angenaehert werden
SENSOR_Z = 1.2          # m, Standardhoehe des waagrechten Lidars
BODY_HEIGHT = 1.9       # m, Hindernisse, die darunter beginnen, blockieren das Gehen


class World:
    def __init__(self, name, segments, wall_height=2.5, spawns=None, bounds=None, path=None, seed=None,
                 segment_z=None, tops=None, sensor_z=SENSOR_Z):
        self.name = str(name)
        self.path = path
        self.wall_height = float(wall_height)
        self.sensor_z = float(sensor_z)
        seg = np.asarray(segments, float).reshape(-1, 4)
        if segment_z is None:
            sz = np.tile([0.0, self.wall_height], (len(seg), 1))
        else:
            sz = np.asarray(segment_z, float).reshape(-1, 2)
        keep = np.hypot(seg[:, 2] - seg[:, 0], seg[:, 3] - seg[:, 1]) > 1e-6
        seg, sz = seg[keep], sz[keep]
        if len(seg) == 0:
            raise ValueError(f"Welt {name}: keine Segmente")
        self.segments = seg                     # alle Segmente (auch fuer 3D)
        self.segment_z = sz                     # (M,2) z_min z_max
        self.tops = [([(float(x), float(y)) for x, y in poly], float(z)) for poly, z in (tops or [])]
        if bounds is None:
            xs, ys = seg[:, [0, 2]], seg[:, [1, 3]]
            bounds = (float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max()))
        self.bounds = tuple(float(v) for v in bounds)
        # Reflektivitaet je Segment (0..1, dunkle/glaenzende Flaechen geben seltener ein Echo);
        # fest aus dem Weltnamen, damit jeder Lauf dieselbe Welt sieht
        rs = np.random.default_rng(seed if seed is not None else _name_seed(self.name))
        self.reflectivity = np.clip(rs.normal(0.85, 0.12, len(seg)), 0.35, 1.0)
        self.reflectivity[rs.random(len(seg)) < 0.08] = 0.3
        # vorberechnet fuer den 2D-Raycast: nur Segmente auf Sensorhoehe
        self.ray_idx = np.flatnonzero((sz[:, 0] <= self.sensor_z) & (sz[:, 1] >= self.sensor_z))
        if len(self.ray_idx) == 0:
            raise ValueError(f"Welt {name}: kein Segment auf Sensorhoehe {self.sensor_z} m")
        rseg = seg[self.ray_idx]
        self._p = rseg[:, :2].copy()
        self._e = rseg[:, 2:] - rseg[:, :2]
        self._len = np.hypot(self._e[:, 0], self._e[:, 1])
        self._p32, self._e32 = self._p.astype(np.float32), self._e.astype(np.float32)
        # ... und fuer die Kollision: alles, was unter Koerperhoehe beginnt
        cseg = seg[sz[:, 0] < BODY_HEIGHT]
        self._cp = cseg[:, :2].copy()
        self._ce = cseg[:, 2:] - cseg[:, :2]
        self.spawns = [tuple(float(v) for v in s) for s in (spawns or [])]
        if not self.spawns:
            self.spawns = self._auto_spawns()

    def __repr__(self):
        b = self.bounds
        return (f"World({self.name!r}, {len(self.segments)} Segmente, {b[2] - b[0]:.1f} x {b[3] - b[1]:.1f} m, "
                f"{len(self.spawns)} Starts)")

    # -- Raycast ---------------------------------------------------------------------------
    def raycast(self, origins, dirs, max_range=12.0):
        """(N,2) Ursprung, (N,2) Einheitsrichtung -> (N,) Distanz in m, inf = nichts bis max_range."""
        return self.raycast_ex(origins, dirs, max_range)[0]

    def raycast_ex(self, origins, dirs, max_range=12.0, circles=None):
        """Wie raycast, zusaetzlich gegen Kreise (K,3) cx, cy, r (z.B. andere Einsatzkraefte).
        Nur Segmente auf Sensorhoehe (segment_z enthaelt sensor_z).
        -> (dist (N,), cos_incidence (N,) |Strahl . Normale| (1 = senkrecht),
            seg (N,) Index in self.segments, -1 = Kreis/nichts)"""
        o = np.asarray(origins, float).reshape(-1, 2)
        d = np.asarray(dirs, float).reshape(-1, 2)
        n = len(d)
        if len(o) == 1 and n > 1:
            o = np.broadcast_to(o, (n, 2))
        # float32 fuer die (N,M)-Felder: ~3x schneller, Fehler < 1e-5 m
        o32, d32 = o.astype(np.float32), d.astype(np.float32)
        dx, dy = d32[:, :1], d32[:, 1:]
        ex, ey = self._e32[:, 0], self._e32[:, 1]
        wx = self._p32[:, 0] - o32[:, :1]                          # (N,M)
        wy = self._p32[:, 1] - o32[:, 1:]
        den = dx * ey - dy * ex                                     # d x e
        with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
            inv = np.float32(1.0) / den
            t = wx * ey
            t -= wy * ex
            t *= inv
            u = wx * dy
            u -= wy * dx
            u *= inv
        bad = (u < 0.0) | (u > 1.0) | ~(t > 1e-6)                   # ~(t > ..) faengt auch nan ab
        t[bad] = np.inf
        seg = np.argmin(t, axis=1)
        rows = np.arange(n)
        dist = t[rows, seg].astype(float)
        cos_inc = np.abs(den[rows, seg]).astype(float) / self._len[seg]
        seg = np.where(np.isfinite(dist), self.ray_idx[seg], -1)   # Index in self.segments
        ox, oy = o[:, :1], o[:, 1:]
        dx, dy = d[:, :1], d[:, 1:]
        if circles is not None and len(circles):
            c = np.asarray(circles, float).reshape(-1, 3)
            fx, fy = ox - c[:, 0], oy - c[:, 1]                     # (N,K)
            b = fx * dx + fy * dy
            cc = fx * fx + fy * fy - c[:, 2] ** 2
            disc = b * b - cc
            with np.errstate(invalid="ignore"):
                tc = -b - np.sqrt(disc)
            tc = np.where((disc >= 0) & (tc > 1e-9), tc, np.inf)
            k = np.argmin(tc, axis=1)
            tk = tc[rows, k]
            closer = tk < dist
            if closer.any():
                tf = np.where(closer, tk, 0.0)
                hx = ox[:, 0] + tf * dx[:, 0] - c[k, 0]
                hy = oy[:, 0] + tf * dy[:, 0] - c[k, 1]
                ci = np.abs(hx * dx[:, 0] + hy * dy[:, 0]) / np.maximum(np.hypot(hx, hy), 1e-9)
                dist = np.where(closer, tk, dist)
                cos_inc = np.where(closer, ci, cos_inc)
                seg = np.where(closer, -1, seg)
        far = dist > max_range
        dist = np.where(far, np.inf, dist)
        seg = np.where(far, -1, seg)
        cos_inc = np.where(np.isfinite(dist), cos_inc, 0.0)
        return dist, cos_inc, seg

    # -- Kollision -------------------------------------------------------------------------
    def wall_distance(self, xy):
        """(K,2) Punkte -> (K,) Abstand zum naechsten Hindernis unter Koerperhoehe (in Bloecken)."""
        q = np.asarray(xy, float).reshape(-1, 2)
        out = np.full(len(q), np.inf)
        p, e = self._cp, self._ce
        if len(p) == 0:
            return out
        l2 = np.maximum((e ** 2).sum(1), 1e-12)
        step = max(1, 400000 // max(len(p), 1))
        for i in range(0, len(q), step):
            qq = q[i:i + step]
            wx = qq[:, :1] - p[:, 0]
            wy = qq[:, 1:] - p[:, 1]
            s = np.clip((wx * e[:, 0] + wy * e[:, 1]) / l2, 0.0, 1.0)
            out[i:i + step] = np.sqrt((wx - s * e[:, 0]) ** 2 + (wy - s * e[:, 1]) ** 2).min(axis=1)
        return out

    def is_free(self, xy, radius=0.25):
        """True, wenn ein Kreis mit radius um xy kein Hindernis unter Koerperhoehe beruehrt und in den Grenzen
        liegt. Geprueft wird der Abstand zu Kanten - das Innere eines geschlossenen Moebelstuecks gilt nicht als
        belegt (man kommt von aussen nicht hinein; der Autopilot plant nur in erreichbaren Zellen)."""
        x, y = float(xy[0]), float(xy[1])
        b = self.bounds
        if not (b[0] - 1.0 <= x <= b[2] + 1.0 and b[1] - 1.0 <= y <= b[3] + 1.0):
            return False
        return bool(self.wall_distance([[x, y]])[0] >= radius)

    def _auto_spawns(self, n=4):
        """Startposen ohne Angabe: freie Punkte mit viel Abstand zu Waenden, die von Waenden umgeben sind."""
        b = self.bounds
        res = 0.25
        gx = np.arange(b[0] + res, b[2], res)
        gy = np.arange(b[1] + res, b[3], res)
        X, Y = np.meshgrid(gx, gy)
        pts = np.c_[X.ravel(), Y.ravel()]
        clear = self.wall_distance(pts)
        # "innen": in mindestens 6 von 8 Richtungen eine Wand in Reichweite
        ang = np.radians(np.arange(0, 360, 45))
        dirs = np.c_[np.cos(ang), np.sin(ang)]
        cand = np.flatnonzero(clear >= 0.6)
        if len(cand) == 0:
            cand = np.argsort(-clear)[:50]
        rs = np.random.default_rng(_name_seed(self.name))
        cand = rs.permutation(cand)[:400]
        good = []
        for k in cand:
            hits = np.isfinite(self.raycast(np.repeat(pts[k:k + 1], 8, 0), dirs, 10.0)).sum()
            if hits >= 7:
                good.append((clear[k], k))
        good.sort(reverse=True)
        out = []
        for c, k in good:
            if all(np.hypot(*(pts[k] - np.array(s[:2]))) > 3.0 for s in out):
                out.append((float(pts[k][0]), float(pts[k][1]), float(rs.uniform(-np.pi, np.pi))))
            if len(out) >= n:
                break
        return out or [(float(pts[cand[0]][0]), float(pts[cand[0]][1]), 0.0)]


# --- Laden -----------------------------------------------------------------------------------
def _name_seed(name):
    return sum((i + 1) * ord(c) for i, c in enumerate(name)) % (2 ** 31)


def _rect_pts(cx, cy, w, h, ang_deg=0.0):
    c, s = math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))
    pts = [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in pts]


def _circle_pts(cx, cy, r):
    n = max(8, int(math.ceil(2 * math.pi * r / CIRCLE_SEG_LEN)))
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def _thick_pts(x1, y1, x2, y2, t, extend=True):
    """Wand als Quader der Dicke t (Enden um t/2 verlaengert, damit Ecken dicht sind)."""
    L = math.hypot(x2 - x1, y2 - y1)
    if L < 1e-9:
        return None
    ux, uy = (x2 - x1) / L, (y2 - y1) / L
    nx, ny, h = -uy, ux, t / 2
    k = h if extend else 0.0
    a = (x1 - ux * k, y1 - uy * k)
    b = (x2 + ux * k, y2 + uy * k)
    return [(a[0] + nx * h, a[1] + ny * h), (b[0] + nx * h, b[1] + ny * h),
            (b[0] - nx * h, b[1] - ny * h), (a[0] - nx * h, a[1] - ny * h)]


def _poly(pts):
    pts = [(float(p[0]), float(p[1])) for p in pts]
    return [[*pts[i], *pts[(i + 1) % len(pts)]] for i in range(len(pts))]


class _Builder:
    """Sammelt Segmente mit Hoehenbereich und waagrechte Flaechen."""

    def __init__(self, wall_height):
        self.H = wall_height
        self.seg, self.z, self.tops = [], [], []

    def lines(self, segs, z0=0.0, z1=None):
        z1 = self.H if z1 is None else z1
        for s in segs:
            self.seg.append([float(v) for v in s[:4]])
            self.z.append([float(z0), float(z1)])

    def solid(self, pts, z0=0.0, z1=None, top=True):
        """Geschlossenes Vieleck von z0 bis z1, mit Deckel/Unterseite, wenn es nicht raumhoch ist."""
        if not pts:
            return
        z1 = self.H if z1 is None else z1
        self.lines(_poly(pts), z0, z1)
        if top and z1 < self.H - 1e-6:
            self.tops.append((list(pts), float(z1)))
        if top and z0 > 1e-6:
            self.tops.append((list(pts), float(z0)))


def _item(v, H):
    """Element aus boxes/polygons/circles/lines: Liste oder {"p": [...], "z": [z0, z1]}."""
    if isinstance(v, dict):
        z = v.get("z", [0.0, H])
        return v["p"], float(z[0]), float(z[1]), bool(v.get("top", True))
    return v, 0.0, H, True


def floorplan_segments(path, walls_only=True):
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    return [[s["x1"], s["y1"], s["x2"], s["y2"]] for s in d.get("segments", [])
            if s.get("wall", False) or not walls_only]


def _resolve(p, base):
    if os.path.isabs(p) or os.path.exists(p):
        return p
    for cand in (os.path.join(base, p), os.path.join(ROOT, p)):
        if os.path.exists(cand):
            return cand
    return p


def world_from_dict(d, path=None):
    base = os.path.dirname(path) if path else ROOT
    H = float(d.get("wall_height", 2.5))
    t = float(d.get("wall_thickness", 0.0))
    B = _Builder(H)
    for w in d.get("walls", []):
        z0, z1 = (float(w[4]), float(w[5])) if len(w) >= 6 else (0.0, H)
        if t > 0:
            B.solid(_thick_pts(*map(float, w[:4]), t), z0, z1)
        else:
            B.lines([w[:4]], z0, z1)
    dh = float(d.get("door_height", 2.0))
    for w in d.get("doors", []):                      # Tuersturz ueber der Oeffnung
        if dh < H:
            if t > 0:   # Oeffnung quer zur Wand: Sturz liegt in der Wand, Dicke t entlang der Oeffnungsnormalen
                B.solid(_thick_pts(*map(float, w[:4]), t, extend=False), dh, H)
            else:
                B.lines([w[:4]], dh, H)
    for v in d.get("lines", []):
        p, z0, z1, _ = _item(v, H)
        B.lines([p], z0, z1)
    for v in d.get("boxes", []):
        p, z0, z1, top = _item(v, H)
        B.solid(_rect_pts(*p), z0, z1, top)
    for v in d.get("polygons", []):
        p, z0, z1, top = _item(v, H)
        B.solid([tuple(q) for q in p], z0, z1, top)
    for v in d.get("circles", []):
        p, z0, z1, top = _item(v, H)
        B.solid(_circle_pts(*p), z0, z1, top)
    if d.get("floorplan"):
        B.lines(floorplan_segments(_resolve(d["floorplan"], base), d.get("floorplan_walls_only", True)))
    spawns = [(float(s[0]), float(s[1]), math.radians(float(s[2]) if len(s) > 2 else 0.0))
              for s in d.get("spawns", [])]
    name = d.get("name") or (os.path.splitext(os.path.basename(path))[0] if path else "welt")
    return World(name, B.seg, H, spawns, d.get("bounds"), path, segment_z=B.z, tops=B.tops,
                 sensor_z=d.get("sensor_z", SENSOR_Z))


def load_world(name_or_path):
    """Name aus worlds/ (ohne .json), Pfad zu einer Welt-JSON oder zu einem *_floorplan.json."""
    if isinstance(name_or_path, World):
        return name_or_path
    s = str(name_or_path)
    cands = [s, s + ".json", os.path.join(WORLD_DIR, s), os.path.join(WORLD_DIR, s + ".json"),
             os.path.join(ROOT, s)]
    path = next((c for c in cands if os.path.isfile(c)), None)
    if path is None:
        raise FileNotFoundError(f"Welt '{s}' nicht gefunden (vorhanden: {', '.join(list_worlds()) or '-'})")
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    if "segments" in d and "walls" not in d:     # Grundriss einer Aufnahme
        name = os.path.basename(path).replace("_floorplan.json", "").replace(".json", "")
        traj = path.replace("_floorplan.json", "_trajectory.csv")
        # Kartenrahmen der Aufnahme: die Aufnahme begann bei Pose (0, 0, 0) (Blick nach +y)
        spawns = [(0.0, 0.0, 0.0)] if os.path.exists(traj) else None
        w = World(name, floorplan_segments(path), 2.5, spawns, None, path)
        if not w.is_free(w.spawns[0][:2], 0.3):
            w.spawns = w._auto_spawns()
        return w
    return world_from_dict(d, path)


def list_worlds():
    """Namen der Welten in worlds/ (ohne .json)."""
    if not os.path.isdir(WORLD_DIR):
        return []
    return sorted(os.path.splitext(n)[0] for n in os.listdir(WORLD_DIR) if n.endswith(".json"))
