"""Kartenprodukte des Fleet-Servers -> Soll-Volumen aus Minecraft-Bloecken.

Eingang (alles im Kartenrahmen des Fleet-Servers, Meter):
    Raster der 2D-Engine  uint8 (H, W): 0 unbekannt, 1 frei, 2 belegt; origin = obere linke Ecke, res m
    walls / edges / doors Strecken [x1, y1, x2, y2] aus floorplan (Waende, kurze Kanten, Durchgaenge)
    points3d              (N, 3) Voxel-Schwerpunkte der 3D-Engine (z = Hoehe ueber Boden)
    trails                {Farbindex: [(x, y), ...]} zurueckgelegter Weg je Einsatzkraft

Abbildung Karte -> Bloecke (Layout):
    erst um -axis drehen (Hauptrichtung der Waende -> Waende liegen gerade im Blockraster),
    dann  block_x = floor(x' * scale),  block_z = floor(-y' * scale)   (Karte y = Norden = Minecraft -z,
    damit nichts gespiegelt ist),  block_y: 0 = Bodenschicht, 1.. = Hoehe.
    scale = Bloecke je Meter (4 -> ein Block = 25 cm).

Was gebaut wird:
    freie Zelle           Boden (FLOOR)
    Wand-/Kantenstrecke   Wand raumhoch (WALL) - gerade gezogen aus den erkannten Strecken
    belegt, keine Strecke Hindernis halbhoch (OBSTACLE); direkt an einer Wand geht es in ihr auf
    Durchgang             farbige Schwelle (DOOR_FLOOR) + Sturz darueber (LINTEL)
    Spur                  Boden in der Farbe der Einsatzkraft
    3D-Punkte             Block je getroffener Zelle, nach Hoehe eingefaerbt (VOX0..)
"""
import math
import struct
import zlib

import numpy as np

from fleet.minecraft.blocks import (AIR, DOOR_FLOOR, FLOOR, LINTEL, N_TRAIL, N_VOX, OBSTACLE, TRAIL0, VOX0, WALL)


class Layout:
    """Abbildung Kartenrahmen <-> Blockkoordinaten (relativ zum Ursprung der Bruecke)."""

    def __init__(self, scale=4.0, axis_deg=0.0, wall_height=2.5, obstacle_height=1.0, door_height=2.0,
                 max_height=3.0):
        self.scale = float(scale)
        self.axis_deg = float(axis_deg)
        self.wall_h = max(1, int(round(wall_height * self.scale)))          # Bloecke ueber dem Boden
        self.obst_h = max(1, min(self.wall_h, int(round(obstacle_height * self.scale))))
        self.door_h = max(1, min(self.wall_h - 1, int(round(door_height * self.scale)))) if self.wall_h > 1 else 1
        self.top_h = max(self.wall_h, int(math.ceil(max_height * self.scale)))
        self.ny = self.top_h + 1                                            # + Bodenschicht

    def with_axis(self, axis_deg):
        new = Layout.__new__(Layout)
        new.__dict__.update(self.__dict__)
        new.axis_deg = float(axis_deg)
        return new

    def rotate(self, xy):
        """(N, 2) Karte -> (N, 2) gedrehter Rahmen (Meter)."""
        a = math.radians(self.axis_deg)
        c, s = math.cos(a), math.sin(a)
        xy = np.asarray(xy, float).reshape(-1, 2)
        return np.c_[c * xy[:, 0] + s * xy[:, 1], -s * xy[:, 0] + c * xy[:, 1]]

    def to_block_f(self, xy):
        """(N, 2) Karte -> (N, 2) Blockkoordinaten (x, z) als Gleitkomma."""
        r = self.rotate(xy)
        return np.c_[r[:, 0] * self.scale, -r[:, 1] * self.scale]

    def to_block(self, xy):
        return np.floor(self.to_block_f(xy)).astype(np.int64)

    def yaw_deg(self, theta):
        """Blickrichtung der Karte (theta, rad; 0 = Karten-Norden +y) -> Minecraft-Gierwinkel (0 = Sueden)."""
        yaw = 180.0 - (math.degrees(theta) - self.axis_deg)
        return (yaw + 180.0) % 360.0 - 180.0


def dominant_axis(segments):
    """Hauptrichtung der Strecken in Grad, (-45, 45], laengengewichtet (Richtungen modulo 90 Grad).
    -> (winkel_grad, gesamtlaenge_m, anteil 0..1 der Laenge, die an der Hauptrichtung liegt)."""
    s = np.asarray(segments, float).reshape(-1, 4)
    if len(s) == 0:
        return 0.0, 0.0, 0.0
    dx, dy = s[:, 2] - s[:, 0], s[:, 3] - s[:, 1]
    ln = np.hypot(dx, dy)
    total = float(ln.sum())
    if total <= 0:
        return 0.0, 0.0, 0.0
    ang = np.arctan2(dy, dx)
    v = (ln * np.exp(4j * ang)).sum()
    axis = math.degrees(np.angle(v)) / 4.0
    dev = np.abs((np.degrees(ang) - axis + 45.0) % 90.0 - 45.0)
    return axis, total, float(ln[dev < 5.0].sum() / total)


def decode_png_indexed(data):
    """8-Bit-PNG (Palette oder Graustufen, wie fleet/pngutil.py es schreibt) -> uint8 (H, W)."""
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("kein PNG")
    pos, idat, w = 8, [], None
    while pos + 8 <= len(data):
        n, tag = struct.unpack(">I4s", data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + n]
        pos += 12 + n
        if tag == b"IHDR":
            w, h, depth, ctype, _c, _f, interlace = struct.unpack(">IIBBBBB", body)
            if depth != 8 or ctype not in (0, 3) or interlace:
                raise ValueError("nur 8 Bit, Palette/Graustufen, ohne Interlace")
        elif tag == b"IDAT":
            idat.append(body)
        elif tag == b"IEND":
            break
    if w is None:
        raise ValueError("PNG ohne IHDR")
    raw = np.frombuffer(zlib.decompress(b"".join(idat)), np.uint8).reshape(h, w + 1)
    filt, img = raw[:, 0], raw[:, 1:]
    if not filt.any():
        return img.copy()
    out = np.zeros((h, w), np.uint8)                 # allgemeiner Weg (fremde PNG-Schreiber): Filter 1-4
    prev = np.zeros(w, np.int32)
    for r in range(h):
        line, f = img[r].astype(np.int32), int(filt[r])
        if f == 1:
            line = np.cumsum(line) & 255
        elif f == 2:
            line = (line + prev) & 255
        elif f in (3, 4):
            cur = np.zeros(w, np.int32)
            for c in range(w):
                a = cur[c - 1] if c else 0
                b, cc = prev[c], (prev[c - 1] if c else 0)
                if f == 3:
                    pred = (a + b) >> 1
                else:
                    p = a + b - cc
                    pa, pb, pc = abs(p - a), abs(p - b), abs(p - cc)
                    pred = a if pa <= pb and pa <= pc else (b if pb <= pc else cc)
                cur[c] = (line[c] + pred) & 255
            line = cur
        out[r] = line
        prev = line
    return out


SNAP_TAN = math.tan(math.radians(4.0))     # Strecken bis 4 Grad neben einer Blockachse werden gerade gezogen
SNAP_HOLD = 0.75                            # Bloecke: so weit darf eine Wandlinie wandern, bevor sie umzieht
ROW_KEEP = 0.6                              # eine schon benutzte Blockreihe bleibt, solange sie so viel Belegung hat


class SnapLines:
    """Gedaechtnis der Wandlinien (Blockkoordinate quer zur Wand, Reihenmitte) ueber die Kartenversionen.
    Die Ausgleichsgerade einer Wand wackelt von Version zu Version um Zentimeter; ohne Gedaechtnis
    spraenge eine Wand nahe einer Blockgrenze staendig um einen Block hin und her."""

    def __init__(self):
        self.old = {0: np.zeros(0), 1: np.zeros(0)}       # Achse (0: Linie x = const, 1: z = const) -> Koordinaten
        self.new = {0: [], 1: []}

    def known(self, axis, row):
        old = self.old[axis]
        return bool(len(old)) and bool(np.any(np.abs(old - (row + 0.5)) < 0.01))

    def use(self, axis, value):
        self.new[axis].append(float(value))
        return value

    def snap(self, axis, value):
        """Wert auf eine bekannte Linie ziehen, wenn sie nah genug liegt."""
        old = self.old[axis]
        if len(old):
            i = int(np.argmin(np.abs(old - value)))
            if abs(old[i] - value) <= SNAP_HOLD:
                value = float(old[i])
        return self.use(axis, value)

    def commit(self):
        self.old = {k: np.unique(np.asarray(v, float)) for k, v in self.new.items()}
        self.new = {0: [], 1: []}


def _line_cells(p, q, step=0.25):
    n = max(2, int(math.ceil(float(np.hypot(*(q - p))) / step)) + 1)
    t = np.linspace(0.0, 1.0, n)[:, None]
    return np.floor(p + t * (q - p)).astype(np.int64)


def _segment_cells(layout, segs, step=0.25, snap=None, occ=None):
    """Strecken [x1, y1, x2, y2] (Karte) -> eindeutige Blockzellen (M, 2) (x, z).

    Die Strecken stammen aus einer Ausgleichsrechnung, die je Kartenversion neu laeuft: sie wackeln um
    Zentimeter, das Belegungsraster dagegen ist stabil. Damit Waende nicht flackern, bestimmt deshalb das
    Raster (occ = (n_occ, is_occ, x0, z0), Zaehler je Blockzelle), WO gebaut wird, die Strecke nur, DASS:
      fast achsparallel (bis 4 Grad, snap gesetzt)  eine gerade Blockreihe - die eigene oder eine daneben,
                           je nachdem, wo das Raster am staerksten belegt ist; eine schon benutzte Reihe bleibt
      schraeg              die belegten Zellen auf und direkt neben der Strecke
    Ohne occ (kein Raster, Durchgaenge): die Zellen entlang der Strecke, an bekannte Wandlinien gezogen."""
    segs = np.asarray(segs, float).reshape(-1, 4)
    if len(segs) == 0:
        return np.zeros((0, 2), np.int64)
    a, b = layout.to_block_f(segs[:, :2]), layout.to_block_f(segs[:, 2:])
    cells = []
    for p, q in zip(a, b):
        dx, dz = abs(q[0] - p[0]), abs(q[1] - p[1])
        ax = None if snap is None else (1 if dz <= SNAP_TAN * dx else (0 if dx <= SNAP_TAN * dz else None))
        if ax is not None:                                   # ax = Koordinate, die entlang der Wand konstant ist
            along = 1 - ax
            v = (p[ax] + q[ax]) / 2.0
            row = None
            if occ is not None:
                n_occ, _is_occ, x0, z0 = occ
                lo, hi = sorted((int(math.floor(p[along])), int(math.floor(q[along]))))
                idx = np.arange(lo, hi + 1) - (x0, z0)[along]
                idx = idx[(idx >= 0) & (idx < n_occ.shape[along])]
                base, scores = int(math.floor(v)), {}
                for cand in (base - 1, base, base + 1):
                    r = cand - (x0, z0)[ax]
                    if 0 <= r < n_occ.shape[ax] and len(idx):
                        scores[cand] = float(n_occ[idx, r].sum() if ax == 1 else n_occ[r, idx].sum())
                best = max(scores.values(), default=0.0)
                if best > 0:
                    kept = [c for c in scores if snap.known(ax, c) and scores[c] >= ROW_KEEP * best]
                    row = max(kept, key=lambda c: (scores[c], -c)) if kept else \
                        max(scores, key=lambda c: (scores[c], -abs(c - base), -c))
            v = snap.use(ax, row + 0.5) if row is not None else snap.snap(ax, v)
            p[ax] = q[ax] = v
            cells.append(_line_cells(p, q, step))
        elif occ is not None:
            n_occ, is_occ, x0, z0 = occ
            g = _line_cells(p, q, step)
            around = (g[:, None, :] + _NEIGH[None, :, :]).reshape(-1, 2) - (x0, z0)
            ok = (around[:, 0] >= 0) & (around[:, 0] < is_occ.shape[0]) & (around[:, 1] >= 0) & (around[:, 1] < is_occ.shape[1])
            around = around[ok]
            cells.append(around[is_occ[around[:, 0], around[:, 1]]] + (x0, z0))
        else:
            cells.append(_line_cells(p, q, step))
    return np.unique(np.concatenate(cells), axis=0)


_NEIGH = np.array([(dx, dz) for dx in (-1, 0, 1) for dz in (-1, 0, 1)], np.int64)


class MapData:
    """Was die Bruecke zuletzt vom Fleet-Server geholt hat (alles optional)."""

    def __init__(self):
        self.raster = None          # uint8 (H, W)
        self.origin = (0.0, 0.0)    # Weltkoordinate der oberen linken Ecke
        self.res = 0.05
        self.walls = np.zeros((0, 4))
        self.edges = np.zeros((0, 4))
        self.doors = np.zeros((0, 4))
        self.points3d = np.zeros((0, 3), np.float32)
        self.version2d = -1
        self.version3d = -1

    def free_area_m2(self):
        return 0.0 if self.raster is None else float((self.raster == 1).sum()) * self.res ** 2


def plan_2d(layout, md, snap=None, prev_wall=None):
    """Raster + Strecken -> Zell-Listen in Blockkoordinaten.
    -> dict(floor, wall, obstacle, door) je (M, 2) int64 (x, z); leer, wenn es nichts gibt.
    snap: SnapLines der Bruecke (haelt Wandlinien ueber Kartenversionen ruhig) oder None.
    prev_wall: Wandzellen des vorigen Plans. Die Streckenerkennung laeuft je Kartenversion neu und
    verliert Waende zeitweise wieder; eine einmal gebaute Wandzelle bleibt deshalb stehen, solange das
    Raster dort noch belegt ist und keine neue Strecke direkt daneben sie ersetzt (sonst wuerden Waende
    im Sekundentakt zwischen raumhoch und halbhoch flackern)."""
    empty = np.zeros((0, 2), np.int64)
    out = {"floor": empty, "wall": empty, "obstacle": empty, "door": empty}
    snap = snap if snap is not None else SnapLines()
    segs = np.concatenate([np.asarray(md.walls, float).reshape(-1, 4), np.asarray(md.edges, float).reshape(-1, 4)])
    r = md.raster
    rows, cols = np.nonzero(r) if r is not None and r.size else (np.zeros(0, int), np.zeros(0, int))
    if len(rows) == 0:                                        # (noch) kein Raster: nur die Strecken
        out["wall"], out["door"] = _segment_cells(layout, segs, snap=snap), _segment_cells(layout, md.doors, snap=snap)
        snap.commit()
        return out
    x = md.origin[0] + (cols + 0.5) * md.res
    y = md.origin[1] - (rows + 0.5) * md.res
    cell = layout.to_block(np.c_[x, y])
    x0, z0 = cell.min(0)
    nx, nz = (cell.max(0) - (x0, z0) + 1).tolist()
    lin = (cell[:, 0] - x0) * nz + (cell[:, 1] - z0)
    occ = r[rows, cols] == 2
    n_occ = np.bincount(lin[occ], minlength=nx * nz).reshape(nx, nz)
    n_free = np.bincount(lin[~occ], minlength=nx * nz).reshape(nx, nz)
    n_sub = max(1.0, (1.0 / (layout.scale * md.res)) ** 2)    # Rasterzellen je Block
    occ_min = max(1, int(round(0.4 * math.sqrt(n_sub))))
    is_occ = n_occ >= occ_min
    is_free = (n_free >= max(1.0, 0.3 * n_sub)) & ~is_occ
    wall = _segment_cells(layout, segs, snap=snap, occ=(n_occ, is_occ, x0, z0))
    door = _segment_cells(layout, md.doors, snap=snap)       # Durchgang: an die Linie der Wand daneben
    snap.commit()
    # belegte Zellen direkt neben einer Wand gehen in ihr auf
    def neighbours(cells):
        """Zahl der Zellen aus cells im 3x3-Umfeld jeder Rasterzelle (nx, nz)."""
        cnt = np.zeros((nx + 2, nz + 2), np.int16)
        c = cells - (x0, z0)
        c = c[(c[:, 0] >= 0) & (c[:, 0] < nx) & (c[:, 1] >= 0) & (c[:, 1] < nz)]
        for dx in (0, 1, 2):
            for dz in (0, 1, 2):
                np.add.at(cnt, (c[:, 0] + dx, c[:, 1] + dz), 1)
        return cnt[1:-1, 1:-1]

    if prev_wall is not None and len(prev_wall):
        # Alte Wandzelle bleibt, solange sie belegt ist - ausser eine neue Wand laeuft direkt daneben entlang
        # (>= 2 neue Zellen im Umfeld: die Wand ist eine Reihe weitergerueckt). Eine einzelne neue Nachbarzelle
        # ist nur das Ende einer kuerzer gewordenen Strecke: die alte Zelle gehoert weiter zur selben Wand.
        cnt = neighbours(wall)
        pl = np.asarray(prev_wall, np.int64) - (x0, z0)
        pl = pl[(pl[:, 0] >= 0) & (pl[:, 0] < nx) & (pl[:, 1] >= 0) & (pl[:, 1] < nz)]
        stay = pl[(n_occ[pl[:, 0], pl[:, 1]] >= 1) & (cnt[pl[:, 0], pl[:, 1]] <= 1)]
        if len(stay):
            wall = np.unique(np.concatenate([wall, stay + (x0, z0)]), axis=0)
    near = neighbours(wall) > 0
    out["obstacle"] = np.argwhere(is_occ & ~near) + (x0, z0)
    out["floor"] = np.argwhere(is_free | (is_occ & near)) + (x0, z0)
    out["wall"], out["door"] = wall, door
    return out


def plan_3d(layout, points, min_points=2, floor_tol=0.12):
    """3D-Punkte -> (Zellen (M, 3) int64 (x, y, z-Block), Palettenindex (M,)). Punkte am Boden werden
    zu Bodenbloecken (Schicht 0), alles darueber nach Hoehe eingefaerbt."""
    p = np.asarray(points, float).reshape(-1, 3)
    if len(p) == 0:
        return np.zeros((0, 3), np.int64), np.zeros(0, np.uint8)
    xz = layout.to_block(p[:, :2])
    by = np.where(p[:, 2] < floor_tol, 0, 1 + np.floor(p[:, 2] * layout.scale)).astype(np.int64)
    keep = (by >= 0) & (by <= layout.top_h) & (p[:, 2] > -0.3)
    cells = np.c_[xz[keep, 0], by[keep], xz[keep, 1]]
    if len(cells) == 0:
        return np.zeros((0, 3), np.int64), np.zeros(0, np.uint8)
    uniq, cnt = np.unique(cells, axis=0, return_counts=True)
    per_face = (1.0 / (layout.scale * 0.05)) ** 2             # 5-cm-Voxel je Blockflaeche
    uniq = uniq[cnt >= min(min_points, max(1, int(per_face / 4)))]
    if len(uniq) == 0:
        return np.zeros((0, 3), np.int64), np.zeros(0, np.uint8)
    frac = (uniq[:, 1] - 1) / max(1, layout.top_h - 1)
    typ = np.where(uniq[:, 1] == 0, FLOOR, VOX0 + np.clip((frac * N_VOX).astype(int), 0, N_VOX - 1)).astype(np.uint8)
    return uniq, typ


def trail_cells(layout, pts):
    """Wegpunkte (Karte) -> Blockzellen entlang des Weges."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    if len(pts) == 0:
        return np.zeros((0, 2), np.int64)
    if len(pts) == 1:
        return layout.to_block(pts)
    return _segment_cells(layout, np.c_[pts[:-1], pts[1:]], step=0.5)


def compose(layout, have, plan2d=None, vox=None, trails=None, extrude=True):
    """Zell-Listen -> Soll-Volumen in Lage/Groesse von have (have wird bei Bedarf vergroessert).
    plan2d: Ergebnis von plan_2d; vox: Ergebnis von plan_3d; trails: {Farbindex: Zellen (M, 2)}."""
    groups = []
    if plan2d:
        groups += [c for c in plan2d.values() if len(c)]
    if trails:
        groups += [c for c in trails.values() if len(c)]
    if vox is not None and len(vox[0]):
        groups.append(vox[0][:, [0, 2]])
    if groups:
        allc = np.concatenate(groups)
        lo, hi = allc.min(0), allc.max(0)
        have.ensure(int(lo[0]), int(lo[1]), int(hi[0]) + 1, int(hi[1]) + 1)
    want = have.like(AIR)
    d, x0, z0 = want.data, want.x0, want.z0
    if d.size == 0:
        return want
    if plan2d:
        f, w, o, dr = plan2d["floor"], plan2d["wall"], plan2d["obstacle"], plan2d["door"]
        d[f[:, 0] - x0, 0, f[:, 1] - z0] = FLOOR
        if extrude:
            d[o[:, 0] - x0, 0, o[:, 1] - z0] = FLOOR
            for y in range(1, layout.obst_h + 1):
                d[o[:, 0] - x0, y, o[:, 1] - z0] = OBSTACLE
            if len(dr):
                d[dr[:, 0] - x0, 0, dr[:, 1] - z0] = DOOR_FLOOR
                d[dr[:, 0] - x0, 1:layout.wall_h + 1, dr[:, 1] - z0] = AIR
                for y in range(layout.door_h + 1, layout.wall_h + 1):
                    d[dr[:, 0] - x0, y, dr[:, 1] - z0] = LINTEL
            d[w[:, 0] - x0, 0, w[:, 1] - z0] = FLOOR
            for y in range(1, layout.wall_h + 1):
                d[w[:, 0] - x0, y, w[:, 1] - z0] = WALL
        else:
            d[o[:, 0] - x0, 0, o[:, 1] - z0] = FLOOR
            d[w[:, 0] - x0, 0, w[:, 1] - z0] = FLOOR
    if trails:
        for idx, c in trails.items():
            if len(c):
                cx, cz = c[:, 0] - x0, c[:, 1] - z0
                on_floor = (d[cx, 0, cz] == FLOOR) & (d[cx, 1, cz] == AIR)
                d[cx[on_floor], 0, cz[on_floor]] = TRAIL0 + idx % N_TRAIL
    if vox is not None and len(vox[0]):
        c, t = vox
        d[c[:, 0] - x0, c[:, 1], c[:, 2] - z0] = t
    return want
