"""3D-Modell aus der Punktwolke: Struktur-Extraktion und Export (OBJ, PLY, JSON).

Eingabe: Punkte (V,3) im Kartenrahmen (Schwerpunkte belegter Voxel), z = Hoehe ueber Boden.
Schritte (extract):
 1. Boden-/Deckenhoehe: staerkste waagrechte Lagen im z-Histogramm (unterste/oberste mit >= 25 % des Maximums).
 2. Normalen je Punkt (PCA ueber 24 Nachbarn bis 0,4 m, cKDTree).
 3. Waende: senkrechte Punkte (|n_z| < 0.3) im Band Boden+0.2..Boden+1.9 m (unter Tuerstuerzen) in die
    Draufsicht -> floorplan.extract_walls (Hough + Ausgleich, wie die 2D-Karte). Je Segment Hoehenbereich aus
    allen senkrechten Punkten nahe der Wandebene; "full" = Boden bis Decke (Raumwand), sonst Moebelseite.
 4. Durchgaenge: Luecke 0.6..1.6 m zwischen zwei Wandstuecken auf derselben Geraden, unten frei, oben
    Punkte auf der Wandebene -> Sturzhoehe = unterster Punkt darueber (ohne Sturz: lintel None).
 5. Waagrechte Flaechen (|n_z| > 0.85, zwischen Boden+0.2 und Decke-0.2): Zusammenhangskomponenten im
    5-cm-Raster, getrennt nach Hoehe (10 cm) -> Tischplatten, Regalboeden mit Hoehe, Flaeche, Umriss.
 6. Objekte: uebrige Punkte (nicht Boden/Decke, nicht auf Raumwaenden) -> Komponenten im 10-cm-Raster ->
    gedrehtes Rechteck (PCA), Hoehenbereich, Mittelpunkt.
Export: to_obj (Waende als Quads, mit Sturz ueber Durchgaengen; Boden/Decke als Rasterflaechen; Flaechen
als Faecher; Objekte als Quader), to_ply (binaer, Punkte mit Klassenfarbe), JSON = extract()-dict.
"""
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

import floorplan

CLASS_COLORS = {"floor": (120, 120, 120), "ceiling": (180, 180, 220), "wall": (255, 215, 64),
                "surface": (105, 240, 174), "object": (79, 195, 247), "other": (200, 120, 120)}


def _hist_layers(z, bin_=0.02, rel=0.25):
    if len(z) < 50:
        return None, None
    lo, hi = np.percentile(z, 0.2), np.percentile(z, 99.8)
    edges = np.arange(lo - bin_, hi + 2 * bin_, bin_)
    h, e = np.histogram(z, edges)
    hs = np.convolve(h, [1, 2, 1], "same")
    strong = np.flatnonzero(hs >= rel * hs.max())
    if len(strong) == 0:
        return None, None
    zf = e[strong[0]] + bin_ / 2
    zc = e[strong[-1]] + bin_ / 2
    zf = float(np.mean(z[np.abs(z - zf) < 0.04])) if np.any(np.abs(z - zf) < 0.04) else zf
    zc = float(np.mean(z[np.abs(z - zc) < 0.04])) if np.any(np.abs(z - zc) < 0.04) else zc
    if zc - zf < 1.5:
        zc = None
    return zf, zc


def normals(p, k=24, radius=0.4):
    tree = cKDTree(p)
    kk = min(k, len(p))
    d, idx = tree.query(p, k=kk, workers=-1)
    valid = d <= radius
    w = valid[..., None].astype(float)
    nv = np.maximum(valid.sum(1), 1)[:, None]
    nb = p[idx]
    mean = (nb * w).sum(1) / nv
    q = (nb - mean[:, None, :]) * w
    cov = np.einsum("mki,mkj->mij", q, q) / nv[..., None]
    ev, evec = np.linalg.eigh(cov)
    n = evec[:, :, 0]
    planar = (ev[:, 0] < 0.15 * np.maximum(ev[:, 1], 1e-12)) & (valid.sum(1) >= 5)
    # waagrecht-flach: Nachbarn (auch nur eine Scanlinie) liegen auf gleicher Hoehe und streuen in xy
    zstd = np.sqrt(np.maximum(cov[:, 2, 2], 0))
    spread = np.sqrt(np.maximum(cov[:, 0, 0] + cov[:, 1, 1], 0))
    zflat = (zstd < 0.012) & (spread > 0.05) & (valid.sum(1) >= 5)
    n[zflat & ~planar] = (0.0, 0.0, 1.0)
    planar = planar | zflat
    return n, planar, tree


def _seg_dist(xy, seg):
    a, b = seg[:2], seg[2:]
    e = b - a
    L2 = max(float(e @ e), 1e-12)
    u = np.clip(((xy - a) @ e) / L2, 0, 1)
    return np.hypot(*(xy - (a + u[:, None] * e)).T), u


def _rect(pts2):
    """Gedrehtes Rechteck um 2D-Punkte (PCA) -> (Mittelpunkt, Breite, Tiefe, Winkel Grad, Ecken (4,2))."""
    c = pts2.mean(0)
    q = pts2 - c
    if len(q) >= 3:
        _, vec = np.linalg.eigh(q.T @ q)
        ax = vec[:, 1]
    else:
        ax = np.array([1.0, 0.0])
    ay = np.array([-ax[1], ax[0]])
    s, t = q @ ax, q @ ay
    s0, s1, t0, t1 = s.min(), s.max(), t.min(), t.max()
    cc = c + ax * (s0 + s1) / 2 + ay * (t0 + t1) / 2
    corners = np.array([cc + ax * sx * (s1 - s0) / 2 + ay * sy * (t1 - t0) / 2
                        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    return cc, float(s1 - s0), float(t1 - t0), float(np.degrees(np.arctan2(ax[1], ax[0]))), corners


def _hull(pts2):
    """Konvexe Huelle (Monotone Chain) -> (K,2)."""
    P = np.unique(np.round(pts2, 3), axis=0)
    if len(P) < 3:
        return P
    P = P[np.lexsort((P[:, 1], P[:, 0]))]

    def half(pts):
        h = []
        for p in pts:
            while len(h) >= 2 and np.cross(h[-1] - h[-2], p - h[-2]) <= 0:
                h.pop()
            h.append(p)
        return h
    lower, upper = half(P), half(P[::-1])
    return np.array(lower[:-1] + upper[:-1])


def _area(pg):
    pg = np.asarray(pg, float).reshape(-1, 2)
    if len(pg) < 3:
        return 0.0
    return float(0.5 * abs(np.dot(pg[:, 0], np.roll(pg[:, 1], -1)) - np.dot(pg[:, 1], np.roll(pg[:, 0], -1))))


def extract(points, is_free=None, wall_band=(0.2, 1.9), floor_z=None, ceiling_z=None, max_object=3.5):
    """points (V,3) -> dict (JSON-faehig) + "labels" (V,) Klassen je Punkt (nicht im JSON)."""
    p = np.asarray(points, float).reshape(-1, 3)
    out = {"floor_z": None, "ceiling_z": None, "walls": [], "surfaces": [], "objects": [], "openings": []}
    labels = np.full(len(p), "other", dtype=object)
    if len(p) < 200:
        out["labels"] = labels
        return out
    n, planar, tree = normals(p)
    nz = np.abs(n[:, 2])
    hor = planar & (nz > 0.85)
    zf, zc = _hist_layers(p[hor, 2]) if hor.sum() > 100 else _hist_layers(p[:, 2])
    zf = floor_z if floor_z is not None else (zf if zf is not None else float(np.percentile(p[:, 2], 1)))
    zc = ceiling_z if ceiling_z is not None else zc
    out["floor_z"] = round(float(zf), 3)
    out["ceiling_z"] = round(float(zc), 3) if zc is not None else None
    top = zc if zc is not None else float(np.percentile(p[:, 2], 99.5))
    is_floor = np.abs(p[:, 2] - zf) < 0.06
    is_ceil = np.abs(p[:, 2] - top) < 0.06 if zc is not None else np.zeros(len(p), bool)
    labels[is_floor] = "floor"
    labels[is_ceil] = "ceiling"
    vert = (nz < 0.3) & ~is_floor & ~is_ceil

    # --- Waende ---
    band = vert & (p[:, 2] > zf + wall_band[0]) & (p[:, 2] < zf + wall_band[1])
    walls = []
    if band.sum() > 30:
        cells = np.unique(np.floor(p[band, :2] / 0.05).astype(np.int64), axis=0)
        pts2 = (cells + 0.5) * 0.05
        fp = floorplan.extract_walls(pts2, res=0.05, is_free=is_free)
        vp = p[vert]
        for seg in fp.segments:
            d, u = _seg_dist(vp[:, :2], seg)
            on = (d < 0.07) & (u > 0.0) & (u < 1.0)
            if on.sum() < 5:
                continue
            z = vp[on, 2]
            z0, z1 = float(np.percentile(z, 2)), float(np.percentile(z, 98))
            L = float(np.hypot(seg[2] - seg[0], seg[3] - seg[1]))
            # Raumwand: reicht von unten bis zur Decke, oder ist lang und hoch (Teile ausserhalb des Kipp-
            # bereichs nicht gesehen)
            full = L >= 0.5 and (z0 <= zf + 0.4) and ((z1 >= top - 0.3) or (L >= 1.2 and z1 - z0 >= 1.5))
            walls.append({"p0": [round(float(seg[0]), 3), round(float(seg[1]), 3)],
                          "p1": [round(float(seg[2]), 3), round(float(seg[3]), 3)],
                          "z0": round(z0, 3), "z1": round(z1, 3), "length": round(L, 3), "full": bool(full)})
    out["walls"] = walls
    on_wall = np.zeros(len(p), bool)
    on_long = np.zeros(len(p), bool)
    for w in walls:
        seg = np.array(w["p0"] + w["p1"], float)
        d, u = _seg_dist(p[:, :2], seg)
        near = (d < 0.08) & (u >= 0) & (u <= 1) & vert
        if w["full"]:
            on_wall |= near
        elif w["length"] >= 1.2:
            on_long |= near            # lange Moebelseite/Wandstueck: nicht als Objekt-Keim
    labels[on_wall] = "wall"

    # --- Durchgaenge ---
    openings = []
    allw = np.array([w["p0"] + w["p1"] for w in walls], float).reshape(-1, 4)
    for i in range(len(allw)):
        for j in range(i + 1, len(allw)):
            a, b = allw[i], allw[j]
            ua = (a[2:] - a[:2]) / max(np.hypot(*(a[2:] - a[:2])), 1e-9)
            ub = (b[2:] - b[:2]) / max(np.hypot(*(b[2:] - b[:2])), 1e-9)
            if abs(ua @ ub) < np.cos(np.radians(6)):
                continue
            nrm = np.array([-ua[1], ua[0]])
            rho = a[:2] @ nrm
            if max(abs(b[:2] @ nrm - rho), abs(b[2:] @ nrm - rho)) > 0.1:
                continue
            sa, sb = np.sort([a[:2] @ ua, a[2:] @ ua]), np.sort([b[:2] @ ua, b[2:] @ ua])
            g0, g1 = (sa[1], sb[0]) if sb[0] > sa[1] else (sb[1], sa[0])
            if not (0.6 <= g1 - g0 <= 1.6):
                continue
            s = p[:, :2] @ ua
            off = np.abs(p[:, :2] @ nrm - rho)
            gap = (off < 0.1) & (s > g0 + 0.05) & (s < g1 - 0.05)
            low = gap & (p[:, 2] > zf + 0.2) & (p[:, 2] < zf + 1.7)
            if low.sum() > 3:                     # unten nicht frei -> keine Oeffnung
                continue
            if is_free is not None:
                ss = np.arange(g0 + 0.05, g1 - 0.05, 0.05)
                if len(ss) and np.mean(is_free(nrm * rho + ss[:, None] * ua)) < 0.5:
                    continue
            high = gap & (p[:, 2] >= zf + 1.7) & ~is_ceil
            lintel = float(np.percentile(p[high, 2], 5)) if high.sum() >= 3 else None
            c = nrm * rho + ua * (g0 + g1) / 2
            q0, q1 = nrm * rho + ua * g0, nrm * rho + ua * g1
            openings.append({"center": [round(float(c[0]), 3), round(float(c[1]), 3)],
                             "p0": [round(float(q0[0]), 3), round(float(q0[1]), 3)],
                             "p1": [round(float(q1[0]), 3), round(float(q1[1]), 3)],
                             "width": round(float(g1 - g0), 3),
                             "lintel": None if lintel is None else round(lintel - zf, 3)})
    # doppelte (beide Wandseiten) zusammenfassen
    merged = []
    for o in openings:
        if all(np.hypot(o["center"][0] - m["center"][0], o["center"][1] - m["center"][1]) > 0.3 for m in merged):
            merged.append(o)
    out["openings"] = merged

    # --- waagrechte Flaechen ---
    sel = planar & (nz > 0.85) & (p[:, 2] > zf + 0.2) & (p[:, 2] < top - 0.2)
    surfaces = []
    if sel.sum() > 10:
        sp = p[sel]
        # Hoehenlagen: z sortiert, neue Lage bei einer Luecke > 4 cm
        order = np.argsort(sp[:, 2])
        zs = sp[order, 2]
        grp = np.empty(len(sp), int)
        grp[order] = np.r_[0, np.cumsum(np.diff(zs) > 0.04)]
        for zz in np.unique(grp):
            q = sp[grp == zz]
            if len(q) < 8:
                continue
            ij = np.floor(q[:, :2] / 0.05).astype(int)
            mn = ij.min(0)
            grid = np.zeros(ij.max(0) - mn + 1, bool)
            grid[tuple((ij - mn).T)] = True
            lab, nlab = ndimage.label(ndimage.binary_dilation(grid, iterations=2), np.ones((3, 3)))
            pl = lab[tuple((ij - mn).T)]
            for k in range(1, nlab + 1):
                m = pl == k
                if m.sum() < 6:
                    continue
                hull = _hull(q[m, :2])
                area = _area(hull)
                if area < 0.12:
                    continue
                c, w_, d_, ang, corners = _rect(q[m, :2])
                surfaces.append({"center": [round(float(c[0]), 3), round(float(c[1]), 3)],
                                 "z": round(float(np.median(q[m, 2]) - zf), 3), "area": round(area, 2),
                                 "size": [round(w_, 2), round(d_, 2)], "angle": round(ang, 1),
                                 "polygon": np.round(hull, 3).tolist()})
    # gleiche Flaeche in benachbarten Hoehenstufen zusammenfassen (groessere behalten)
    surfaces.sort(key=lambda s: -s["area"])
    keep = []
    for s in surfaces:
        if all(np.hypot(s["center"][0] - k["center"][0], s["center"][1] - k["center"][1]) > 0.3
               or abs(s["z"] - k["z"]) > 0.15 for k in keep):
            keep.append(s)
    out["surfaces"] = keep
    if keep:
        labels[sel] = "surface"

    # --- Objekte ---
    rest = ~is_floor & ~is_ceil & ~on_wall & ~on_long & (p[:, 2] > zf + 0.05) & (p[:, 2] < top - 0.05)
    objects = []
    if rest.sum() > 10:
        rp = p[rest]
        ij = np.floor(rp[:, :2] / 0.1).astype(int)
        mn = ij.min(0)
        cnt = np.zeros(ij.max(0) - mn + 1, int)
        np.add.at(cnt, tuple((ij - mn).T), 1)
        grid = cnt >= 2
        lab, nlab = ndimage.label(ndimage.binary_dilation(grid, iterations=1), np.ones((3, 3)))
        pl = lab[tuple((ij - mn).T)]
        ridx = np.flatnonzero(rest)
        for k in range(1, nlab + 1):
            m = pl == k
            if m.sum() < 15:
                continue
            q = rp[m]
            c, w_, d_, ang, corners = _rect(q[:, :2])
            z0, z1 = float(np.percentile(q[:, 2], 2)), float(np.percentile(q[:, 2], 99))
            if (z1 - z0 < 0.1 and w_ * d_ < 0.05) or max(w_, d_) > max_object:
                continue
            objects.append({"center": [round(float(c[0]), 3), round(float(c[1]), 3)],
                            "size": [round(w_, 2), round(d_, 2)], "angle": round(ang, 1),
                            "z0": round(z0 - zf, 3), "z1": round(z1 - zf, 3), "points": int(m.sum()),
                            "corners": np.round(corners, 3).tolist()})
            labels[ridx[m]] = np.where(labels[ridx[m]] == "surface", "surface", "object")
    out["objects"] = objects
    out["labels"] = labels
    return out


def public(model):
    """Modell ohne die Punkt-Labels (fuer JSON)."""
    return {k: v for k, v in model.items() if k != "labels"}


# --- Export ---------------------------------------------------------------------------------
def to_obj(model, floor_points=None, cell=0.5):
    """Flaechen-Mesh als OBJ-Text (m, z oben). Gruppen: walls, lintels, floor, ceiling, surfaces, objects."""
    V, F, lines = [], [], ["# 3D-Modell (fleet.recon3d), Einheit m, z oben"]
    zf = model.get("floor_z") or 0.0
    zc = model.get("ceiling_z")

    def quad(a, b, c, d):
        base = len(V) + 1
        V.extend([a, b, c, d])
        F.append((base, base + 1, base + 2, base + 3))

    groups = []
    start = 0
    for w in model.get("walls", []):
        (x0, y0), (x1, y1) = w["p0"], w["p1"]
        quad((x0, y0, w["z0"]), (x1, y1, w["z0"]), (x1, y1, w["z1"]), (x0, y0, w["z1"]))
    groups.append(("walls", start, len(F)))
    start = len(F)
    for o in model.get("openings", []):
        if o.get("lintel") is None:
            continue
        (x0, y0), (x1, y1) = o["p0"], o["p1"]
        z0, z1 = zf + o["lintel"], (zc if zc is not None else zf + o["lintel"] + 0.3)
        quad((x0, y0, z0), (x1, y1, z0), (x1, y1, z1), (x0, y0, z1))
    groups.append(("lintels", start, len(F)))
    if floor_points is not None and len(floor_points):
        cells = np.unique(np.floor(np.asarray(floor_points)[:, :2] / cell).astype(int), axis=0)
        for zz, name in ((zf, "floor"), (zc, "ceiling")):
            if zz is None:
                continue
            start = len(F)
            for i, j in cells:
                x0, y0 = i * cell, j * cell
                quad((x0, y0, zz), (x0 + cell, y0, zz), (x0 + cell, y0 + cell, zz), (x0, y0 + cell, zz))
            groups.append((name, start, len(F)))
    start = len(F)
    for s in model.get("surfaces", []):
        poly = s.get("polygon") or []
        if len(poly) < 3:
            continue
        base = len(V) + 1
        V.extend([(x, y, zf + s["z"]) for x, y in poly])
        F.append(tuple(range(base, base + len(poly))))
    groups.append(("surfaces", start, len(F)))
    start = len(F)
    for o in model.get("objects", []):
        c = np.asarray(o["corners"], float)
        z0, z1 = zf + o["z0"], zf + o["z1"]
        lo = [(x, y, z0) for x, y in c]
        hi = [(x, y, z1) for x, y in c]
        for k in range(4):
            quad(lo[k], lo[(k + 1) % 4], hi[(k + 1) % 4], hi[k])
        quad(*hi)
    groups.append(("objects", start, len(F)))
    for v in V:
        lines.append("v %.3f %.3f %.3f" % v)
    for name, a, b in groups:
        if b > a:
            lines.append(f"g {name}")
            lines.extend("f " + " ".join(str(i) for i in f) for f in F[a:b])
    return "\n".join(lines) + "\n"


def to_ply(points, labels=None):
    """Binaere PLY-Punktwolke (float32 xyz, uchar rgb nach Klasse)."""
    p = np.asarray(points, np.float32).reshape(-1, 3)
    head = ("ply\nformat binary_little_endian 1.0\ncomment fleet.recon3d\n"
            f"element vertex {len(p)}\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").encode()
    rgb = np.zeros((len(p), 3), np.uint8)
    rgb[:] = CLASS_COLORS["other"]
    if labels is not None:
        for k, col in CLASS_COLORS.items():
            rgb[np.asarray(labels) == k] = col
    rec = np.zeros(len(p), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    rec["x"], rec["y"], rec["z"] = p[:, 0], p[:, 1], p[:, 2]
    rec["r"], rec["g"], rec["b"] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    return head + rec.tobytes()
