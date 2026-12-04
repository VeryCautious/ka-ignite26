#!/usr/bin/env python3
"""Grundriss aus einer Karte: gerade Wandstuecke erkennen und von Einrichtung trennen.

Verfahren
---------
1. je Kartenpunkt die lokale Ausrichtung (Normale) schaetzen
2. Hough-Abstimmung: jeder Punkt stimmt nur fuer Geraden nahe seiner eigenen Ausrichtung
3. staerkste Gerade nehmen, Punkte darauf einsammeln, Gerade per Ausgleich verfeinern,
   entlang der Geraden in zusammenhaengende Stuecke teilen; lange, dicht belegte Stuecke
   werden Wandsegmente, ihre Stimmen werden entfernt; wiederholen
4. Segmente auf derselben Geraden zusammenfuegen (kleine Luecken), optional nur dort,
   wo die Luecke nicht als frei beobachtet ist (Tueren bleiben offen)
5. Klassen nach Laenge: Wand (>= WALL_LEN), kurze Kante (>= min_len), Rest = Einrichtung/Sonstiges

Aufruf:
    python3 floorplan.py                         # neueste Aufnahme -> *_floorplan.png/.json/.svg
    python3 floorplan.py captures/scan_X.csv --align

Als Bibliothek:
    from floorplan import extract_walls
    fp = extract_walls(points)        # fp.segments (M,4), fp.labels je Punkt, fp.is_wall je Segment
"""
import argparse
import json
import os
import sys
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

WALL_LEN = 1.2        # m, ab dieser Laenge gilt ein gerades Stueck als Wand
MIN_LEN = 0.5         # m, kuerzere gerade Stuecke werden nicht als Segment gefuehrt

C_WALL = "#ffd740"    # Waende
C_EDGE = "#c79100"    # kurze gerade Kanten (Wandstummel, Pfeiler, Schrankseiten)
C_OTHER = "#78909c"   # Einrichtung / Sonstiges
C_FREE = "#1c262b"    # abgesucht / frei
C_DOOR = "#69f0ae"    # Durchgang
AGENT_COLORS = ["#ff4fd8", "#4fc3f7", "#b2ff59", "#ff8a65", "#b388ff"]


@dataclass
class Floorplan:
    segments: np.ndarray   # (M, 4): x1, y1, x2, y2
    labels: np.ndarray     # je Eingabepunkt: Segmentindex oder -1
    lengths: np.ndarray    # (M,)
    is_wall: np.ndarray    # (M,) bool: Laenge >= WALL_LEN
    axis_deg: float        # Hauptrichtung des Gebaeudes (0..90 Grad, math. positiv gegen x)
    axis_share: float      # Anteil der Wandlaenge, der (+-3 Grad) an den Hauptachsen ausgerichtet ist
    doors: np.ndarray      # (D, 4) Durchgaenge als Strecken (nur wenn is_free uebergeben wurde)

    @property
    def wall_points_mask(self):
        m = np.zeros(len(self.labels), bool)
        ok = self.labels >= 0
        m[ok] = self.is_wall[self.labels[ok]]
        return m

    @property
    def wall_length(self):
        return float(self.lengths[self.is_wall].sum())


def _normals(p, tree, k=24, radius=0.3):
    k = min(k, len(p))
    d, idx = tree.query(p, k=k)
    nb = p[idx]
    valid = d <= radius
    w = valid[..., None].astype(float)
    n_valid = np.maximum(valid.sum(1), 1)[:, None]
    mean = (nb * w).sum(1) / n_valid
    c = (nb - mean[:, None, :]) * w
    cov = np.einsum("mki,mkj->mij", c, c) / n_valid[..., None]
    evals, evecs = np.linalg.eigh(cov)
    flat = (evals[:, 0] < 0.08 * np.maximum(evals[:, 1], 1e-12)) & (valid.sum(1) >= 5)
    return evecs[:, :, 0], flat


def _tls(pts):
    """Ausgleichsgerade: Normale n und Abstand rho (n . p = rho)."""
    c = pts.mean(0)
    _, vecs = np.linalg.eigh(np.cov((pts - c).T))
    n = vecs[:, 0]
    return n, float(c @ n)


def extract_walls(points, res=0.05, min_len=MIN_LEN, wall_len=WALL_LEN, tol=0.06, max_gap=0.3,
                  min_fill=0.45, merge_gap=0.3, is_free=None, max_iter=4000):
    """points: (N, 2) Kartenpunkte (z.B. belegte Zellen). is_free(xy)->bool je Punkt (optional)
    wird beim Zusammenfuegen (Luecke nicht frei -> schliessen) und fuer Durchgaenge benutzt."""
    P = np.asarray(points, float)
    N = len(P)
    labels = np.full(N, -1)
    empty = Floorplan(np.empty((0, 4)), labels, np.empty(0), np.empty(0, bool), 0.0, 0.0, np.empty((0, 4)))
    if N < 20:
        return empty
    c0 = P.mean(0)
    Q = P - c0
    tree = cKDTree(Q)
    normals, flat = _normals(Q, tree)

    # --- Hough-Abstimmung, gefuehrt von der Punktausrichtung ---
    step = np.radians(1.0)
    n_th = 180
    thetas = np.arange(n_th) * step
    cos_t, sin_t = np.cos(thetas), np.sin(thetas)
    R = float(np.hypot(Q[:, 0], Q[:, 1]).max()) + 2 * res
    n_rho = int(np.ceil(2 * R / res)) + 2
    voters = np.flatnonzero(flat)
    if len(voters) < 10:
        return empty
    th_n = np.arctan2(normals[voters, 1], normals[voters, 0]) % np.pi
    offs = np.arange(-4, 5)
    ti = (np.round(th_n / step).astype(int)[:, None] + offs[None, :]) % n_th
    rho = Q[voters, 0, None] * cos_t[ti] + Q[voters, 1, None] * sin_t[ti]
    ri = np.round((rho + R) / res).astype(int)
    vote_idx = ti * n_rho + ri
    acc = np.bincount(vote_idx.ravel(), minlength=n_th * n_rho).astype(np.int32)
    voter_pos = np.full(N, -1)
    voter_pos[voters] = np.arange(len(voters))

    assigned = np.zeros(N, bool)
    segs = []
    min_votes = max(5, int(0.5 * min_len / res))
    cos_tol = np.cos(np.radians(20))
    for _ in range(max_iter):
        k = int(acc.argmax())
        if acc[k] < min_votes:
            break
        t_i, r_i = divmod(k, n_rho)
        n = np.array([cos_t[t_i], sin_t[t_i]])
        rho0 = r_i * res - R
        accepted = False
        cand = ~assigned & (np.abs(Q @ n - rho0) <= 1.5 * tol) & ((np.abs(normals @ n) > cos_tol) | ~flat)
        if cand.sum() >= min_votes:
            n, rho0 = _tls(Q[cand])
            cand = ~assigned & (np.abs(Q @ n - rho0) <= tol) & ((np.abs(normals @ n) > cos_tol) | ~flat)
            idx = np.flatnonzero(cand)
            u = np.array([-n[1], n[0]])
            s = Q[idx] @ u
            order = np.argsort(s)
            idx, s = idx[order], s[order]
            for run in np.split(np.arange(len(idx)), np.flatnonzero(np.diff(s) > max_gap) + 1):
                if len(run) < 3:
                    continue
                length = s[run[-1]] - s[run[0]]
                if length >= min_len and len(run) >= min_fill * length / res:
                    pts = Q[idx[run]]
                    n2, rho2 = _tls(pts)
                    u2 = np.array([-n2[1], n2[0]])
                    s2 = pts @ u2
                    a, b = n2 * rho2 + u2 * s2.min(), n2 * rho2 + u2 * s2.max()
                    labels[idx[run]] = len(segs)
                    segs.append([a[0] + c0[0], a[1] + c0[1], b[0] + c0[0], b[1] + c0[1]])
                    assigned[idx[run]] = True
                    vp = voter_pos[idx[run]]
                    np.subtract.at(acc, vote_idx[vp[vp >= 0]].ravel(), 1)
                    accepted = True
        if not accepted:  # keine tragfaehige Gerade an dieser Stelle -> Umgebung des Maximums sperren
            for dt in (-2, -1, 0, 1, 2):
                tt = (t_i + dt) % n_th
                acc[tt * n_rho + max(r_i - 1, 0): tt * n_rho + min(r_i + 2, n_rho)] = 0

    if not segs:
        return empty
    segs = np.array(segs)
    segs, labels = merge_segments(segs, labels, gap_tol=merge_gap, is_free=is_free, res=res)
    lengths = np.hypot(segs[:, 2] - segs[:, 0], segs[:, 3] - segs[:, 1])
    is_wall = lengths >= wall_len
    axis, share = dominant_axis(segs[is_wall] if is_wall.any() else segs)
    doors = find_doors(segs[is_wall], is_free, res) if is_free is not None and is_wall.any() else np.empty((0, 4))
    return Floorplan(segs, labels, lengths, is_wall, axis, share, doors)


def _line_of(seg):
    a, b = seg[:2], seg[2:]
    u = (b - a) / max(np.hypot(*(b - a)), 1e-9)
    n = np.array([-u[1], u[0]])
    return u, n, float(a @ n)


def merge_segments(segs, labels, ang_tol=np.radians(4), off_tol=0.08, gap_tol=0.3, is_free=None, res=0.05,
                   bridge_unknown=0.8):
    """Segmente auf derselben Geraden zusammenfuegen. Luecken bis gap_tol immer; mit is_free auch
    Luecken bis bridge_unknown, wenn dort nichts als frei beobachtet wurde (nur nicht gesehen)."""
    S = np.array(segs, float)
    M = len(S)
    alive = np.ones(M, bool)
    remap = np.arange(M)
    cos_tol = np.cos(ang_tol)
    max_gap = max(gap_tol, bridge_unknown) if is_free is not None else gap_tol
    for i in np.argsort(-np.hypot(S[:, 2] - S[:, 0], S[:, 3] - S[:, 1])):  # lange zuerst
        while alive[i]:
            u, n, rho = _line_of(S[i])
            si = np.sort([S[i, :2] @ u, S[i, 2:] @ u])
            d = S[:, 2:] - S[:, :2]
            par = np.abs(d @ u) >= cos_tol * np.hypot(d[:, 0], d[:, 1])
            off = np.maximum(np.abs(S[:, :2] @ n - rho), np.abs(S[:, 2:] @ n - rho))
            sa, sb = S[:, :2] @ u, S[:, 2:] @ u
            sj0, sj1 = np.minimum(sa, sb), np.maximum(sa, sb)
            gap = np.maximum(sj0 - si[1], si[0] - sj1)
            cand = alive & par & (off <= off_tol) & (gap <= max_gap)
            cand[i] = False
            merged = False
            for j in np.flatnonzero(cand)[np.argsort(gap[cand])]:
                ok = gap[j] <= gap_tol
                if not ok:  # groessere Luecke nur schliessen, wenn dort nichts als frei beobachtet wurde
                    g0, g1 = (si[1], sj0[j]) if sj0[j] > si[1] else (sj1[j], si[0])
                    ss = np.arange(g0 + res, g1, res)
                    ok = len(ss) > 0 and np.mean(is_free(n * rho + ss[:, None] * u)) < 0.2
                if ok:
                    # gemeinsame Gerade: laengengewichtet aus allen vier Endpunkten
                    pts = np.vstack([S[i, :2], S[i, 2:], S[j, :2], S[j, 2:]])
                    wts = np.r_[[si[1] - si[0]] * 2, [sj1[j] - sj0[j]] * 2] + 1e-6
                    c = (pts * wts[:, None]).sum(0) / wts.sum()
                    dd = pts - c
                    _, vecs = np.linalg.eigh((dd * wts[:, None]).T @ dd)
                    u2 = vecs[:, 1] if vecs[:, 1] @ u >= 0 else -vecs[:, 1]
                    s_all = dd @ u2
                    S[i] = np.r_[c + u2 * s_all.min(), c + u2 * s_all.max()]
                    alive[j] = False
                    remap[remap == j] = i
                    merged = True
                    break
            if not merged:
                break
    keep = np.flatnonzero(alive)
    new_index = np.full(M, -1)
    new_index[keep] = np.arange(len(keep))
    lab = labels.copy()
    m = lab >= 0
    lab[m] = new_index[remap[lab[m]]]
    return S[keep], lab


def dominant_axis(segs):
    """Hauptrichtung (Grad, 0..90) und Anteil der Laenge, der daran ausgerichtet ist."""
    if len(segs) == 0:
        return 0.0, 0.0
    d = segs[:, 2:] - segs[:, :2]
    L = np.hypot(d[:, 0], d[:, 1])
    ang = np.arctan2(d[:, 1], d[:, 0])
    # robuster als der Mittelwert: staerkste Richtung im Histogramm (modulo 90 Grad), dann verfeinern
    a90 = np.degrees(ang) % 90.0
    hist, edges = np.histogram(a90, bins=90, range=(0, 90), weights=L)
    peak = edges[np.argmax(hist)] + 0.5
    diff = (a90 - peak + 45.0) % 90.0 - 45.0
    near = np.abs(diff) < 4.0
    axis = (peak + np.sum(diff[near] * L[near]) / max(L[near].sum(), 1e-9)) % 90.0
    diff = (a90 - axis + 45.0) % 90.0 - 45.0
    return float(axis), float(L[np.abs(diff) < 3.0].sum() / max(L.sum(), 1e-9))


def find_doors(walls, is_free, res=0.05, min_w=0.6, max_w=1.4):
    """Durchgaenge: Luecke zwischen zwei Wandstuecken auf derselben Geraden, die als frei beobachtet ist."""
    doors = []
    for i in range(len(walls)):
        u, n, rho = _line_of(walls[i])
        si = np.sort([walls[i][:2] @ u, walls[i][2:] @ u])
        for j in range(i + 1, len(walls)):
            uj, _, _ = _line_of(walls[j])
            ends = np.array([walls[j][:2], walls[j][2:]])
            if abs(u @ uj) < np.cos(np.radians(5)) or np.abs(ends @ n - rho).max() > 0.12:
                continue
            sj = np.sort(ends @ u)
            g0, g1 = (si[1], sj[0]) if sj[0] > si[1] else (sj[1], si[0])
            if not (min_w <= g1 - g0 <= max_w):
                continue
            ss = np.arange(g0 + res, g1 - res / 2, res)
            if len(ss) and np.mean(is_free(n * rho + ss[:, None] * u)) > 0.8:
                doors.append(np.r_[n * rho + g0 * u, n * rho + g1 * u])
    return np.array(doors) if doors else np.empty((0, 4))


def snap_to_axes(fp, tol_deg=4.0):
    """Segmente nahe der Hauptachsen exakt daran ausrichten (Drehung um den Mittelpunkt)."""
    segs = fp.segments.copy()
    for k, s in enumerate(segs):
        d = s[2:] - s[:2]
        ang = np.degrees(np.arctan2(d[1], d[0]))
        diff = (ang - fp.axis_deg + 45.0) % 90.0 - 45.0
        if abs(diff) <= tol_deg:
            c, h = (s[:2] + s[2:]) / 2, np.hypot(*d) / 2
            a = np.radians(ang - diff)
            v = np.array([np.cos(a), np.sin(a)]) * h
            segs[k] = np.r_[c - v, c + v]
    return segs


# --- Zeichnen ---------------------------------------------------------------------
def draw_free(ax, grid, free_below=-0.5, rotate_deg=0.0):
    """Als frei beobachtete Zellen einer Belegungskarte (grid.L, grid.res, grid.off) als Bild zeichnen."""
    from matplotlib.colors import to_rgba
    from matplotlib.transforms import Affine2D

    mask = grid.L < free_below
    ii, jj = np.nonzero(mask)
    if len(ii) == 0:
        return
    i0, i1, j0, j1 = ii.min(), ii.max() + 1, jj.min(), jj.max() + 1
    img = np.zeros((j1 - j0, i1 - i0, 4))
    img[mask[i0:i1, j0:j1].T] = to_rgba(C_FREE)
    ext = [(i0 - grid.off) * grid.res, (i1 - grid.off) * grid.res, (j0 - grid.off) * grid.res, (j1 - grid.off) * grid.res]
    lim = ax.get_xlim(), ax.get_ylim()
    im = ax.imshow(img, origin="lower", extent=ext, interpolation="nearest", zorder=1)
    if rotate_deg:
        im.set_transform(Affine2D().rotate_deg(rotate_deg) + ax.transData)
    ax.set_xlim(lim[0])
    ax.set_ylim(lim[1])


def draw_floorplan(ax, points, fp, grid=None, segments=None, show_other=True, lw=2.6, legend=True, other_size=5,
                   rotate_deg=0.0):
    """Zeichnet Freiraum, Einrichtung, kurze Kanten und Waende in getrennten Farben. Gibt Legenden-Handles zurueck.
    grid: Belegungskarte fuer den Freiraum (optional). rotate_deg dreht nur das Freiraum-Bild mit
    (Punkte und Segmente muessen schon gedreht uebergeben werden)."""
    from matplotlib.collections import LineCollection
    from matplotlib.lines import Line2D

    segs = fp.segments if segments is None else segments
    if grid is not None:
        draw_free(ax, grid, rotate_deg=rotate_deg)
    other = fp.labels < 0
    if show_other and other.any():
        ax.scatter(points[other, 0], points[other, 1], s=other_size, c=C_OTHER, marker="s", linewidths=0, zorder=2,
                   rasterized=True)
    if len(segs):
        short = segs[~fp.is_wall]
        walls = segs[fp.is_wall]
        ax.add_collection(LineCollection(short.reshape(-1, 2, 2), colors=C_EDGE, linewidths=lw * 0.6, zorder=3,
                                         capstyle="round"))
        ax.add_collection(LineCollection(walls.reshape(-1, 2, 2), colors=C_WALL, linewidths=lw, zorder=4,
                                         capstyle="round"))
    if len(fp.doors):
        ax.add_collection(LineCollection(fp.doors.reshape(-1, 2, 2), colors=C_DOOR, linewidths=lw, zorder=5,
                                         linestyles=(0, (1, 1.5))))
    handles = [Line2D([], [], color=C_WALL, lw=lw, label=f"Wand (gerade, >= {WALL_LEN:g} m)"),
               Line2D([], [], color=C_EDGE, lw=lw * 0.6, label="kurze gerade Kante"),
               Line2D([], [], ls="", marker="s", color=C_OTHER, label="Einrichtung / Sonstiges")]
    if len(fp.doors):
        handles.append(Line2D([], [], color=C_DOOR, lw=lw, ls=(0, (1, 1.5)), label="Durchgang"))
    if grid is not None:
        handles.append(Line2D([], [], ls="", marker="s", color="#37474f", label="abgesucht / frei"))
    if legend:
        ax.legend(handles=handles, loc="upper right", framealpha=0.7, fontsize=9)
    return handles


class WallOverlay:
    """Waende ueber eine laufende Kartenanzeige legen. Die Erkennung laeuft in einem Hintergrund-Thread,
    damit die Animation nicht stockt; update() uebernimmt das jeweils letzte fertige Ergebnis."""

    def __init__(self, ax, period=1.0, lw=2.4, min_points=40):
        import threading

        from matplotlib.collections import LineCollection

        self._threading = threading
        self.period, self.min_points = period, min_points
        self.edges = LineCollection([], colors=C_EDGE, linewidths=lw * 0.6, zorder=7, capstyle="round")
        self.walls = LineCollection([], colors=C_WALL, linewidths=lw, zorder=8, capstyle="round")
        ax.add_collection(self.edges)
        ax.add_collection(self.walls)
        self.fp = None
        self._result = None
        self._thread = None
        self._last = -1e9

    def _apply(self, fp):
        self.fp = fp
        self.walls.set_segments(fp.segments[fp.is_wall].reshape(-1, 2, 2))
        self.edges.set_segments(fp.segments[~fp.is_wall].reshape(-1, 2, 2))

    def update(self, points, now, sync=False, force=False):
        """points: aktuelle Kartenpunkte (N, 2); now: Uhr der Anzeige in s.
        sync=True rechnet sofort (fuer Bildexport), force=True ignoriert den Mindestabstand."""
        if self._result is not None:
            self._apply(self._result)
            self._result = None
        if len(points) < self.min_points:
            return
        if not force and 0 <= now - self._last < self.period:
            return
        if sync:
            self._last = now
            self._apply(extract_walls(points))
        elif self._thread is None or not self._thread.is_alive():
            self._last = now
            pts = np.array(points, float)

            def work():
                self._result = extract_walls(pts)

            self._thread = self._threading.Thread(target=work, daemon=True)
            self._thread.start()

    def clear(self):
        self._result, self.fp, self._last = None, None, -1e9
        self.walls.set_segments([])
        self.edges.set_segments([])

    def handles(self):
        from matplotlib.lines import Line2D

        return [Line2D([], [], color=C_WALL, lw=2.4, label=f"Wand (>= {WALL_LEN:g} m gerade)"),
                Line2D([], [], color=C_EDGE, lw=1.4, label="kurze gerade Kante")]


def to_svg(fp, path, segments=None, scale=40.0, margin=0.5):
    """Waende und kurze Kanten als SVG (Meter -> scale Pixel)."""
    segs = fp.segments if segments is None else segments
    if len(segs) == 0:
        return
    xs, ys = segs[:, [0, 2]], segs[:, [1, 3]]
    x0, x1, y0, y1 = xs.min() - margin, xs.max() + margin, ys.min() - margin, ys.max() + margin
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {(x1 - x0) * scale:.0f} {(y1 - y0) * scale:.0f}" '
           f'style="background:#0b0f12">']
    for group, color, width in ((~fp.is_wall, C_EDGE, 2), (fp.is_wall, C_WALL, 4)):
        for s in segs[group]:
            out.append(f'<line x1="{(s[0] - x0) * scale:.1f}" y1="{(y1 - s[1]) * scale:.1f}" '
                       f'x2="{(s[2] - x0) * scale:.1f}" y2="{(y1 - s[3]) * scale:.1f}" '
                       f'stroke="{color}" stroke-width="{width}" stroke-linecap="round"/>')
    out.append("</svg>")
    with open(path, "w") as f:
        f.write("\n".join(out))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture", nargs="?", help="CSV aus rplidar_capture.py (Standard: neueste)")
    ap.add_argument("--align", action="store_true", help="Grundriss so drehen, dass die Hauptachsen waagerecht/senkrecht liegen")
    ap.add_argument("--snap", action="store_true", help="Waende nahe der Hauptachsen exakt daran ausrichten")
    args = ap.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    import fleetmap as F
    from rplidar_capture import capture_base, latest_capture

    path = args.capture or latest_capture()
    print(f"Aufnahme: {path} - kartiere ...")
    fm, poses = F.map_capture(path)
    grid = fm.grid
    occ = grid.occupied_points()
    fp = extract_walls(occ, res=grid.res, is_free=grid.is_free)
    segs = snap_to_axes(fp) if args.snap else fp.segments
    P = np.array([p[1:3] for p in poses])

    rot_deg = -fp.axis_deg if args.align else 0.0
    if args.align:  # nur die Darstellung drehen
        a = np.radians(rot_deg)
        Rm = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        occ_d, P = occ @ Rm.T, P @ Rm.T
        segs = np.c_[segs[:, :2] @ Rm.T, segs[:, 2:] @ Rm.T]
        doors = np.c_[fp.doors[:, :2] @ Rm.T, fp.doors[:, 2:] @ Rm.T] if len(fp.doors) else fp.doors
        fp_d = Floorplan(segs, fp.labels, fp.lengths, fp.is_wall, 0.0, fp.axis_share, doors)
    else:
        occ_d, fp_d = occ, fp

    plt.style.use("dark_background")
    lo, hi = np.percentile(occ_d, 0.3, axis=0) - 1, np.percentile(occ_d, 99.7, axis=0) + 1
    w, h = hi - lo
    fig, ax = plt.subplots(figsize=(12, 12 * h / w) if h > w else (12 * w / h, 12))
    ax.set_aspect("equal")
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    handles = draw_floorplan(ax, occ_d, fp_d, grid=grid, segments=segs, legend=False, rotate_deg=rot_deg)
    from matplotlib.lines import Line2D
    ax.plot(P[:, 0], P[:, 1], "-", color=AGENT_COLORS[0], lw=1.2, alpha=0.9, zorder=6)
    ax.plot(*P[0], "o", color="white", ms=8, zorder=7)
    handles += [Line2D([], [], color=AGENT_COLORS[0], lw=1.5, label="Pfad des Lidars"),
                Line2D([], [], ls="", marker="o", color="white", label="Start")]
    ax.legend(handles=handles, loc="upper right", framealpha=0.7, fontsize=9)
    ax.set_aspect("equal")
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.grid(alpha=0.1)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    n_w = int(fp.is_wall.sum())
    n_d = len(fp.doors)
    ax.set_title(f"{os.path.basename(path)}: {n_w} Waende, {fp.wall_length:.0f} m Wandlaenge, "
                 f"{n_d} {'Durchgang' if n_d == 1 else 'Durchgaenge'}, Hauptrichtung {fp.axis_deg:.1f} Grad "
                 f"({fp.axis_share * 100:.0f} % der Waende daran ausgerichtet)", fontsize=10)
    fig.tight_layout()
    base = capture_base(path)
    fig.savefig(base + "_floorplan.png", dpi=90)
    to_svg(fp, base + "_floorplan.svg", segments=snap_to_axes(fp) if args.snap else None)
    with open(base + "_floorplan.json", "w") as f:
        json.dump({"axis_deg": fp.axis_deg, "axis_share": fp.axis_share,
                   "segments": [{"x1": round(float(s[0]), 3), "y1": round(float(s[1]), 3),
                                 "x2": round(float(s[2]), 3), "y2": round(float(s[3]), 3),
                                 "length_m": round(float(L), 3), "wall": bool(wl)}
                                for s, L, wl in zip(fp.segments, fp.lengths, fp.is_wall)],
                   "doors": [[round(float(v), 3) for v in d] for d in fp.doors]}, f, indent=1)
    print(f"{n_w} Waende ({fp.wall_length:.1f} m), {int((~fp.is_wall).sum())} kurze Kanten, "
          f"{n_d} {'Durchgang' if n_d == 1 else 'Durchgaenge'}")
    print(f"Hauptrichtung {fp.axis_deg:.1f} Grad, {fp.axis_share * 100:.0f} % der Wandlaenge daran ausgerichtet")
    print(f"Grafik: {base}_floorplan.png\nVektor: {base}_floorplan.svg\nDaten:  {base}_floorplan.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
