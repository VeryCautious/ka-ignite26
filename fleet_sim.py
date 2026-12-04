#!/usr/bin/env python3
"""Simuliert mehrere Einsatzkraefte aus vorhandenen Aufnahmen und testet die gemeinsame Karte.

Szenario (Standard):
  A  Laufaufnahme komplett; bei 5-7 s simuliertes Hinknien (Lidar auf 60 cm, 25 Grad gekippt)
  B  zweite Haelfte derselben Laufaufnahme, gleichzeitig gestartet -> steht ~7 m entfernt,
     anders gedreht; wahre Position bekannt (gleiche Daten wie A spaeter)
  C  Aufnahme vom Tisch, Lage im Raum unbekannt, kommt nach 3 s dazu

Laeuft je einmal mit und ohne Schutzmechanismen und vergleicht die Karten.

    python3 fleet_sim.py
    python3 fleet_sim.py --no-kneel
"""
import argparse
import sys
import time

import numpy as np
from scipy import ndimage

import fleetmap as F
import floorplan as FP
from rplidar_capture import iter_revolutions, load_capture
from rplidar_odometry import polar_to_xy, run_odometry

WALK = "captures/scan_20261204_211110.csv"
TABLE = "captures/scan_20261204_210651.csv"
MIN_R, MAX_R = 0.5, 12.0


def kneel(ang, dist_m, height=0.6, tilt_deg=25.0, lean_dir_deg=180.0):
    """Realistische Verfaelschung: gekippte Messebene trifft den Boden.
    dist_m == 0 (kein Echo) wird als 'unendlich weit' behandelt."""
    e = np.radians(tilt_deg) * np.cos(np.radians(ang - lean_dir_deg))  # Strahl-Neigung nach unten
    d = np.where(dist_m > 0, dist_m / np.cos(e), np.inf)
    floor = np.where(e > np.radians(1), height / np.sin(np.maximum(e, 1e-6)), np.inf)
    out = np.minimum(d, floor)
    return np.where(np.isfinite(out), out, 0.0)


def build_events(agents_cfg, kneel_on):
    """-> sortierte Liste (sim_t, name, rev, t_pts, pts)"""
    events = []
    for name, path, skip_s, enter_s in agents_cfg:
        data = load_capture(path)
        t0 = data["t"][0]
        for rev, t, ang, dist_mm, _q in iter_revolutions(data, with_no_echo=True):
            if t[-1] - t0 < skip_s:
                continue
            shift = enter_s - skip_s - t0
            st = t + shift
            d = dist_mm / 1000.0
            if kneel_on and name == "A" and 5.0 <= st[-1] <= 7.0:
                d = kneel(ang, d)
            keep = (d >= MIN_R) & (d <= MAX_R)
            if keep.sum() < 30:
                continue
            events.append((st[-1], name, rev, st[keep], polar_to_xy(ang[keep], d[keep])))
    events.sort(key=lambda e: e[0])
    return events


def run(events, robust):
    fm = F.FleetMap(robust=robust)
    revs = {n: [] for n in {e[1] for e in events}}
    t0 = time.perf_counter()
    for st, name, rev, t_pts, pts in events:
        fm.process(name, t_pts, pts)
        revs[name].append(rev)
    return fm, revs, time.perf_counter() - t0


def reference_poses():
    """Saubere Einzel-Odometrie der Laufaufnahme als Referenz: rev -> (x, y, theta)."""
    out, _, _ = run_odometry(WALK, verbose=False)
    return {o[1]: (o[2], o[3], -np.radians(o[4])) for o in out}


def errors(fm, revs, ref, name):
    a = fm.agents[name]
    e_pos, e_ang = [], []
    for (t, state, x, y, th, *_), rev in zip(a.log, revs[name]):
        if np.isfinite(x) and rev in ref:
            r = ref[rev]
            e_pos.append(np.hypot(x - r[0], y - r[1]))
            e_ang.append(abs(np.degrees(F.wrap(th - r[2]))))
    return np.array(e_pos), np.array(e_ang)


def occ_mask(fm):
    return fm.grid.L > F.L_OCC


def compare_maps(base, other, tol_cells=2):
    """Geisterwaende (neu belegt, in der Basis nicht in der Naehe) und verlorene Waende."""
    st = ndimage.generate_binary_structure(2, 1)
    base_d = ndimage.binary_dilation(base, st, iterations=tol_cells)
    other_d = ndimage.binary_dilation(other, st, iterations=tol_cells)
    ghost = other & ~base_d
    lost = base & ~other_d
    return int(ghost.sum()), int(lost.sum()), int(base.sum())


def plot(results, png, kneel_on):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.style.use("dark_background")
    colors = dict(zip("ABC", FP.AGENT_COLORS))
    fig, axs = plt.subplots(1, len(results), figsize=(9 * len(results), 9))
    axs = np.atleast_1d(axs)
    # gemeinsamer Ausschnitt
    occ_all = np.vstack([fm.grid.occupied_points() for _, fm, _ in results])
    lo, hi = np.percentile(occ_all, 0.5, axis=0) - 1, np.percentile(occ_all, 99.5, axis=0) + 1
    for ax, (title, fm, extra) in zip(axs, results):
        g = fm.grid
        occ = g.occupied_points()
        fp = FP.extract_walls(occ, res=g.res, is_free=g.is_free)
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        handles = FP.draw_floorplan(ax, occ, fp, grid=g, legend=False)
        for name, a in sorted(fm.agents.items()):
            L = np.array([(l[0], l[2], l[3]) for l in a.log], dtype=float)
            ok = np.isfinite(L[:, 1])
            handles += ax.plot(L[ok, 1], L[ok, 2], "-", color=colors.get(name, "w"), lw=1.8, zorder=8,
                               label=f"Einsatzkraft {name}")
            bad = np.array([l[1] != "VERFOLGT" for l in a.log]) & ok
            ax.scatter(L[bad, 1], L[bad, 2], s=25, facecolors="none", edgecolors="red", zorder=9)
            if ok.any():
                k = np.flatnonzero(ok)[0]
                ax.plot(L[k, 1], L[k, 2], "o", color=colors.get(name, "w"), ms=9, mec="white", zorder=10)
        ax.set_aspect("equal")
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.grid(alpha=0.12)
        ax.set_title(f"{title}\n{extra} | {int(fp.is_wall.sum())} Waende, {fp.wall_length:.0f} m", fontsize=11)
        ax.legend(handles=handles, loc="upper right", fontsize=8, framealpha=0.7)
    fig.text(0.5, 0.01, "Kreis = Einstieg, rote Ringe = Scan verworfen/unsicher"
             + (" | A kniet bei 5-7 s" if kneel_on else ""), ha="center", fontsize=10)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(png, dpi=80)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-kneel", action="store_true")
    ap.add_argument("--png", default="captures/fleet_sim.png")
    args = ap.parse_args()
    kneel_on = not args.no_kneel

    cfg = [("A", WALK, 0.0, 0.0), ("B", WALK, 11.5, 0.3), ("C", TABLE, 0.0, 3.0)]
    print("Referenz-Odometrie ...")
    ref = reference_poses()
    print("Baseline (mit Schutz, ohne Hinknien) ...")
    base_fm, _, _ = run(build_events(cfg, False), robust=True)
    ev = build_events(cfg, kneel_on)

    results = []
    for robust in (True, False):
        label = "MIT Schutzmechanismen" if robust else "OHNE Schutzmechanismen"
        fm, revs, dt = run(ev, robust)
        ghost, lost, n_base = compare_maps(occ_mask(base_fm), occ_mask(fm))
        print(f"\n=== {label} ({dt:.1f} s Rechenzeit fuer {len(ev)} Scans, {dt / len(ev) * 1000:.0f} ms/Scan) ===")
        for t, txt in fm.events:
            print(f"  {t:5.1f} s  {txt}")
        for name in ("A", "B"):
            ep, ea = errors(fm, revs, ref, name)
            if len(ep):
                print(f"  {name}: Positionsfehler gegen Referenz median {np.median(ep) * 100:4.1f} cm, "
                      f"95 % {np.percentile(ep, 95) * 100:5.1f} cm, max {ep.max() * 100:5.1f} cm | "
                      f"Richtung median {np.median(ea):.1f} Grad")
        c = fm.agents.get("C")
        if c is not None:
            P = np.array([(l[2], l[3]) for l in c.log if np.isfinite(l[2])])
            if len(P):
                print(f"  C: Position ({P[:, 0].mean():.2f}, {P[:, 1].mean():.2f}) m, "
                      f"Streuung {P.std(0).max() * 100:.1f} cm (steht still)")
        print(f"  Karte gegen Baseline: {ghost} Geister-Zellen, {lost} verlorene Wand-Zellen (Baseline {n_base})")
        results.append((label, fm, f"Geisterwaende {ghost} Zellen, verlorene Waende {lost} Zellen"))
    plot(results, args.png, kneel_on)
    print(f"\nGrafik: {args.png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
