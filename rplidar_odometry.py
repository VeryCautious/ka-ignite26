#!/usr/bin/env python3
"""Lidar-Odometrie: schaetzt aus einer Aufnahme (rplidar_capture.py) den Laufpfad des Lidars.

Verfahren (Scan-zu-Karte):
  1. je Umdrehung: Nahbereich filtern (eigener Koerper), Bewegungsverzerrung korrigieren
     (Deskew mit der zuletzt geschaetzten Geschwindigkeit), auf --voxel ausduennen
  2. ICP Punkt-zu-Linie gegen eine lokale Karte aus den letzten Schluessel-Scans,
     Startwert aus konstanter Geschwindigkeit, Huber-Gewichte gegen Ausreisser
  3. nach --kf-dist m oder --kf-rot Grad Bewegung wird der Scan Schluessel-Scan der Karte

Aufruf:
    python3 rplidar_odometry.py                       # neueste Aufnahme in captures/
    python3 rplidar_odometry.py captures/scan_X.csv --no-deskew

Ausgabe neben der Aufnahme:
    scan_X_trajectory.csv   t, rev, x_m, y_m, heading_deg, inlier_ratio, rms_m, ok
    scan_X_odometry.png     Karte + Pfad + Qualitaet

Koordinaten: Startpose = Ursprung, x nach rechts, y nach vorne (Sensor-0-Grad beim Start),
heading = Drehung der Sensor-0-Grad-Richtung, positiv im Uhrzeigersinn (wie die Lidar-Winkel).
"""
import argparse
import csv
import os
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

from rplidar_capture import capture_base, iter_revolutions, latest_capture, load_capture


# --- Geometrie-Helfer ----------------------------------------------------------
def rot(theta):
    """2D-Rotationsmatrix fuer theta (rad, mathematisch positiv = gegen den Uhrzeigersinn)."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


def polar_to_xy(angle_deg, dist_m):
    th = np.radians(angle_deg)  # Lidar: 0 Grad = vorne (+y), im Uhrzeigersinn
    return np.c_[dist_m * np.sin(th), dist_m * np.cos(th)]


def voxel_down(p, size):
    """Mittelwert je Voxel."""
    if len(p) == 0:
        return p
    keys = np.floor(p / size).astype(np.int64)
    _, inv, cnt = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    out = np.zeros((len(cnt), 2))
    np.add.at(out, inv, p)
    return out / cnt[:, None]


def estimate_normals(p, tree, k=8, radius=0.3):
    """Normale + Flachheit je Punkt per PCA ueber die k naechsten Nachbarn."""
    k = min(k, len(p))
    d, idx = tree.query(p, k=k)
    nb = p[idx]                                           # (M, k, 2)
    valid = d <= radius
    w = valid[..., None].astype(float)
    n_valid = np.maximum(valid.sum(1), 1)[:, None]
    mean = (nb * w).sum(1) / n_valid
    c = (nb - mean[:, None, :]) * w
    cov = np.einsum("mki,mkj->mij", c, c) / n_valid[..., None]
    evals, evecs = np.linalg.eigh(cov)                    # aufsteigend
    normals = evecs[:, :, 0]
    flat = (evals[:, 0] < 0.1 * np.maximum(evals[:, 1], 1e-12)) & (valid.sum(1) >= 4)
    return normals, flat


# --- Lokale Karte --------------------------------------------------------------
class LocalMap:
    def __init__(self, voxel, max_keyframes):
        self.voxel = voxel
        self.max_kf = max_keyframes
        self.keyframes = []  # Punktwolken in Weltkoordinaten
        self.points = np.empty((0, 2))

    def add(self, world_pts):
        self.keyframes.append(world_pts)
        self.keyframes = self.keyframes[-self.max_kf:]
        self.points = voxel_down(np.vstack(self.keyframes), self.voxel)
        self.tree = cKDTree(self.points)
        self.normals, self.flat = estimate_normals(self.points, self.tree)


# --- ICP Punkt-zu-Linie --------------------------------------------------------
def icp(src, lmap, pose, max_dists=(0.6, 0.3, 0.15), iters_per_stage=10, huber=0.05, prior=0.0):
    """Richtet src (Sensorkoordinaten) an der Karte aus. pose = (x, y, theta) als Startwert.

    prior > 0: der Startwert zaehlt als schwache Messung mit (prior x Anzahl Zuordnungen) Gewicht.
    Wo die Karte nichts festlegt (z.B. laengs eines glatten Flurs), bleibt die Pose dann beim
    Startwert statt beliebig zu gleiten; wo sie festlegt, wirkt die Vorgabe kaum.

    Gibt (pose, inlier_ratio, rms) zurueck.
    """
    x, y, th = pose
    x0, y0, th0 = pose
    inl = np.zeros(len(src), bool)
    res = np.zeros(0)
    for max_d in max_dists:
        for _ in range(iters_per_stage):
            t = np.array([x, y])
            pw = src @ rot(th).T + t
            d, j = lmap.tree.query(pw, distance_upper_bound=max_d)
            inl = np.isfinite(d)
            if inl.sum() < 20:
                return (x, y, th), inl.mean(), np.inf
            p, q = pw[inl], lmap.points[j[inl]]
            n, flat = lmap.normals[j[inl]], lmap.flat[j[inl]]
            lever = p - t  # Drehung um die aktuelle Sensorposition -> gut konditioniert
            # flache Stellen: Abstand zur Linie; Ecken/Einzelpunkte: Punkt-zu-Punkt (2 Zeilen)
            rows_n = np.vstack([n[flat],
                                np.tile([1.0, 0.0], (np.sum(~flat), 1)),
                                np.tile([0.0, 1.0], (np.sum(~flat), 1))])
            rows_p = np.vstack([p[flat], p[~flat], p[~flat]])
            rows_q = np.vstack([q[flat], q[~flat], q[~flat]])
            rows_l = np.vstack([lever[flat], lever[~flat], lever[~flat]])
            r = np.einsum("ij,ij->i", rows_n, rows_p - rows_q)
            J = np.c_[rows_n, rows_n[:, 0] * -rows_l[:, 1] + rows_n[:, 1] * rows_l[:, 0]]
            w = np.where(np.abs(r) <= huber, 1.0, huber / np.maximum(np.abs(r), 1e-12))
            H = J.T @ (J * w[:, None])
            g = J.T @ (w * r)
            if prior > 0:
                lam = prior * w.sum()
                H[0, 0] += lam
                H[1, 1] += lam
                H[2, 2] += lam  # 1 rad zaehlt wie 1 m; gegen die Hebelarme der Punkte ist das sehr schwach
                g += lam * np.array([x - x0, y - y0, th - th0])
            try:
                delta = -np.linalg.solve(H + 1e-9 * np.eye(3), g)
            except np.linalg.LinAlgError:
                return (x, y, th), inl.mean(), np.inf
            x, y, th = x + delta[0], y + delta[1], th + delta[2]
            res = r
            if np.abs(delta[:2]).max() < 1e-4 and abs(delta[2]) < 1e-4:
                break
    rms = float(np.sqrt(np.mean(res ** 2))) if len(res) else np.inf
    return (x, y, th), float(inl.mean()), rms


# --- Hauptschleife -------------------------------------------------------------
def run_odometry(path, min_range=0.5, max_range=12.0, voxel=0.05, deskew=True,
                 kf_dist=0.25, kf_rot=10.0, max_keyframes=30, verbose=True):
    revs = [r for r in iter_revolutions(load_capture(path)) if len(r[1]) > 50]
    if not revs:
        raise SystemExit("Keine verwertbaren Umdrehungen in der Aufnahme")

    lmap = LocalMap(voxel, max_keyframes)
    poses, out = [], []
    scans = []                 # bewegungskorrigierte Punkte je Umdrehung (Sensorrahmen am Umdrehungsende)
    vel = np.zeros(3)          # (vx, vy) im Sensorrahmen [m/s], omega [rad/s]
    t_prev = None
    kf_pose = None
    t0 = time.perf_counter()

    for k, (rev, t, ang, dist_mm, _q) in enumerate(revs):
        d = dist_mm / 1000.0
        keep = (d >= min_range) & (d <= max_range)
        pts = polar_to_xy(ang[keep], d[keep])
        t_end = float(t[-1])
        if deskew and t_prev is not None:
            # Punkt i wurde dt_i vor dem Ende der Umdrehung gemessen -> in den End-Rahmen umrechnen
            dt_i = t[keep] - t_end                                         # <= 0
            a = vel[2] * dt_i
            c, s = np.cos(a), np.sin(a)
            pts = np.c_[c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]] + np.outer(dt_i, vel[:2])
        src = voxel_down(pts, voxel)
        scans.append(pts)

        if k == 0:
            pose = (0.0, 0.0, 0.0)
            inl, rms, ok = 1.0, 0.0, True
            lmap.add(src)
            kf_pose = pose
        else:
            dt = t_end - t_prev
            x, y, th = poses[-1]
            # Vorhersage: konstante Geschwindigkeit
            dp = rot(th) @ (vel[:2] * dt)
            guess = (x + dp[0], y + dp[1], th + vel[2] * dt)
            pose, inl, rms = icp(src, lmap, guess)
            ok = inl > 0.3 and rms < 0.08
            if not ok:  # Abgleich unsicher -> Vorhersage behalten
                pose = guess
            # Geschwindigkeit (Sensorrahmen) aus dem Schritt
            step = rot(th).T @ (np.array(pose[:2]) - np.array([x, y]))
            new_vel = np.r_[step / dt, (pose[2] - th) / dt]
            vel = 0.5 * vel + 0.5 * new_vel if ok else vel
            # Schluessel-Scan?
            moved = np.hypot(pose[0] - kf_pose[0], pose[1] - kf_pose[1])
            turned = abs(np.degrees(pose[2] - kf_pose[2]))
            if ok and (moved > kf_dist or turned > kf_rot):
                lmap.add(src @ rot(pose[2]).T + np.array(pose[:2]))
                kf_pose = pose

        poses.append(pose)
        t_prev = t_end
        # heading wie Lidar-Winkel: im Uhrzeigersinn positiv -> Vorzeichen umdrehen
        out.append((t_end, rev, pose[0], pose[1], -np.degrees(pose[2]), inl, rms, ok))
        if verbose and (k % 25 == 0 or k == len(revs) - 1):
            print(f"\r  Umdrehung {k + 1:5d}/{len(revs)}  x={pose[0]:6.2f} y={pose[1]:6.2f} "
                  f"heading={-np.degrees(pose[2]):7.1f}  Zuordnung={inl * 100:3.0f}%  Restfehler={rms * 100:4.1f} cm",
                  end="", flush=True)
    if verbose:
        print(f"\n  Rechenzeit: {time.perf_counter() - t0:.1f} s fuer {len(revs)} Umdrehungen")
    return out, scans, voxel


def world_points(out, scans, voxel, every=1):
    """Alle (bewegungskorrigierten) Scans mit ihren geschaetzten Posen in Weltkoordinaten."""
    pts = []
    for (t_end, rev, x, y, hdg, inl, rms, ok), p in list(zip(out, scans))[::every]:
        pts.append(p @ rot(-np.radians(hdg)).T + np.array([x, y]))
    return voxel_down(np.vstack(pts), voxel / 2)


def summarize(out):
    a = np.array([o[:7] for o in out], dtype=float)
    ok = np.array([o[7] for o in out])
    xy = a[:, 2:4]
    seg = np.hypot(*np.diff(xy, axis=0).T)
    dur = a[-1, 0] - a[0, 0]
    turn = np.abs(np.diff(a[:, 4])).sum()
    return {
        "dauer_s": dur,
        "weglaenge_m": seg.sum(),
        "mittl_tempo_m_s": seg.sum() / max(dur, 1e-9),
        "start_ende_abstand_m": float(np.hypot(*(xy[-1] - xy[0]))),
        "max_abstand_vom_start_m": float(np.hypot(*(xy - xy[0]).T).max()),
        "drehung_gesamt_grad": turn,
        "heading_ende_grad": a[-1, 4],
        "unsichere_umdrehungen": int((~ok).sum()),
        "zuordnung_median_pct": float(np.median(a[:, 5]) * 100),
        "restfehler_median_cm": float(np.median(a[np.isfinite(a[:, 6]), 6]) * 100),
    }


def plot(out, scans, voxel, png_path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    a = np.array([o[:7] for o in out], dtype=float)
    ok = np.array([o[7] for o in out])
    t = a[:, 0] - a[0, 0]
    wp = world_points(out, scans, voxel, every=2)

    plt.style.use("dark_background")
    fig = plt.figure(figsize=(16, 9))
    ax = fig.add_axes([0.04, 0.06, 0.55, 0.88])
    ax.scatter(wp[:, 0], wp[:, 1], s=1, c="#9aa0a6", alpha=0.5, linewidths=0)
    sc = ax.scatter(a[:, 2], a[:, 3], s=8, c=t, cmap="plasma", zorder=3)
    if (~ok).any():
        ax.scatter(a[~ok, 2], a[~ok, 3], s=40, facecolors="none", edgecolors="red", zorder=4, label="Abgleich unsicher")
        ax.legend(loc="upper right")
    step = max(1, len(a) // 25)  # Blickrichtung (Sensor-0-Grad) als Pfeil
    h = np.radians(a[::step, 4])
    ax.quiver(a[::step, 2], a[::step, 3], np.sin(h), np.cos(h), color="white", scale=25, width=0.003, zorder=5)
    ax.plot(*a[0, 2:4], "o", color="lime", ms=10, zorder=6, label="Start")
    ax.plot(*a[-1, 2:4], "s", color="red", ms=10, zorder=6, label="Ende")
    ax.legend(loc="upper right")
    ax.set_aspect("equal")
    ax.grid(alpha=0.15)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title, fontsize=10)
    pad = 1.0
    lo = np.minimum(a[:, 2:4].min(0), np.percentile(wp, 1, axis=0)) - pad
    hi = np.maximum(a[:, 2:4].max(0), np.percentile(wp, 99, axis=0)) + pad
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    fig.colorbar(sc, ax=ax, fraction=0.03, pad=0.01, label="Zeit [s]")

    speed = np.r_[0, np.hypot(*np.diff(a[:, 2:4], axis=0).T) / np.maximum(np.diff(t), 1e-6)]
    yaw = np.r_[0, np.diff(a[:, 4]) / np.maximum(np.diff(t), 1e-6)]
    axs = [fig.add_axes([0.66, 0.70 - i * 0.31, 0.32, 0.24]) for i in range(3)]
    axs[0].plot(t, speed, color="#4fc3f7")
    axs[0].set_ylabel("Tempo [m/s]")
    axs[1].plot(t, yaw, color="#ffb74d")
    axs[1].set_ylabel("Drehrate [Grad/s]")
    axs[2].plot(t, a[:, 5] * 100, color="#81c784", label="Zuordnung [%]")
    axs[2].plot(t, np.clip(a[:, 6], 0, 0.2) * 1000, color="#e57373", label="Restfehler [mm]")
    axs[2].legend(fontsize=8, loc="lower left")
    axs[2].set_xlabel("Zeit [s]")
    for x_ in axs:
        x_.grid(alpha=0.15)
    fig.savefig(png_path, dpi=90)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture", nargs="?", help="CSV aus rplidar_capture.py (Standard: neueste in captures/)")
    ap.add_argument("--min-range", type=float, default=0.5, help="m, naeher = eigener Koerper -> verwerfen")
    ap.add_argument("--max-range", type=float, default=12.0)
    ap.add_argument("--voxel", type=float, default=0.05, help="m, Ausduennung")
    ap.add_argument("--no-deskew", action="store_true", help="Bewegungsverzerrung nicht korrigieren")
    ap.add_argument("--kf-dist", type=float, default=0.25, help="m bis zum naechsten Schluessel-Scan")
    ap.add_argument("--kf-rot", type=float, default=10.0, help="Grad bis zum naechsten Schluessel-Scan")
    ap.add_argument("--keyframes", type=int, default=30, help="Schluessel-Scans in der lokalen Karte")
    args = ap.parse_args()

    path = args.capture or latest_capture()
    print(f"Aufnahme: {path}")
    out, scans, voxel = run_odometry(path, args.min_range, args.max_range, args.voxel, not args.no_deskew,
                                     args.kf_dist, args.kf_rot, args.keyframes)
    base = capture_base(path)
    with open(base + "_trajectory.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "rev", "x_m", "y_m", "heading_deg", "inlier_ratio", "rms_m", "ok"])
        for o in out:
            w.writerow([f"{o[0]:.6f}", o[1], f"{o[2]:.4f}", f"{o[3]:.4f}", f"{o[4]:.2f}",
                        f"{o[5]:.3f}", f"{o[6]:.4f}", int(o[7])])
    s = summarize(out)
    print("\nZusammenfassung:")
    for k, v in s.items():
        print(f"  {k:26s} {v:.2f}" if isinstance(v, float) else f"  {k:26s} {v}")
    title = (f"{os.path.basename(path)} - {s['weglaenge_m']:.1f} m in {s['dauer_s']:.0f} s, "
             f"Start-Ende {s['start_ende_abstand_m']:.2f} m, Drehung gesamt {s['drehung_gesamt_grad']:.0f} Grad")
    plot(out, scans, voxel, base + "_odometry.png", title)
    print(f"\nPfad:    {base}_trajectory.csv\nGrafik:  {base}_odometry.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
