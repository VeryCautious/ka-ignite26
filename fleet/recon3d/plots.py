"""Grafiken fuer RECON3D (matplotlib, Agg): Draufsicht/Schnitt/3D-Ansicht der rekonstruierten Struktur
gegen die Wahrheit, Posenfehler-Kurven."""
import numpy as np

from fleet.recon3d.evaluate import apply_T

COL = {"floor": "#9e9e9e", "ceiling": "#c5cae9", "wall": "#ffb300", "surface": "#00c853", "object": "#039be5",
       "other": "#e57373"}


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def model_figure(path, sc, pts, model, T=None, title=""):
    """Draufsicht (Wahrheit grau, Modell farbig) + Schnitt + 3D-Ansicht."""
    plt = _plt()
    P = apply_T(T, pts) if T is not None else np.asarray(pts, float)
    lab = np.asarray(model.get("labels", np.full(len(P), "other")))

    def tr2(xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        return apply_T(T, xy) if T is not None else xy
    w = sc.world
    fig = plt.figure(figsize=(18, 7.5))
    ax = fig.add_subplot(1, 3, 1)
    for (x1, y1, x2, y2), (z0, z1) in zip(w.segments, w.segment_z):
        ax.plot([x1, x2], [y1, y2], color="#bdbdbd" if z1 >= w.wall_height - 0.01 else "#e0e0e0", lw=0.8, zorder=1)
    sel = (lab != "floor") & (lab != "ceiling")
    for k in ("object", "surface", "wall", "other"):
        m = sel & (lab == k)
        ax.scatter(P[m, 0], P[m, 1], s=0.3, c=COL[k], linewidths=0, zorder=2)
    for wl in model.get("walls", []):
        q = tr2([wl["p0"], wl["p1"]])
        ax.plot(q[:, 0], q[:, 1], color="#ff6f00" if wl["full"] else "#8d6e63", lw=2.0 if wl["full"] else 1.0, zorder=3)
    for o in model.get("openings", []):
        q = tr2([o["p0"], o["p1"]])
        ax.plot(q[:, 0], q[:, 1], color="#d500f9", lw=3, zorder=4)
        c = tr2(o["center"])[0]
        if o.get("lintel") is not None:
            ax.text(c[0], c[1], f"{o['lintel']:.2f}", fontsize=6, color="#6a1b9a", zorder=5)
    for s in model.get("surfaces", []):
        pg = tr2(s["polygon"]) if len(s.get("polygon", [])) >= 3 else None
        if pg is not None:
            ax.fill(pg[:, 0], pg[:, 1], color=COL["surface"], alpha=0.35, zorder=3)
            c = tr2(s["center"])[0]
            ax.text(c[0], c[1], f"{s['z']:.2f}", fontsize=6, color="#1b5e20", zorder=5)
    for o in model.get("objects", []):
        cr = tr2(o["corners"])
        ax.plot(np.r_[cr[:, 0], cr[0, 0]], np.r_[cr[:, 1], cr[0, 1]], color="#01579b", lw=0.8, zorder=4)
    traj = sc.truth
    ax.plot(traj[:, 0], traj[:, 1], color="k", lw=0.8, zorder=5)
    ax.set_aspect("equal")
    ax.set_title(f"Draufsicht {title}\nWahrheit grau, Raumwaende orange, Durchgaenge lila (Sturzhoehe), "
                 "Flaechen gruen (Hoehe), Objekte blau", fontsize=8)
    lo, hi = P[:, :2].min(0) - 0.5, P[:, :2].max(0) + 0.5
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    # Schnitt: Streifen +-0.3 m um die mittlere y-Lage der Trajektorie
    ax2 = fig.add_subplot(1, 3, 2)
    ys = np.round(traj[:, 1], 1)
    cand = np.unique(ys)
    yc = float(cand[np.argmax([np.sum(np.abs(P[:, 1] - c) < 0.3) for c in cand])]) if len(cand) else 0.0
    m = np.abs(P[:, 1] - yc) < 0.3
    for k in COL:
        mm = m & (lab == k)
        ax2.scatter(P[mm, 0], P[mm, 2], s=0.6, c=COL[k], linewidths=0)
    ax2.axhline(0, color="#616161", lw=0.6)
    ax2.axhline(w.wall_height, color="#616161", lw=0.6, ls="--")
    if model.get("ceiling_z") is not None:
        ax2.axhline(model["ceiling_z"], color="#ff6f00", lw=0.8, ls=":")
    ax2.set_title(f"Schnitt y = {yc:.1f} +- 0.3 m (grau: wahrer Boden/Decke, orange: Modell-Decke)", fontsize=8)
    ax2.set_xlabel("x [m]")
    ax2.set_ylabel("z [m]")
    ax2.set_xlim(lo[0], hi[0])
    ax2.set_aspect("equal")
    ax3 = fig.add_subplot(1, 3, 3, projection="3d")
    rng = np.random.default_rng(0)
    sel = np.flatnonzero(lab != "ceiling")
    sel = sel[rng.choice(len(sel), min(len(sel), 30000), replace=False)] if len(sel) else sel
    ax3.scatter(P[sel, 0], P[sel, 1], P[sel, 2], s=0.2, c=[COL.get(l, "#e57373") for l in lab[sel]], linewidths=0)
    for wl in model.get("walls", []):
        if not wl["full"]:
            continue
        q = tr2([wl["p0"], wl["p1"]])
        xs = [q[0, 0], q[1, 0], q[1, 0], q[0, 0]]
        ys = [q[0, 1], q[1, 1], q[1, 1], q[0, 1]]
        zs = [wl["z0"], wl["z0"], wl["z1"], wl["z1"]]
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection as PC
        ax3.add_collection3d(PC([list(zip(xs, ys, zs))], alpha=0.25, facecolor="#ffb300", edgecolor="#ff6f00", lw=0.3))
    r = np.ptp(P[sel], axis=0) if len(sel) else np.ones(3)
    ax3.set_box_aspect(tuple(np.maximum(r, 0.5)))
    ax3.view_init(elev=50, azim=-60)
    ax3.set_title("3D-Ansicht (ohne Decke), Raumwaende als Flaechen", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def pose_figure(path, sc, runs, title=""):
    """Posenfehler ueber der Zeit je Verfahren + Kippwinkel."""
    plt = _plt()
    fig, ax = plt.subplots(2, 1, figsize=(12, 6.5), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    t = sc.t - sc.t[0]
    colors = {"baseline2d": "#9e9e9e", "virtual2d": "#8e24aa", "icp3d": "#1e88e5", "icp3d+imu": "#43a047"}
    for name, r in runs.items():
        e = r["err"]["err"]
        st = np.array(r["states"])
        c = colors.get(name, None)
        ax[0].plot(t, e * 100, lw=1.0, color=c, label=f"{name} (Mittel {r['err']['mean'] * 100:.0f} cm)")
        bad = (st == "VERFOLGT") & (np.nan_to_num(e, nan=0) > 0.3)
        if bad.any():
            ax[0].scatter(t[bad], e[bad] * 100, s=6, color=c, marker="x")
    ax[0].set_yscale("symlog", linthresh=10)
    ax[0].set_ylabel("Lagefehler [cm] (x = als VERFOLGT gemeldet, > 30 cm)")
    ax[0].legend(fontsize=8)
    ax[0].grid(alpha=0.3)
    ax[0].set_title(title, fontsize=9)
    j2 = np.array([s.joints[-1, 1] for s in sc.scans])
    ax[1].plot(t, j2, color="k", lw=0.8)
    ax[1].set_ylabel("Kippwinkel [Grad]")
    ax[1].set_xlabel("Zeit [s]")
    v = np.r_[0, np.hypot(*np.diff(sc.truth[:, :2], axis=0).T) / np.maximum(np.diff(t), 1e-3)]
    a2 = ax[1].twinx()
    a2.plot(t, v, color="#ef6c00", lw=0.8)
    a2.set_ylabel("Tempo [m/s]", color="#ef6c00")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path
