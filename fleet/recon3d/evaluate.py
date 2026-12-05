"""Bewertung gegen die Sim-Wahrheit.

Posen:  align_rigid_2d (kleinste Quadrate, Kartenrahmen -> Sim-Weltrahmen), pose_errors (nach Ausrichtung:
        Lagefehler Mittel/RMS/95 %/max, Winkelfehler, Anteil Umdrehungen mit Pose).
Modell: model_metrics (Punkt-zu-Flaeche Mittel/95 %, Abdeckung der sichtbaren Wandflaechen, Raumhoehe,
        Objekte/Tische, Durchgaenge, Geisterpunkte einer bewegten Person).
"""
import math

import numpy as np

from fleet.recon3d.truth import TruthModel


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def align_rigid_2d(est, truth):
    """est, truth (N,3) -> (phi, tx, ty): truth ~ R(phi) est + t. Drehung aus dem Lage-Ausgleich (kleinste
    Quadrate), bei kleiner Ausdehnung (< 1 m, z.B. Stehen) aus dem mittleren Winkelunterschied."""
    a, b = np.asarray(est, float)[:, :2], np.asarray(truth, float)[:, :2]
    ca, cb = a.mean(0), b.mean(0)
    A, B = a - ca, b - cb
    S = A.T @ B
    if np.sqrt((B ** 2).sum(1).mean()) >= 1.0 or np.asarray(est).shape[1] < 3:
        phi = math.atan2(S[0, 1] - S[1, 0], S[0, 0] + S[1, 1])
    else:
        dth = wrap(np.asarray(truth, float)[:, 2] - np.asarray(est, float)[:, 2])
        phi = math.atan2(np.sin(dth).mean(), np.cos(dth).mean())
    c, s = math.cos(phi), math.sin(phi)
    t = cb - np.array([c * ca[0] - s * ca[1], s * ca[0] + c * ca[1]])
    return phi, float(t[0]), float(t[1])


def apply_T(T, poses):
    """(phi, tx, ty) auf Posen (N,3) oder Punkte (N,2|3) anwenden."""
    phi, tx, ty = T
    c, s = math.cos(phi), math.sin(phi)
    P = np.asarray(poses, float).copy()
    x, y = P[:, 0].copy(), P[:, 1].copy()
    P[:, 0] = c * x - s * y + tx
    P[:, 1] = s * x + c * y + ty
    return P


def pose_errors(est, truth, T=None):
    """est (N,3) mit NaN fuer 'keine Pose', truth (N,3). -> dict mit Kennzahlen und T (Ausrichtung)."""
    est, truth = np.asarray(est, float), np.asarray(truth, float)
    ok = np.isfinite(est).all(1)
    out = {"n": int(len(est)), "valid": float(ok.mean()) if len(est) else 0.0}
    if ok.sum() < 3:
        out.update(mean=np.nan, rms=np.nan, p95=np.nan, max=np.nan, th_mean_deg=np.nan, th_p95_deg=np.nan, T=None,
                   err=np.full(len(est), np.nan))
        return out
    if T is None:
        T = align_rigid_2d(est[ok], truth[ok])
    E = apply_T(T, est[ok])
    E[:, 2] = est[ok, 2] + T[0]
    e = np.hypot(E[:, 0] - truth[ok, 0], E[:, 1] - truth[ok, 1])
    eth = np.degrees(np.abs(wrap(E[:, 2] - truth[ok, 2])))
    err = np.full(len(est), np.nan)
    err[ok] = e
    out.update(mean=float(e.mean()), rms=float(np.sqrt((e ** 2).mean())), p95=float(np.percentile(e, 95)),
               max=float(e.max()), th_mean_deg=float(eth.mean()), th_p95_deg=float(np.percentile(eth, 95)),
               T=T, err=err)
    return out


def _poly_dist(xy, poly):
    """Abstand Punkte (N,2) -> Vieleck (0 innen)."""
    from fleet.sim.scan3d import points_in_polygon
    pg = np.asarray(poly, float)
    q = np.roll(pg, -1, 0)
    e = q - pg
    L2 = np.maximum((e ** 2).sum(1), 1e-12)
    u = np.clip(((xy[:, None, :] - pg[None]) * e[None]).sum(2) / L2[None], 0, 1)
    d = np.linalg.norm(xy[:, None, :] - (pg[None] + u[..., None] * e[None]), axis=2).min(1)
    return np.where(points_in_polygon(xy[:, 0], xy[:, 1], pg), 0.0, d)


def _match(est_xy, truth_xy, max_d, polys=None):
    """Gierige 1:1-Zuordnung nach Abstand (mit polys: Abstand zum wahren Umriss) -> Liste (i_est, j_truth, d)."""
    if len(est_xy) == 0 or len(truth_xy) == 0:
        return []
    if polys is not None:
        D = np.stack([_poly_dist(est_xy, pg) for pg in polys], 1)
    else:
        D = np.hypot(est_xy[:, None, 0] - truth_xy[None, :, 0], est_xy[:, None, 1] - truth_xy[None, :, 1])
    pairs = []
    used_i, used_j = set(), set()
    for k in np.argsort(D, axis=None):
        i, j = divmod(int(k), D.shape[1])
        if D[i, j] > max_d:
            break
        if i in used_i or j in used_j:
            continue
        used_i.add(i)
        used_j.add(j)
        pairs.append((i, j, float(D[i, j])))
    return pairs


def model_metrics(points, model, world, traj_xy, T=None, tm=None, person_box=None, cover_d=0.1):
    """points (V,3) Kartenrahmen, model = Strukturbeschreibung (model.extract) oder None,
    traj_xy (P,2) wahre Positionen (Sim-Weltrahmen) fuer die Sichtbarkeit, T Kartenrahmen -> Weltrahmen."""
    tm = tm or TruthModel(world)
    P = np.asarray(points, float).reshape(-1, 3)
    if T is not None:
        P = apply_T(T, P)
    out = {"points": int(len(P))}
    if len(P) == 0:
        return out
    d = tm.distance(P)
    out["surf_mean_cm"] = float(d.mean() * 100)
    out["surf_p95_cm"] = float(np.percentile(d, 95) * 100)
    out["surf_out_pct"] = float((d > 0.2).mean() * 100)      # grobe Ausreisser/Geister
    # Abdeckung der sichtbaren Wandflaechen
    pos = np.asarray(traj_xy, float).reshape(-1, 2)
    if len(pos) > 60:
        pos = pos[np.linspace(0, len(pos) - 1, 60).astype(int)]
    ws, col, cols = tm.wall_samples(0.1)
    if len(ws):
        vis_col = tm.visible_columns(cols, pos, max_range=8.0)
        vis = vis_col[col] & (ws[:, 2] > 0.05) & (ws[:, 2] < tm.H - 0.05)
        from scipy.spatial import cKDTree
        tree = cKDTree(P)
        dd, _ = tree.query(ws[vis], distance_upper_bound=cover_d)
        out["wall_visible_m2"] = float(vis.sum() * 0.01)
        out["wall_cover_pct"] = float(np.isfinite(dd).mean() * 100) if vis.any() else np.nan
    if model is not None:
        fz, cz = model.get("floor_z"), model.get("ceiling_z")
        if fz is not None and cz is not None:
            out["floor_err_cm"] = float(fz * 100)
            out["height_err_cm"] = float((cz - fz - tm.H) * 100)
        # Objekte / Tische: sichtbare wahre Objekte (Mittelpunkt sichtbar, <= 6 m)
        objs = [o for o in tm.objects if o["z1"] < tm.H - 0.05 or o["area"] < 1.0]
        if objs:
            cxy = np.array([o["center"] for o in objs])
            vis_o = np.zeros(len(objs), bool)
            for k, o in enumerate(objs):
                pg = o["poly"]
                samp = np.vstack([pg, cxy[k][None]])
                # leicht nach aussen versetzte Eckpunkte, damit der Raycast nicht im Objekt endet
                samp = cxy[k] + (samp - cxy[k]) * 1.15
                vis_o[k] = tm.visible_columns(samp, pos, max_range=6.0, tol=0.3).any()
            eo = model.get("objects", [])
            est_xy = np.array([o["center"] for o in eo], float).reshape(-1, 2)
            if T is not None and len(est_xy):
                est_xy = apply_T(T, est_xy)
            vi = np.flatnonzero(vis_o)
            pairs = _match(est_xy, cxy[vi], 0.3, polys=[objs[k]["poly"] for k in vi])
            out["objects_visible"] = int(len(vi))
            out["objects_found"] = len(pairs)
            out["objects_est"] = len(eo)
            if pairs:
                out["object_pos_err_cm"] = float(np.mean([np.hypot(*(est_xy[i] - cxy[vi[j]])) for i, j, _ in pairs]) * 100)
                out["object_h_err_cm"] = float(np.mean([abs(eo[i]["z1"] - objs[vi[j]]["z1"]) for i, j, _ in pairs]) * 100)
            # Tische: waagrechte Flaechen
            tabs = [k for k in vi if objs[k]["table"]]
            sf = model.get("surfaces", [])
            sxy = np.array([s["center"] for s in sf], float).reshape(-1, 2)
            if T is not None and len(sxy):
                sxy = apply_T(T, sxy)
            tp = _match(sxy, cxy[tabs], 0.3, polys=[objs[k]["poly"] for k in tabs]) if tabs else []
            out["tables_visible"] = len(tabs)
            out["tables_found"] = len(tp)
            if tp:
                out["table_h_err_cm"] = float(np.mean([abs(sf[i]["z"] - objs[tabs[j]]["z1"]) for i, j, _ in tp]) * 100)
        # Durchgaenge
        if tm.doors:
            dxy = np.array([dd_["center"] for dd_ in tm.doors])
            vis_d = tm.visible_columns(dxy, pos, max_range=6.0, tol=0.3)
            eo = model.get("openings", [])
            oxy = np.array([o["center"] for o in eo], float).reshape(-1, 2)
            if T is not None and len(oxy):
                oxy = apply_T(T, oxy)
            vi = np.flatnonzero(vis_d)
            pairs = _match(oxy, dxy[vi], 0.5)
            out["doors_visible"] = int(len(vi))
            out["doors_found"] = len(pairs)
            out["openings_est"] = len(eo)
            le = [abs(eo[i]["lintel"] - tm.doors[vi[j]]["lintel"]) for i, j, _ in pairs
                  if eo[i].get("lintel") is not None and tm.doors[vi[j]]["lintel"] is not None]
            if le:
                out["lintel_err_cm"] = float(np.mean(le) * 100)
        out["walls_est"] = len(model.get("walls", []))
    if person_box is not None:
        (x0, y0, x1, y1), zmax = person_box
        inb = (P[:, 0] >= x0) & (P[:, 0] <= x1) & (P[:, 1] >= y0) & (P[:, 1] <= y1) & (P[:, 2] > 0.15) & (P[:, 2] < zmax)
        out["ghost_points"] = int((inb & (d > 0.15)).sum())
    return out
