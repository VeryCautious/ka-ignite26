"""Offline-Pipeline: Szenario -> 2D-Engine (pose_hint wie im Server) -> Posenschaetzer -> Karte -> Modell
-> Bewertung. Und die Experimentmatrix (Bewegung x Sweep x Rauschen x Kalibrierfehler).

    from fleet.recon3d.pipeline import run_localizers
    res = run_localizers(scenario, ["baseline2d", "virtual2d", "icp3d"])
"""
import time

import numpy as np

from fleet.recon3d import localize as L
from fleet.recon3d.evaluate import pose_errors


def attach_hints(sc):
    """Map2DEngine ueber alle Scans laufen lassen und scan.pose_hint setzen (wie fleet_server: die
    Primaer-Engine verarbeitet zuerst, dann bekommen nachrangige Engines ihre Pose). Ergebnis gecacht."""
    if sc.extra.get("hints") is not None:
        for s, h in zip(sc.scans, sc.extra["hints"]):
            s.pose_hint = h
        return sc.extra["hints"]
    from fleet.engines.map2d import Map2DEngine
    e2d = Map2DEngine()
    hints, states = [], []
    t0 = time.perf_counter()
    for s in sc.scans:
        e2d.process(s)
        st = e2d.agent_states().get(s.agent, {})
        p = st.get("pose")
        s.pose_hint = tuple(p) if p is not None else None
        hints.append(s.pose_hint)
        states.append(st.get("state", "WARTET"))
    sc.extra["hints"] = hints
    sc.extra["hint_states"] = states
    sc.extra["e2d_ms"] = (time.perf_counter() - t0) * 1000 / max(len(sc.scans), 1)
    return hints


def make_localizer(name, **opts):
    return L.LOCALIZERS[name](**opts)


def run_localizer(sc, loc, imu=False, keep_points=False):
    attach_hints(sc)
    imu_data = None
    if imu:
        from fleet.recon3d.scenario import synth_imu
        imu_data = sc.extra.get("imu") or synth_imu(sc, seed=sc.config.seed)
    N = len(sc.scans)
    P = np.full((N, 3), np.nan)
    good = np.zeros(N, bool)
    states = []
    wp = []
    t0 = time.perf_counter()
    for k, s in enumerate(sc.scans):
        e = loc.process(s, imu=imu_data[k]) if imu_data is not None else loc.process(s)
        if e.pose is not None:
            P[k] = e.pose
        if keep_points:
            tr = getattr(loc, "tracks", {}).get(s.agent)
            wp.append(getattr(tr, "world_pts", None) if tr is not None else None)
        if isinstance(loc, L.Baseline2D):          # Zustand der 2D-Engine uebernehmen
            e.state = sc.extra["hint_states"][k]
            e.good = e.state == "VERFOLGT"
        good[k] = e.good
        states.append(e.state)
    ms = (time.perf_counter() - t0) * 1000 / max(N, 1)
    err = pose_errors(P, sc.truth)
    return {"poses": P, "good": good, "states": states, "ms": ms, "err": err, "loc": loc,
            "world_pts": wp if keep_points else None}


def run_localizers(sc, names=("baseline2d", "virtual2d", "icp3d"), opts=None):
    opts = opts or {}
    return {n: run_localizer(sc, make_localizer(n, **opts.get(n, {}))) for n in names}


def build_map(sc, poses, world_pts=None, carve=True, voxel=0.05, use=None):
    """Voxelkarte mit Freiraum aus den Scans eines Szenarios. poses (N,3) Kartenrahmen (NaN = auslassen),
    world_pts optional je Scan schon entzerrte Weltpunkte (ICP3D). use (N,) bool: nur diese Scans.
    Ohne world_pts wird mit der Geschwindigkeit aus aufeinanderfolgenden Posen entzerrt."""
    from fleet.recon3d.voxels import ReconMap
    m = ReconMap(voxel=voxel, carve=carve)
    h = sc.mount["height"]
    prev = None
    for k, s in enumerate(sc.scans):
        p = poses[k]
        if not np.all(np.isfinite(p)) or (use is not None and not use[k]):
            prev = None
            continue
        if world_pts is not None and world_pts[k] is not None:
            w = world_pts[k]
        else:
            body, dt, _ = L.scan_body(s)
            if prev is not None and s.t_end > prev[0]:
                v = L.body_velocity(prev[1], tuple(p), s.t_end - prev[0])
                body = L.deskew(body, dt, v)
            w = L.transform3(tuple(p), body)
        prev = (s.t_end, tuple(p))
        m.integrate((p[0], p[1], h), w)
    return m


def build_model(m, is_free=True):
    """ReconMap -> (Punkte (V,3), Modell-dict mit labels)."""
    from fleet.recon3d.model import extract
    pts, cnt = m.occupied()
    f = None
    if is_free and m.carve:
        occ = m.occ

        def f(xy, occ=occ):
            xy = np.atleast_2d(xy)
            zs = np.array([0.6, 1.0, 1.4])
            q = np.c_[np.repeat(xy, len(zs), 0), np.tile(zs, len(xy))]
            v = occ.value(q).reshape(len(xy), len(zs))
            return (v < 0).sum(1) >= 2
    model = extract(pts, is_free=f)
    return pts, model


# --- Experimente ------------------------------------------------------------------------------
LOC_SET = ("baseline2d", "virtual2d", "icp3d", "icp3d+imu")


def run_experiment(cfg, localizers=LOC_SET, model_for=("icp3d", "icp3d+imu", "truth"), sc=None):
    """Ein Szenario durch alle Verfahren -> flaches dict mit Kennzahlen (JSON-faehig)."""
    from fleet.recon3d.evaluate import model_metrics
    from fleet.recon3d.scenario import make_scenario
    from fleet.recon3d.truth import TruthModel
    t0 = time.perf_counter()
    sc = sc or make_scenario(cfg)
    res = {"name": cfg.name(), "world": cfg.world, "motion": cfg.motion, "sweep": cfg.sweep,
           "period": cfg.period, "noise": cfg.noise, "joint_bias": cfg.joint_bias[1],
           "offset_err_cm": round(max(abs(v) for v in cfg.offset_error) * 100, 1), "lag_ms": cfg.lag_error * 1000,
           "person": cfg.person, "speed": round(sc.mean_speed, 2), "scans": len(sc.scans), "seed": cfg.seed}
    tm = TruthModel(sc.world)
    runs = {}
    for name in localizers:
        base, _, flag = name.partition("+")
        r = run_localizer(sc, make_localizer(base), imu=(flag == "imu"), keep_points=name in model_for)
        runs[name] = r
        e = r["err"]
        st = np.array(r["states"])
        trk = st == "VERFOLGT"
        res[f"{name}.valid"] = round(e["valid"], 3)
        res[f"{name}.mean_cm"] = round(e["mean"] * 100, 1) if np.isfinite(e["mean"]) else None
        res[f"{name}.p95_cm"] = round(e["p95"] * 100, 1) if np.isfinite(e["p95"]) else None
        res[f"{name}.th_deg"] = round(e["th_mean_deg"], 2) if np.isfinite(e["th_mean_deg"]) else None
        res[f"{name}.tracked"] = round(float(trk.mean()), 3)
        res[f"{name}.false_tracked"] = round(float(np.mean(trk & (np.nan_to_num(e["err"], nan=9.0) > 0.3))), 3)
        res[f"{name}.ms"] = round(r["ms"], 2)
    for name in model_for:
        if name == "truth":
            m = build_map(sc, sc.truth)
            T = None
        elif name in runs:
            r = runs[name]
            T = r["err"]["T"]
            if T is None:
                continue
            m = build_map(sc, r["poses"], r["world_pts"], use=r["good"])
        else:
            continue
        pts, model = build_model(m)
        met = model_metrics(pts, model, sc.world, sc.truth[:, :2], T=T, tm=tm, person_box=sc.person_box)
        for k, v in met.items():
            res[f"model[{name}].{k}"] = round(v, 2) if isinstance(v, float) else v
    res["seconds"] = round(time.perf_counter() - t0, 1)
    return res


def matrix(full=True):
    """Experimentmatrix -> Liste ScenarioConfig."""
    from fleet.recon3d.scenario import ScenarioConfig as C
    out = []
    sweeps = [("roll180", 3.0), ("roll180", 6.0), ("roll180", 12.0), ("tilt", 3.0), ("tilt", 6.0), ("pan_tilt", 4.0)]
    motions = ["stand", "slow", "walk"]
    seeds = (1, 2, 3) if full else (2,)
    for seed in seeds:
        for m in motions:
            for sw, p in sweeps:
                out.append(C(motion=m, sweep=sw, period=p, duration=40.0, seed=seed, spawn=seed - 1))
    # Rauschen, Kalibrierfehler, Person, zweite Welt
    for sw, p in (("roll180", 6.0), ("tilt", 6.0)):
        out.append(C(motion="stand", sweep=sw, period=p, noise=2.0, seed=2))
        out.append(C(motion="walk", sweep=sw, period=p, noise=2.0, seed=2))
        for jb in (1.0, 2.0):
            out.append(C(motion="stand", sweep=sw, period=p, joint_bias=(0.0, jb), seed=2))
        out.append(C(motion="stand", sweep=sw, period=p, offset_error=(0.0, 0.02, 0.0), seed=2))
        out.append(C(motion="stand", sweep=sw, period=p, lag_error=0.02, seed=2))
        out.append(C(motion="stand", sweep=sw, period=p, person=True, seed=2))
        out.append(C(world="house", motion="walk", sweep=sw, period=p, seed=2))
        out.append(C(world="house", motion="slow", sweep=sw, period=p, seed=2))
    return out


def _run_one(cfg):
    try:
        return run_experiment(cfg)
    except Exception as e:  # ein kaputtes Szenario soll die Matrix nicht abbrechen
        import traceback
        return {"name": cfg.name(), "error": f"{type(e).__name__}: {e}", "trace": traceback.format_exc()[-800:]}


def run_matrix(cfgs, workers=None):
    from multiprocessing import Pool
    import os
    workers = workers or max(1, min(len(cfgs), (os.cpu_count() or 2) - 2))
    with Pool(workers) as pool:
        return pool.map(_run_one, cfgs, chunksize=1)
