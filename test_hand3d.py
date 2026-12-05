#!/usr/bin/env python3
"""Tests der Quelle "hand3d" (Lidar von Hand gekippt, Winkel aus den Scans) ohne Hardware.

    python3 test_hand3d.py                  # WSL/Linux (~3-4 min)
    py -3.13 test_hand3d.py                 # Windows
    python3 test_hand3d.py --fast           # weniger Szenarien, kein Server-Test
    python3 test_hand3d.py --no-server      # ohne Ende-zu-Ende-Test mit fleet_server.py

Geprueft:
  (a) Schaetzer gegen Sim-Wahrheit (fleet/handtilt/sim.py, menschliche Kippbewegung mit Zittern und
      Wackeln) in office/house an mehreren Stellen (Moebel aus segment_z/tops, Tisch + Person am Lidar):
      Winkelfehler Median/95 %/max je Szenario, Anteil gesendeter Umdrehungen, Spiegel-Verwechslungen.
  (b) Punktwolke: Hand3DSource (--sim, schnell getaktet) -> revolution_to_json -> parse_scan_entry ->
      Scan -> Map3DEngine, Abstand jedes Voxelpunkts zur wahren Geometrie (wie test_3d.py); zum Vergleich
      dieselbe Bewegung mit den WAHREN Gelenkwinkeln (Grenze durch Wackeln/Zittern + Voxel).
  (c) Echtdaten: captures/scan_20261204_210651.csv (Tisch, steht still) und _211110.csv (getragen):
      der Schaetzer darf keine Kippung erfinden.
  (d) Empfindlichkeit: Drehpunkthoehe +-5 cm falsch, 4 cm Achsversatz unberuecksichtigt, zu schnell
      (150 Grad/s), grosse leere Halle (Decke 6 m bzw. ausser Reichweite), schmaler Flur (laengs/quer),
      ohne Zittern/Wackeln (Bestwert).
  (f) --start vertical (experimentell): Freihand, Nase senkrecht nach unten starten; Achse/h/H aus der
      Startphase gegen die Wahrheit, Winkelfehler (Bediener hinter dem Lidar, 0-Grad-Richtung verdreht).
  (e) Ende-zu-Ende: fleet_server.py (freier Port, Engines 2d,3d) + fleet_client.py hand3d --sim
      -> /api/map?engine=3d (Punktzahl, Lage), /api/state (Zustand, Pose der Kraft).
Grafik: captures/hand3d_test.png (Winkel geschaetzt/wahr ueber der Zeit + Punktwolke), wenn matplotlib da ist.
"""
import argparse
import json
import math
import os
import socket
import subprocess
import sys
import time
import traceback
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from fleet import kinematics as kin                                            # noqa: E402
from fleet.engines.map3d import Map3DEngine                                    # noqa: E402
from fleet.handtilt.estimator import HandTiltEstimator, capture_revolutions, run_offline   # noqa: E402
from fleet.handtilt.sim import HandSim, free_poses                             # noqa: E402
from fleet.protocol import Scan, parse_message, parse_scan_entry, revolution_to_json   # noqa: E402
from fleet.sim.world import World, load_world                                  # noqa: E402

TABLE = os.path.join(HERE, "captures", "scan_20261204_210651.csv")
WALK = os.path.join(HERE, "captures", "scan_20261204_211110.csv")
HAND = os.path.join(HERE, "captures", "hand", "scan_20261205_122053.csv")   # echte Freihand-Kippaufnahme (Pi)
H_MOUNT = 0.78
RESULTS = []
PLOT = {}


def check(cond, text):
    if not cond:
        raise AssertionError(text)


# --- Hilfen -----------------------------------------------------------------------------------
def run_scenario(world, pose, seed, dur=40.0, est_kw=None, sim_kw=None, motion_kw=None, keep=False):
    """Simulation + Schaetzer (Wahrheit getrennt) -> dict mit Kennzahlen und Rohdaten."""
    sim_kw = dict({"mount_height": H_MOUNT}, **(sim_kw or {}))
    sim = HandSim(world, pose=pose, seed=seed, motion_kw=dict({"length": dur + 5.0}, **(motion_kw or {})), **sim_kw)
    est = HandTiltEstimator(**dict({"mount_height": H_MOUNT}, **(est_kw or {})))
    truth, revs, results = {}, {}, []
    t0 = time.perf_counter()
    while sim.next_end() < dur:
        rev, tr = sim.next_revolution()
        truth[rev.seq] = tr
        if keep:
            revs[rev.seq] = rev
        results += est.process(rev.t_end, rev.period, rev.angle_deg, rev.dist_mm, key=rev.seq)
    results += est.flush()
    results.sort(key=lambda r: r["key"])
    wall = time.perf_counter() - t0
    em, ee, n_mov = [], [], 0
    for r in results:
        tr = truth[r["key"]]
        if r["phase"] != "kippen" or not tr["moving"]:
            continue
        n_mov += 1
        if r["send"]:
            em.append(abs(r["phi"] - tr["phi_mid"]))
            ee.append(max(abs(r["phi0"] - tr["phi0"]), abs(r["phi1"] - tr["phi1"])))
    em, ee = np.array(em), np.array(ee)
    st = {"n": n_mov, "sent": len(em), "frac": len(em) / max(n_mov, 1),
          "med": float(np.median(em)) if len(em) else float("nan"),
          "p95": float(np.percentile(em, 95)) if len(em) else float("nan"),
          "max": float(em.max()) if len(em) else float("nan"),
          "ends95": float(np.percentile(ee, 95)) if len(ee) else float("nan"),
          "n10": int((em > 10).sum()), "n20": int((em > 20).sum()),
          "H": est.H, "H_true": float(world.wall_height), "H_known": est.H_known,
          "cover": est.coverage_ranges(), "floor": est.floor_offset,
          "ms": 1000.0 * wall / max(len(truth), 1)}
    return {"stats": st, "results": results, "truth": truth, "revs": revs, "est": est, "sim": sim, "em": em}


def fmt(name, st):
    cov = ",".join(f"{lo:.0f}-{hi:.0f}" for lo, hi in st["cover"]) or "-"
    return (f"{name:<28} gesendet {st['sent']:3d}/{st['n']:3d} ({100 * st['frac']:3.0f}%)  Fehler Mitte med "
            f"{st['med']:5.2f}  95% {st['p95']:5.2f}  max {st['max']:5.1f}  | Ende 95% {st['ends95']:5.2f} | "
            f">10G {st['n10']:2d} >20G {st['n20']:2d} | Decke {st['H']:.2f}/{st['H_true']:.2f} | erfasst {cov} | "
            f"{st['ms']:.0f} ms/U")


def box_world(name, w, d, h, spawn):
    seg = [(0, 0, w, 0), (w, 0, w, d), (w, d, 0, d), (0, d, 0, 0)]
    return World(name, seg, wall_height=h, spawns=[spawn])


def surface_distance(pts, segments, segment_z, tops, H):
    """Abstand jedes Punkts (N,3) zur naechsten wahren Flaeche: Boden, Decke, senkrechte Segmente
    (Rechtecke mit Hoehenbereich), Deckel (waagrechte Polygone)."""
    from fleet.sim.scan3d import points_in_polygon

    pts = np.asarray(pts, float)
    best = np.minimum(np.abs(pts[:, 2]), np.abs(pts[:, 2] - H))
    p0, e = segments[:, :2], segments[:, 2:] - segments[:, :2]
    ee = np.maximum((e ** 2).sum(1), 1e-12)
    for s in range(0, len(pts), 3000):
        q = pts[s:s + 3000]
        u = np.clip(((q[:, None, :2] - p0[None]) * e[None]).sum(2) / ee[None], 0, 1)
        dh = np.hypot(*(q[:, None, :2] - p0[None] - u[..., None] * e[None]).transpose(2, 0, 1))
        dz = np.maximum(np.maximum(segment_z[None, :, 0] - q[:, None, 2], q[:, None, 2] - segment_z[None, :, 1]), 0)
        best[s:s + 3000] = np.minimum(best[s:s + 3000], np.sqrt(dh ** 2 + dz ** 2).min(1))
    for poly, z in tops:
        ins = points_in_polygon(pts[:, 0], pts[:, 1], poly)
        best[ins] = np.minimum(best[ins], np.abs(pts[ins, 2] - z))
    return best


def body_to_world(pose, pts):
    return kin.world_points(np.asarray(pose, float), np.asarray(pts, float))


# --- (a) Schaetzer gegen Wahrheit -------------------------------------------------------------
def scenarios_main(fast):
    out = []
    for wn in ("office", "house"):
        w = load_world(wn)
        poses = free_poses(w, 2 if fast else 4, np.random.default_rng(7))
        for k, pose in enumerate(poses):
            out.append((f"{wn} #{k} ({pose[0]:.1f},{pose[1]:.1f})", w, pose, 10 + k))
    if not fast:   # weitere Startpunkte (anderer Zufall)
        for wn in ("office", "house"):
            w = load_world(wn)
            for k, pose in enumerate(free_poses(w, 2, np.random.default_rng(3))):
                out.append((f"{wn} b{k} ({pose[0]:.1f},{pose[1]:.1f})", w, pose, 20 + k))
    return out


def test_estimator(fast):
    lines, pooled, n20, nsent, bad95 = [], [], 0, 0, []
    for name, w, pose, seed in scenarios_main(fast):
        r = run_scenario(w, pose, seed, dur=30.0 if fast else 40.0, keep=(name.startswith("office #0")))
        st = r["stats"]
        print("   " + fmt(name, st), flush=True)
        lines.append((name, st))
        pooled.append(r["em"])
        n20 += st["n20"]
        nsent += st["sent"]
        if "plot" not in PLOT:
            PLOT["plot"] = r
        check(st["frac"] > 0.5, f"{name}: nur {100 * st['frac']:.0f}% gesendet")
        check(st["med"] < 1.0, f"{name}: Median {st['med']:.2f} Grad >= 1")
        if st["p95"] >= 3.0:
            bad95.append(name)
        check(abs(st["H"] - st["H_true"]) < 0.05, f"{name}: Decke {st['H']:.2f} statt {st['H_true']:.2f}")
    em = np.concatenate(pooled)
    check(len(bad95) <= 1, f"95%-Ziel (< 3 Grad) verfehlt in {bad95}")
    check(np.median(em) < 1.0 and np.percentile(em, 95) < 3.0, "Ziel ueber alle Szenarien verfehlt")
    check(n20 <= 0.01 * nsent, f"zu viele grobe Fehler (> 20 Grad): {n20} von {nsent}")
    PLOT["table_a"] = lines
    return (f"{len(lines)} Szenarien, zusammen {len(em)} gesendete Umdrehungen: Median {np.median(em):.2f}, "
            f"95% {np.percentile(em, 95):.2f}, 99% {np.percentile(em, 99):.2f}, max {em.max():.1f} Grad; "
            f"> 20 Grad (Spiegel o.ae.): {n20}; 95%-Ziel verfehlt: {', '.join(bad95) or 'keins'}")


# --- (b) Punktwolke Ende-zu-Ende (ohne Server) -------------------------------------------------
def _source_args(**kw):
    import argparse as ap

    from fleet.sources.hand3d import Hand3DSource

    p = ap.ArgumentParser()
    p.add_argument("--queue", type=int, default=5)
    Hand3DSource.add_args(p)
    a = p.parse_args([])
    for k, v in kw.items():
        setattr(a, k, v)
    return a


def run_source_fast(args, step=0.25):
    """Hand3DSource im Zeitraffer: die Sim-Uhr wird je poll() um step s vorgestellt."""
    from fleet.sources.hand3d import Hand3DSource

    src = Hand3DSource(args)
    src.start()
    revs = []
    while not src.finished():
        src._sim_t0 -= step
        revs += src.poll()
    while src.ready:
        revs += src.poll()
    src.close()
    return src, revs


def cloud_from_revs(src, revs, true_joints=None):
    """Revolutions -> JSON -> Scan -> Map3DEngine (Pose 0 = Koerperrahmen = Scharnier) -> Voxelpunkte."""
    eng = Map3DEngine()
    head = {"agent": "H", "session": "x", "kind": "scan3d", "source": "hand3d", "sim": True, "mount": src.meta()["mount"]}
    hdr = parse_message(dict(head, scans=[{"t": 0, "angle": [], "dist": []}]))
    for rev in revs:
        if true_joints is not None:
            rev.joints0, rev.joints1 = true_joints[rev.seq]
        e = parse_scan_entry(revolution_to_json(rev), "scan3d")
        eng.process(Scan("H", "scan3d", rev.seq, e["t"], e["period"], e["angle"], e["dist"],
                         e["joints0"], e["joints1"], hdr["mount"], e["truth"]))
    return eng.voxel_arrays(min_hits=2)[0], eng


def test_cloud(fast):
    a = _source_args(sim="office", seed=2, duration=30.0 if fast else 45.0, start_time=2.5)
    src, revs = run_source_fast(a)
    sim = src.handsim
    check(len(revs) > 150, f"zu wenige Umdrehungen gesendet: {len(revs)}")
    check(all(r.joints0 is not None and r.joints1 is not None for r in revs), "joints fehlen")
    check(all(b.t_end > a_.t_end for a_, b in zip(revs, revs[1:])), "t_end nicht streng steigend")
    check(src.meta()["mount"]["axes"] == ["z", "x"] and src.meta().get("world") == "office", "meta")
    pts, eng = cloud_from_revs(src, revs)
    pw = body_to_world(sim.pose, pts)
    d = surface_distance(pw, sim.segments, sim.segment_z, sim.tops, sim.H)
    # Vergleich: dieselben Umdrehungen mit den wahren Gelenkwinkeln (Kippen linear, Wackeln unbekannt)
    sim2 = HandSim(sim.world, pose=sim.pose, mount_height=sim.h, offset=sim.off, seed=a.seed,
                   motion_kw=dict(length=a.duration + 10.0, start=a.start_time + 1.0, speed=(20.0, a.sim_speed)))
    tj = {}
    while sim2.next_end() <= revs[-1].t_end - src._epoch + 1e-6:
        rv, tr = sim2.next_revolution()
        tj[rv.seq] = ((0.0, tr["phi0"]), (0.0, tr["phi1"]))
    pts_t, _ = cloud_from_revs(src, [r for r in revs if r.seq in tj], true_joints=tj)
    d_t = surface_distance(body_to_world(sim.pose, pts_t), sim.segments, sim.segment_z, sim.tops, sim.H)
    PLOT["cloud"] = (pw, d, sim)
    st = src.est
    check(np.median(d) < 0.03, f"Punktwolke: Median {np.median(d) * 100:.1f} cm")
    check(np.percentile(d, 90) < 0.08, f"Punktwolke: 90% {np.percentile(d, 90) * 100:.1f} cm")
    zr = (pw[:, 2].min(), pw[:, 2].max())
    check(-0.15 < zr[0] and zr[1] < sim.H + 0.15, f"z-Bereich {zr}")
    return (f"{len(revs)} Umdrehungen gesendet ({st.n_sent}/{st.n_revs} inkl. Startphase), {len(pts)} Voxel; "
            f"Abstand zur wahren Flaeche: Median {np.median(d) * 100:.1f} cm, 90% {np.percentile(d, 90) * 100:.1f} cm, "
            f"99% {np.percentile(d, 99) * 100:.1f} cm (mit wahren Winkeln: {np.median(d_t) * 100:.1f} / "
            f"{np.percentile(d_t, 90) * 100:.1f} / {np.percentile(d_t, 99) * 100:.1f} cm); z {zr[0]:.2f}..{zr[1]:.2f} m; "
            f"Status '{src.status()}'")


# --- (c) Echtdaten ------------------------------------------------------------------------------
def test_real():
    out = []
    for path, label in ((TABLE, "Tisch (still, Person laeuft)"), (WALK, "getragen (Lidar bewegt)")):
        if not os.path.exists(path):
            out.append(f"{label}: Datei fehlt")
            continue
        revs = capture_revolutions(path)
        est, res = run_offline(revs, mount_height=H_MOUNT)
        tilt = [r for r in res if r["phase"] == "kippen"]
        sent = [r for r in tilt if r["send"]]
        phis = np.array([max(abs(r["phi0"]), abs(r["phi1"])) for r in sent]) if sent else np.zeros(0)
        est_all = np.array([abs(r["phi"]) for r in tilt if r.get("phi") is not None])
        pmax = float(phis.max()) if len(phis) else 0.0
        check(pmax < 3.0, f"{label}: Kippung erfunden (max {pmax:.1f} Grad in gesendeten Umdrehungen)")
        out.append(f"{label}: {len(revs)} Umdrehungen, Startphase {len(res) - len(tilt)}, danach gesendet "
                   f"{len(sent)}/{len(tilt)}, |phi| gesendet max {phis.max() if len(phis) else 0:.1f} Grad, "
                   f"Schaetzung aller Umdrehungen median {np.median(est_all) if len(est_all) else 0:.1f} Grad "
                   f"(Startphase neu begonnen: {est._start_restarts}x)")
        if label.startswith("Tisch"):
            check(est.model is not None, "Tisch: kein Raummodell")
            check(len(est_all) and np.median(est_all) < 2.0, "Tisch: Median der Schaetzung nicht ~0")
    return "; ".join(out)


def plane_lines(revs):
    """Je Umdrehung Abstand der waagrechten Linien hinter (y < 0) und vor (y > 0) dem Lidar im Streifen
    |x| < 0,4 m (Median). Zwei waagrechte Ebenen im Abstand db unter / df ueber dem Sensor erscheinen bei
    Kippwinkel phi bei db / sin(phi) bzw. df / sin(phi): ihr Verhaeltnis bleibt beim Kippen gleich."""
    out = []
    for t, _, a, d in revs:
        ar = np.radians(np.asarray(a, float))
        dd = np.asarray(d, float) / 1000.0
        x, y = dd * np.sin(ar), dd * np.cos(ar)
        m = np.abs(x) < 0.4
        b = y[m & (y < -0.25)]
        f = y[m & (y > 0.25)]
        out.append((t, -np.median(b) if len(b) > 3 else np.nan, np.median(f) if len(f) > 3 else np.nan))
    return np.array(out)


def test_real_hand():
    """Echte Freihand-Aufnahme (kein Scharnier, ~20-30 cm ueber einer Tischplatte): was geht, was nicht."""
    if not os.path.exists(HAND):
        return "captures/hand/scan_20261205_122053.csv fehlt - uebersprungen"
    revs = capture_revolutions(HAND)
    t0 = revs[0][0]
    L = plane_lines(revs)
    late = L[(L[:, 0] - t0 > 9) & np.isfinite(L[:, 1]) & np.isfinite(L[:, 2])]
    ratio = late[:, 2] / late[:, 1]
    lines = [f"{len(revs)} Umdrehungen; Linie hinten {L[-1, 1]:.2f} m / vorne {L[-1, 2]:.2f} m am Ende, Verhaeltnis "
             f"vorne/hinten ab 9 s {np.median(ratio):.1f} (+-{np.std(ratio):.1f}) -> zwei waagrechte Ebenen"]
    traj = {}
    for label, kw in (("Standard (h 0.78, lernt)", {"mount_height": 0.78}),
                      ("h 0.15 fest", {"mount_height": 0.15, "fixed_height": True}),
                      ("h 0.20 fest", {"mount_height": 0.20, "fixed_height": True}),
                      ("h 0.25 fest", {"mount_height": 0.25, "fixed_height": True}),
                      ("h 0.30 fest", {"mount_height": 0.30, "fixed_height": True})):
        est, res = run_offline(revs, **kw)
        k = [r for r in res if r["phase"] == "kippen" and r.get("phi") is not None]
        sent = [r for r in k if r["send"]]
        inl = np.median([r["inlier"] for r in k]) if k else float("nan")
        ph = np.array([r["phi"] for r in k])
        traj[label] = ([r["t_end"] - t0 for r in k], ph, [r["send"] for r in k])
        lines.append(f"{label}: gesendet {len(sent)}/{len(k)}, erklaert median {inl:.2f}, phi bei 10/14/17 s "
                     + "/".join(f"{ph[np.argmin(np.abs(np.array(traj[label][0]) - tq))]:.0f}" for tq in (10, 14, 17))
                     + f" Grad")
    PLOT["real"] = (L, t0, traj)
    for ln in lines:
        print("   " + ln, flush=True)
    return "Freihand-Aufnahme ausgewertet (siehe Zeilen oben)"


# --- (f) senkrechter Freihand-Start (experimentell) ---------------------------------------------
def test_vertical(fast):
    """--start vertical: Nase senkrecht nach unten still, dann freihaendig hoch (bis waagrecht / +90) und
    zurueck; Bediener hinter dem Lidar, Lidar-0-Grad zufaellig verdreht, Hoehe wandert (Freihand)."""
    cases = []
    for wn in ("office", "house"):
        w = load_world(wn)
        for k, pose in enumerate(free_poses(w, 2 if fast else 4, np.random.default_rng(7))):
            cases.append((f"{wn} #{k}", w, pose, 10 + k, (37.0 + 101.0 * k) % 360.0))
    lines, startok, pooled = [], 0, []
    for name, w, pose, seed, off in cases:
        for hw in ((0.0,) if fast else (0.0, 0.05)):
            sim = HandSim(w, pose=pose, mount_height=1.0, seed=seed, table=False, person_behind=True,
                          height_wobble=hw, shift_wobble=0.03 if hw else 0.0, angle_offset=off,
                          motion_kw=dict(length=50.0, start=5.0, vertical=True))
            est = HandTiltEstimator(mount_height=1.0, start="vertical", start_time=4.0)
            truth, res = {}, []
            while sim.next_end() < 45.0:
                rv, tr = sim.next_revolution()
                truth[rv.seq] = tr
                res += est.process(rv.t_end, rv.period, rv.angle_deg, rv.dist_mm, key=rv.seq)
            res += est.flush()
            v = est.vinfo or {}
            ok_start = (bool(v) and abs(((v["axis_deg"] - off + 180) % 360) - 180) < 2.0
                        and abs(v["h"] - 1.0) < 0.08 and v.get("H") and abs(v["H"] - w.wall_height) < 0.08)
            startok += ok_start
            mv = [r for r in res if r["phase"] == "kippen" and truth[r["key"]]["moving"]]
            em = np.array([abs(r["phi"] - truth[r["key"]]["phi_mid"]) for r in mv if r["send"]])
            pooled.append(em)
            st = (f"{name} Hoehe+-{hw * 100:.0f}cm: Start {'ok' if ok_start else 'FALSCH'} (Achse {v.get('axis_deg', 0):.0f}/"
                  f"{off:.0f} Grad, h {v.get('h', 0):.2f}, H {v.get('H') or 0:.2f}/{w.wall_height:.2f}) gesendet "
                  f"{len(em)}/{len(mv)}, Fehler med {np.median(em) if len(em) else float('nan'):.2f} 95% "
                  f"{np.percentile(em, 95) if len(em) else float('nan'):.1f} max {em.max() if len(em) else float('nan'):.0f}")
            print("   " + st, flush=True)
            lines.append(st)
    em = np.concatenate(pooled)
    check(startok >= 0.75 * len(lines), f"Startphase (Achse/h/H) nur {startok}/{len(lines)} richtig")
    return (f"{len(lines)} Laeufe: Startphase richtig {startok}/{len(lines)}; Winkelfehler zusammen median "
            f"{np.median(em):.2f}, 95% {np.percentile(em, 95):.1f}, Anteil > 10 Grad {np.mean(em > 10) * 100:.0f}% "
            f"(experimentell)")


# --- (d) Empfindlichkeit -------------------------------------------------------------------------
def test_sensitivity(fast):
    office = load_world("office")
    house = load_world("house")
    po = free_poses(office, 3, np.random.default_rng(7))[2]
    ph = free_poses(house, 4, np.random.default_rng(7))[3]
    halle = box_world("halle", 24.0, 18.0, 6.0, (12.0, 9.0, 0.3))
    halle_hoch = box_world("halle_hoch", 24.0, 18.0, 14.0, (12.0, 9.0, 0.3))
    flur = box_world("flur", 20.0, 1.8, 2.5, (10.0, 0.9, 0.0))
    cases = [
        ("Bestwert ohne Zittern/Wackeln", office, po, {}, {}, {"tremor": 0.0, "wobble": 0.0}),
        ("Hoehe +5 cm falsch", office, po, {"mount_height": H_MOUNT + 0.05}, {}, {}),
        ("Hoehe -5 cm falsch", office, po, {"mount_height": H_MOUNT - 0.05}, {}, {}),
        ("Achsversatz 4 cm unber.", office, po, {}, {"offset": (0.0, 0.03, 0.045)}, {}),
        ("Achsversatz angegeben", office, po, {"lidar_offset": (0.0, 0.03, 0.045)}, {"offset": (0.0, 0.03, 0.045)}, {}),
        ("zu schnell 150 G/s", office, po, {}, {}, {"speed": (100.0, 150.0)}),
        ("house zu schnell 150 G/s", house, ph, {}, {}, {"speed": (100.0, 150.0)}),
        ("Halle 24x18, Decke 6 m", halle, halle.spawns[0], {}, {"person": True}, {}),
        ("Halle, Decke 14 m (ausser R.)", halle_hoch, halle_hoch.spawns[0], {}, {}, {}),
        ("Flur 1,8 m, Achse laengs", flur, (10.0, 0.9, 0.0), {}, {"person": False}, {}),
        ("Flur 1,8 m, Achse quer", flur, (10.0, 0.95, -math.pi / 2), {}, {"person": False}, {}),
        ("Decke bekannt (--ceiling)", office, po, {"ceiling": 2.6}, {}, {}),
    ]
    if fast:
        cases = cases[:6]
    lines = []
    for name, w, pose, ekw, skw, mkw in cases:
        try:
            r = run_scenario(w, pose, 31, dur=30.0, est_kw=ekw, sim_kw=skw, motion_kw=mkw)
        except Exception as e:      # Szenario selbst kaputt -> Test schlaegt fehl
            raise AssertionError(f"{name}: {type(e).__name__}: {e}")
        st = r["stats"]
        print("   " + fmt(name, st), flush=True)
        lines.append((name, st))
    PLOT["table_d"] = lines
    return f"{len(lines)} Faelle (Tabelle oben)"


# --- (e) Ende-zu-Ende mit Server -------------------------------------------------------------
def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def get_json(base, path):
    with urllib.request.urlopen(base + path, timeout=5) as r:
        return json.loads(r.read())


def test_server(dur=25.0):
    port = free_port()
    base = f"http://127.0.0.1:{port}"
    srv = subprocess.Popen([sys.executable, os.path.join(HERE, "fleet_server.py"), "--port", str(port),
                            "--engines", "2d,3d", "--status", "0", "--quiet"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, cwd=HERE)
    try:
        for _ in range(100):
            try:
                get_json(base, "/api/state")
                break
            except OSError:
                time.sleep(0.1)
        cli = subprocess.run([sys.executable, os.path.join(HERE, "fleet_client.py"), "hand3d", "--name", "H",
                              "--sim", "office", "--seed", "2", "--duration", str(dur), "--server", base, "--quiet"],
                             capture_output=True, text=True, timeout=dur + 60, cwd=HERE)
        check(cli.returncode == 0, f"fleet_client: {cli.stderr[-500:]}")
        time.sleep(2.5)                                  # Karte wird je Sekunde neu gebaut
        m3 = get_json(base, "/api/map?engine=3d")
        st = get_json(base, "/api/state")
        ag = [a for a in st["agents"] if a["name"] == "H"]
        check(ag, "Kraft H fehlt in /api/state")
        a = ag[0]
        check(a["kind"] == "scan3d" and a["source"] == "hand3d", f"kind/source {a['kind']}/{a['source']}")
        check(m3["count"] > 5000, f"3D-Punkte {m3['count']}")
        b = m3["bounds"]
        p = m3["agents"]["H"]["pose"]
        check(p is not None and math.hypot(p[0], p[1]) < 0.1, f"3D-Pose {p}")
        with urllib.request.urlopen(base + "/api/3d/points.bin", timeout=5) as r:
            pts = np.frombuffer(r.read(), "<f4").reshape(-1, 3)
        z1, z99 = np.percentile(pts[:, 2], [0.5, 99.5])
        check(-0.1 < z1 < 0.1 and 2.5 < z99 < 2.7, f"z 0,5..99,5 % {z1:.2f}..{z99:.2f} (Boden 0, Decke 2,6)")
        extra = f", z 0,5-99,5 % {z1:.2f}..{z99:.2f} m (Extremwerte {b[2]:.2f}..{b[5]:.2f})"
        if len(pts):
            al = st.get("sim", {}).get("align", {}).get("office")
            extra += f", points.bin {len(pts)} Punkte"
            if al and al.get("aligned"):
                extra += f", Sim-Ausrichtung rms {al['rms_m']:.3f} m"
        return (f"Server {base}: 3D {m3['count']} Punkte, 3D-Pose "
                f"({p[0]:.3f}, {p[1]:.3f}, {math.degrees(p[2]):.1f} Grad), Zustand {a['state']}, "
                f"Gelenke zuletzt {a.get('joints')}, truth_error {a.get('truth_error_m')} m{extra}")
    finally:
        srv.terminate()
        try:
            srv.wait(5)
        except subprocess.TimeoutExpired:
            srv.kill()


# --- Grafik ---------------------------------------------------------------------------------------
def plot(path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return "matplotlib fehlt - keine Grafik"
    fig = plt.figure(figsize=(14, 9))
    r = PLOT.get("plot")
    if r is not None:
        ax = fig.add_subplot(2, 1, 1)
        tt = np.array([r["truth"][k]["t_end"] for k in sorted(r["truth"])])
        pt = np.array([r["truth"][k]["phi_mid"] for k in sorted(r["truth"])])
        ax.plot(tt, pt, color="#888888", lw=1.5, label="wahr")
        sent = [x for x in r["results"] if x["phase"] == "kippen" and x["send"]]
        uns = [x for x in r["results"] if x["phase"] == "kippen" and not x["send"] and x.get("phi") is not None]
        ax.plot([x["t_end"] for x in sent], [x["phi"] for x in sent], ".", ms=4, color="#1f77b4", label="geschaetzt, gesendet")
        ax.plot([x["t_end"] for x in uns], [x["phi"] for x in uns], "x", ms=4, color="#d62728", label="unsicher, nicht gesendet")
        ax.set_xlabel("Zeit (s)")
        ax.set_ylabel("Kippwinkel (Grad)")
        ax.set_title("Handkippen: Kippwinkel aus den Scandaten (Simulation office)")
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)
    c = PLOT.get("cloud")
    if c is not None:
        pw, d, sim = c
        x, y, th = sim.pose
        local = (pw[:, :2] - (x, y)) @ np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        ax2 = fig.add_subplot(2, 2, 3)
        sel = np.abs(local[:, 0]) < 0.3
        sc = ax2.scatter(local[sel, 1], pw[sel, 2], c=np.minimum(d[sel] * 100, 10), s=2, cmap="viridis")
        ax2.set_aspect("equal")
        ax2.set_xlabel("vorne (m)")
        ax2.set_ylabel("Hoehe (m)")
        ax2.set_title("Schnitt |x| < 0,3 m durch die Punktwolke (Farbe: Fehler cm)")
        fig.colorbar(sc, ax=ax2, fraction=0.03)
        ax3 = fig.add_subplot(2, 2, 4)
        sc = ax3.scatter(local[:, 0], local[:, 1], c=pw[:, 2], s=1, cmap="plasma")
        ax3.set_aspect("equal")
        ax3.set_xlabel("rechts (m)")
        ax3.set_ylabel("vorne (m)")
        ax3.set_title("Draufsicht (Farbe: Hoehe m)")
        fig.colorbar(sc, ax=ax3, fraction=0.03)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    msg = f"Grafik {os.path.relpath(path, HERE)}"
    if "real" in PLOT:
        L, t0, traj = PLOT["real"]
        fig, ax = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
        ax[0].plot(L[:, 0] - t0, L[:, 1], ".", ms=3, label="Linie hinten (Ebene unter dem Sensor)")
        ax[0].plot(L[:, 0] - t0, L[:, 2], ".", ms=3, label="Linie vorne (Ebene ueber dem Sensor)")
        ax[0].set_yscale("log")
        ax[0].set_ylabel("Abstand im Lidar (m)")
        ax[0].legend(fontsize=8)
        ax[0].grid(alpha=0.3)
        ax[0].set_title("Echte Freihand-Aufnahme captures/hand/scan_20261205_122053.csv")
        for label, (tt, ph, sd) in traj.items():
            ax[1].plot(tt, ph, ".-", ms=3, lw=0.5, label=label)
        ax[1].set_ylabel("geschaetzter Kippwinkel (Grad)")
        ax[1].set_xlabel("Zeit (s)")
        ax[1].set_ylim(-10, 190)
        ax[1].grid(alpha=0.3)
        ax[1].legend(fontsize=8)
        p2 = os.path.join(os.path.dirname(path), "hand3d_real.png")
        fig.tight_layout()
        fig.savefig(p2, dpi=90)
        msg += f", {os.path.relpath(p2, HERE)}"
    return msg


# --- Ablauf ---------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fast", action="store_true")
    ap.add_argument("--no-server", action="store_true")
    ap.add_argument("--plot", default=os.path.join(HERE, "captures", "hand3d_test.png"))
    a = ap.parse_args()
    tests = [("(a) Schaetzer gegen Sim-Wahrheit", lambda: test_estimator(a.fast)),
             ("(b) Punktwolke Ende-zu-Ende", lambda: test_cloud(a.fast)),
             ("(c) Echtdaten waagrecht", test_real),
             ("(c2) Echtdaten Freihand-Kippen", test_real_hand),
             ("(d) Empfindlichkeit", lambda: test_sensitivity(a.fast)),
             ("(f) senkrechter Freihand-Start", lambda: test_vertical(a.fast))]
    if not (a.fast or a.no_server):
        tests.append(("(e) Server + fleet_client hand3d", test_server))
    ok = True
    t_all = time.perf_counter()
    for name, fn in tests:
        print(f"== {name}", flush=True)
        t0 = time.perf_counter()
        try:
            msg = fn()
            print(f"   OK ({time.perf_counter() - t0:.0f} s): {msg}", flush=True)
        except Exception as e:
            ok = False
            print(f"   FEHLER: {type(e).__name__}: {e}", flush=True)
            traceback.print_exc()
    try:
        print("== " + plot(a.plot))
    except Exception as e:
        print(f"== Grafik fehlgeschlagen: {e}")
    print(f"{'ALLES OK' if ok else 'FEHLER'} ({time.perf_counter() - t_all:.0f} s, Python {sys.version.split()[0]}, "
          f"numpy {np.__version__})")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
