#!/usr/bin/env python3
"""Tests des 3D-Moduls ohne Hardware und ohne Server.

    python3 test_3d.py                 # WSL/Linux
    py -3.13 test_3d.py                # Windows
    python3 test_3d.py --fast          # ohne die Echtzeit-Tests (live3d --fake, serielles Protokoll)

Geprueft:
  Kinematik      Lage einzelner Strahlen bei bekannten Gelenkwinkeln / Posen
  Sweeps         Muster, Firmware-Befehle, SimMotors-Grenzen, Linearitaet je Lidar-Umdrehung
  Sim3D          Strahlen gegen analytische Abstaende in einem Quader (+ Innenwand)
  Map3DEngine    synthetische scan3d-Umdrehungen eines Raums 6 x 4 x 2,5 m (zwei Kraefte, Rauschen)
                 -> Punktwolke liegt auf Waenden/Boden/Decke; Ende-zu-Ende ueber Sim3D + JSON + Scan
  live3d         --fake Aufnahme + --motors sim liefert gueltige Revolutions mit joints
  Seriell        Zeilenparser, Pruefsumme, Uhrabgleich (inkl. millis()-Ueberlauf), SerialMotors gegen
                 einen nachgebauten Controller (Fake-Serial)
Optional: Vorschau der Punktwolke nach captures/test_3d.png (matplotlib).
"""
import argparse
import os
import queue
import random
import sys
import time
import traceback

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from fleet import kinematics as kin                                  # noqa: E402
from fleet import motors as M                                        # noqa: E402
from fleet.engines.map3d import Map3DEngine                          # noqa: E402
from fleet.protocol import Scan, parse_message, parse_scan_entry, revolution_to_json, Revolution   # noqa: E402
from fleet.sim.scan3d import Sim3D, add_args as sim3d_args, cast_extruded   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOM = (6.0, 4.0, 2.5)
RESULTS = []
PREVIEW = {}


def check(cond, text):
    if not cond:
        raise AssertionError(text)


class BoxWorld:
    """Mini-Welt (Duck-Typing wie fleet.sim.world.World)."""

    def __init__(self, w=ROOM[0], d=ROOM[1], h=ROOM[2], extra=()):
        self.name = "box"
        seg = [(0, 0, w, 0), (w, 0, w, d), (w, d, 0, d), (0, d, 0, 0)] + list(extra)
        self.segments = np.array(seg, float)
        self.wall_height = h
        self.bounds = (0.0, 0.0, w, d)


def box_distance(o, d, size=ROOM):
    """Analytisch: Abstand vom Inneren eines achsparallelen Quaders [0,size] bis zur Wand."""
    lo, hi = np.zeros(3), np.asarray(size, float)
    with np.errstate(divide="ignore", invalid="ignore"):
        t_hi = np.where(d > 0, (hi - o) / d, np.inf)
        t_lo = np.where(d < 0, (lo - o) / d, np.inf)
    return np.minimum(t_hi, t_lo).min(axis=1)


def sim_args(argv):
    p = argparse.ArgumentParser()
    sim3d_args(p)
    return p.parse_args(argv)


def c1_angles(rng, n=505):
    start = rng.uniform(0, 360)
    return (start + np.arange(n) * 360.0 / (n + 0.5) + rng.normal(0, 0.02, n)) % 360.0


# --- Kinematik ------------------------------------------------------------------------------
def test_kinematics():
    m = kin.normalize_mount({"height": 1.2})
    bp = lambda a, d, j1, j2: kin.body_points(m, [a], [d], j1, j2)[0]   # noqa: E731
    np.testing.assert_allclose(bp(0, 2, 0, 0), [0, 2, 1.2], atol=1e-12)      # vorne
    np.testing.assert_allclose(bp(90, 2, 0, 0), [2, 0, 1.2], atol=1e-12)     # rechts (im Uhrzeigersinn)
    np.testing.assert_allclose(bp(0, 1, 0, 90), [0, 0, 2.2], atol=1e-12)     # Nase hoch -> oben
    np.testing.assert_allclose(bp(180, 1, 0, 90), [0, 0, 0.2], atol=1e-12)   # hinten -> unten
    np.testing.assert_allclose(bp(90, 1, 0, 90), [1, 0, 1.2], atol=1e-12)    # Kippachse x bleibt
    np.testing.assert_allclose(bp(0, 1, 90, 0), [-1, 0, 1.2], atol=1e-12)    # pan 90 = nach links
    np.testing.assert_allclose(bp(0, 1, 90, 90), [0, 0, 2.2], atol=1e-12)
    m2 = kin.normalize_mount({"height": 1.0, "lidar_offset": [0, 0.05, 0.1]})
    np.testing.assert_allclose(kin.body_points(m2, [0], [1], 0, 90)[0], [0, -0.1, 2.05], atol=1e-12)
    w = kin.world_points((1.0, 2.0, np.pi / 2), np.array([[0.0, 1.0, 0.5]]))[0]
    np.testing.assert_allclose(w, [0.0, 2.0, 0.5], atol=1e-12)
    check(kin.is_horizontal(m, 30, 0) and kin.is_horizontal(m, 0, 180) and not kin.is_horizontal(m, 0, 90),
          "is_horizontal")
    np.testing.assert_allclose(kin.horizontal_angles(m, [0, 90], 0, 180), [180, 90], atol=1e-9)
    # Kugel: roll180 ueber eine Halbperiode trifft alle Richtungen (Raster 10 Grad)
    a = np.repeat(np.arange(0, 360, 1.0), 181)
    j2 = np.tile(np.arange(0, 181, 1.0), 360)
    d = kin.body_points(m, a, np.ones_like(a), np.zeros_like(a), j2)
    d[:, 2] -= 1.2
    el = np.degrees(np.arcsin(np.clip(d[:, 2], -1, 1)))
    az = np.degrees(np.arctan2(d[:, 0], d[:, 1])) % 360
    cells = set(zip((el // 10).astype(int).tolist(), (az // 10).astype(int).tolist()))
    check(len(cells) >= 18 * 36 - 2, f"roll180 deckt nicht die Kugel ab ({len(cells)} Zellen)")
    return "Einzelstrahlen, Offset, Pose, Waagrecht-Erkennung, roll180 deckt Kugel ab"


# --- Sweeps / SimMotors ---------------------------------------------------------------------
def test_sweeps():
    check(M.tri(0, 4, -1, 1) == -1 and M.tri(1, 4, -1, 1) == 0 and M.tri(2, 4, -1, 1) == 1 and M.tri(3, 4, -1, 1) == 0,
          "tri")
    s = M.Sweep("roll180")
    check(s.at(0) == (0, 0) and abs(s.at(6)[1] - 180) < 1e-9 and abs(s.at(3)[1] - 90) < 1e-9, "roll180")
    check(s.command() == "S TILT 0.00 0.00 180.00 12.000", s.command())
    check(M.Sweep("fixed", pan=10, tilt=5).command() == "M 10.00 5.00", "fixed")
    check(M.Sweep("pan_tilt").command().startswith("S RASTER -90.00 90.00 -45.00 45.00 4.000 40.000"), "raster")
    check(M.Sweep("spin", period=3).at(4.5) == (0.0, 540.0), "spin ungefaltet")
    check(abs(M.Sweep("tilt").speeds()[1] - 30) < 1e-9, "speeds")
    a = sim_args(["--sweep", "tilt", "--tilt-min", "-20", "--tilt-max", "70", "--sweep-period", "3"])
    sw = M.sweep_from_args(a)
    check(sw.params == {"pan": 0.0, "tilt_min": -20.0, "tilt_max": 70.0, "period": 3.0}, str(sw.params))
    for bad in (dict(name="xyz"), dict(name="tilt", period=0), dict(name="tilt", foo=1)):
        try:
            M.Sweep(**bad)
            raise AssertionError(f"Sweep {bad} haette abgelehnt werden muessen")
        except ValueError:
            pass

    lines = []
    for name, period in (("roll180", 12.0), ("tilt", 6.0), ("pan_tilt", 4.0)):
        sw = M.Sweep(name, period=period)
        mot = M.SimMotors(vmax=300, amax=1500, clock=None)
        mot.start_sweep(sw, snap=True)
        mot.angles_at(0.0)                               # Zeit 0 des Musters
        T = 0.1
        devs, track = [], []
        vmax_seen = 0.0
        for k in range(1, 600):                          # 60 s Umdrehungen zu 0,1 s
            t0, t1 = k * T + 0.037, (k + 1) * T + 0.037  # Phase absichtlich nicht ausgerichtet
            j0, j1 = np.array(mot.angles_at(t0)), np.array(mot.angles_at(t1))
            for f in (0.25, 0.5, 0.75):
                jm = np.array(mot.angles_at(t0 + f * T))
                devs.append(np.abs(jm - (j0 + f * (j1 - j0))).max())
            if k > 10:
                track.append(np.abs(np.array(sw.at(t1)) - j1).max())
            vmax_seen = max(vmax_seen, np.abs(j1 - j0).max() / T)
        devs = np.array(devs)
        lines.append(f"{name}: Abweichung von linear je Umdrehung Median {np.median(devs):.4f}, "
                     f"99% {np.percentile(devs, 99):.3f}, max {devs.max():.3f} Grad; "
                     f"Folgefehler max {max(track):.3f} Grad")
        # an einem Umkehrpunkt innerhalb einer Umdrehung ist ein Knick unvermeidbar: hoechstens v*T/2
        check(np.median(devs) < 0.01 and devs.max() < 0.5 * max(sw.speeds()) * T + 0.3, lines[-1])
        check(max(track) < 2.0, f"{name}: Folgefehler {max(track):.2f} Grad")
        check(vmax_seen <= 300 + 1e-6, "vmax ueberschritten")
    # Grenzen und Rampe: Sprung 0 -> 90 mit v=100, a=400 dauert >= 0.9 + 0.25 s, ohne Ueberschwingen
    mot = M.SimMotors(vmax=100, amax=400, clock=None, limits=((-10, 10), (-90, 90)))
    mot.angles_at(0.0)
    mot.set_target(50, 120, t=0.0)
    traj = np.array([mot.angles_at(t) for t in np.arange(0, 2.5, 0.01)])
    check(np.abs(traj[:, 0]).max() <= 10 + 1e-9 and traj[:, 1].max() <= 90 + 1e-9, "Grenzen")
    check(traj[100, 1] < 90 - 1 and abs(traj[-1, 1] - 90) < 0.01, f"Rampe {traj[100, 1]:.2f} {traj[-1, 1]:.2f}")
    v = np.diff(traj[:, 1]) / 0.01
    check(v.max() <= 100 + 1e-6 and np.abs(np.diff(v)).max() / 0.01 <= 400 * 1.05, "v/a-Grenze")
    return "; ".join(lines)


# --- Sim3D ----------------------------------------------------------------------------------
def test_sim3d_rays():
    rng = np.random.default_rng(1)
    world = BoxWorld()
    n = 20000
    o = np.c_[rng.uniform(0.3, 5.7, n), rng.uniform(0.3, 3.7, n), rng.uniform(0.2, 2.3, n)]
    d = rng.normal(size=(n, 3))
    d /= np.linalg.norm(d, axis=1)[:, None]
    got, cos_inc = cast_extruded(world.segments, world.wall_height, o, d)
    ref = box_distance(o, d)
    err = np.abs(got - ref).max()
    check(err < 1e-9, f"Quader: max Fehler {err}")
    check(np.all((cos_inc >= 0) & (cos_inc <= 1)), "cos_inc")

    # Innenwand x=1, y 1..3: blockiert nur innerhalb ihrer Laenge
    w2 = BoxWorld(extra=[(1, 1, 1, 3)])
    o2 = np.array([[3, 2, 1.0], [3, 3.5, 1.0], [3, 2, 0.5]])
    d2 = np.array([[-1, 0, 0], [-1, 0, 0], [-0.8, 0, 0.6]])
    g2, c2 = cast_extruded(w2.segments, 2.5, o2, d2)
    np.testing.assert_allclose(g2, [2.0, 3.0, 2.5], atol=1e-12)
    np.testing.assert_allclose(c2, [1.0, 1.0, 0.8], atol=1e-12)

    # Sim3D.revolution: fest gekippt 90 Grad, Kraft bei (3, 2), Blick +y
    sim = Sim3D(world, sim_args(["--sweep", "fixed", "--tilt", "90", "--mount-height", "1.2"]))
    ang = np.array([0.0, 90.0, 180.0, 270.0])
    t = np.array([0.0, 0.025, 0.05, 0.075])
    dist, j0, j1 = sim.revolution(ang, t, np.tile([3.0, 2.0, 0.0], (4, 1)))
    np.testing.assert_allclose(dist, [1.3, 3.0, 1.2, 3.0], atol=1e-9)
    check(np.allclose(j0, (0, 90)) and np.allclose(j1, (0, 90)), f"joints {j0} {j1}")

    # volle Umdrehungen mit Sweep gegen die analytische Loesung (wahre Gelenke je Punkt)
    sim = Sim3D(world, sim_args(["--sweep", "pan_tilt", "--sweep-period", "2", "--pan-period", "7"]))
    from fleet.protocol import point_times
    errs, t_ms = [], []
    for k in range(40):
        a = c1_angles(rng)
        tp = point_times(a, 0.1 * (k + 1), 0.1)
        pose = np.array([2.0 + 0.02 * k, 1.5, 0.3 + 0.01 * k])
        poses = np.tile(pose, (len(a), 1))
        t1 = time.perf_counter()
        dist, j0, j1 = sim.revolution(a, tp, poses)
        t_ms.append((time.perf_counter() - t1) * 1000)
        jj = np.array([sim.joints_at(tt) for tt in tp])
        ow, dw = sim.rays(a, jj[:, 0], jj[:, 1], poses)
        errs.append(np.abs(dist - box_distance(ow, dw)).max())
        if k:
            check(np.allclose(j0, jprev, atol=1e-6), "joints0 != joints1 der vorigen Umdrehung")
        jprev = j1
    check(max(errs) < 1e-9, f"Sweep-Strahlen: {max(errs)}")
    return (f"20000 Zufallsstrahlen max Fehler {err:.1e} m, Innenwand/Kanten ok, fest 90 Grad exakt, "
            f"40 Sweep-Umdrehungen exakt, {np.mean(t_ms):.2f} ms je Umdrehung (4 Segmente)")


def test_sim3d_table_door():
    """segment_z (niedrige Hindernisse, Tuersturz) und tops (Tischplatte) aus der Welt."""
    table = [(1.0, 1.0, 2.0, 1.0), (2.0, 1.0, 2.0, 1.6), (2.0, 1.6, 1.0, 1.6), (1.0, 1.6, 1.0, 1.0)]
    wall = [(4.0, 0.0, 4.0, 1.5), (4.0, 2.5, 4.0, 4.0)]
    lintel = [(4.0, 1.5, 4.0, 2.5)]
    w = BoxWorld(extra=table + wall + lintel)
    w.segment_z = np.array([(0, 2.5)] * 4 + [(0, 0.75)] * 4 + [(0, 2.5)] * 2 + [(2.0, 2.5)])
    w.tops = [([(1.0, 1.0), (2.0, 1.0), (2.0, 1.6), (1.0, 1.6)], 0.75)]
    o = np.array([[1.5, 1.3, 1.2], [0.5, 1.3, 0.5], [0.5, 1.3, 1.2], [3.0, 2.0, 1.2], [3.0, 2.0, 2.2],
                  [2.5, 1.3, 0.75 + 0.6]])
    d = np.array([[0, 0, -1.0], [1.0, 0, 0], [1.0, 0, 0], [1.0, 0, 0], [1.0, 0, 0], [-0.6, 0, -0.8]])
    ref = [0.45,   # senkrecht auf die Tischplatte
           0.5,    # unter der Platte gegen die Tischkante (z 0..0.75)
           3.5,    # ueber den Tisch hinweg bis zur Wand x=4
           3.0,    # durch die Tuer (Sturz erst ab 2,0 m) bis zur Aussenwand
           1.0,    # in Sturzhoehe gegen den Sturz
           0.5 / 0.6]   # schraeg von oben: Ebene z=0,75 erst bei x=2,05 (neben der Platte) ->
    #                  vorher Tischkante x=2,0 bei s=0,833, z=0,683
    sim = Sim3D(w, sim_args(["--sweep", "fixed"]))
    got, cos_inc = cast_extruded(w.segments, 2.5, o, d, segment_z=sim.segment_z, tops=sim.tops)
    np.testing.assert_allclose(got, ref, atol=1e-9)
    np.testing.assert_allclose(cos_inc[[0, 1, 5]], [1.0, 1.0, 0.6], atol=1e-9)
    # ueber Sim3D.revolution: fest 90 Grad gekippt ueber dem Tisch -> unten Platte, oben Decke
    sim = Sim3D(w, sim_args(["--sweep", "fixed", "--tilt", "90", "--mount-height", "1.2"]))
    dist, _, _ = sim.revolution(np.array([0.0, 180.0]), np.array([0.0, 0.05]), np.tile([1.5, 1.3, 0.0], (2, 1)))
    np.testing.assert_allclose(dist, [1.3, 0.45], atol=1e-9)
    # Welt ohne segment_z/tops -> raumhohe Waende (getattr-Rueckfall)
    w2 = BoxWorld(extra=table)
    sim2 = Sim3D(w2, sim_args(["--sweep", "fixed"]))
    g2, _ = cast_extruded(w2.segments, 2.5, o[2:3], d[2:3], segment_z=sim2.segment_z, tops=sim2.tops)
    check(sim2.segment_z is None and sim2.tops == [] and abs(g2[0] - 0.5) < 1e-9, "Rueckfall raumhohe Waende")
    return "Tischplatte (top 0,75), Tischkante, ueber den Tisch, Tuer unter dem Sturz, Sturz, schraeg, Rueckfall ohne Felder"


# --- Map3DEngine ----------------------------------------------------------------------------
def face_error(p, size=ROOM):
    """Abstand jedes Punkts zur naechsten Flaeche des Raums (Punkte ausserhalb: Abstand nach aussen)."""
    lo, hi = np.zeros(3), np.asarray(size)
    inside = np.minimum(p - lo, hi - p)                       # (N,3), negativ = ausserhalb
    out = np.maximum(0, -inside).max(1)
    return np.where(out > 0, out, np.abs(inside).min(1)), np.abs(inside).argmin(1), (p - lo < hi - p)


def synth_scans(rng, agent, pose, mount, sweep, n_revs, noise_mm=10.0, t0=100.0):
    """scan3d-Umdrehungen eines Raums (analytisch, Gelenke wie der Server sie interpoliert)."""
    out = []
    period = 0.1
    for k in range(n_revs):
        a = c1_angles(rng)
        t_end = t0 + (k + 1) * period
        j0 = sweep.at(t_end - period - t0)
        j1 = sweep.at(t_end - t0)
        probe = Scan(agent, "scan3d", k, t_end, period, a, np.ones_like(a), j0, j1, mount)
        jj = probe.joints
        o = kin.world_points(pose, kin.body_points(mount, a, np.zeros_like(a), jj[:, 0], jj[:, 1]))
        dirs = kin.world_points(pose, kin.body_points(mount, a, np.ones_like(a), jj[:, 0], jj[:, 1])) - o
        dist = box_distance(o, dirs) * 1000.0 + rng.normal(0, noise_mm, len(a))
        keep = rng.random(len(a)) > 0.05                    # Punkte ohne Echo fehlen
        s = Scan(agent, "scan3d", k, t_end, period, a[keep], dist[keep], j0, j1, mount)
        s.pose_hint = tuple(pose)
        out.append(s)
    return out


def test_map3d_box():
    rng = np.random.default_rng(7)
    eng = Map3DEngine()
    mA = kin.normalize_mount({"height": 1.2})
    mB = kin.normalize_mount({"height": 1.5, "lidar_offset": [0.0, 0.04, 0.06]})
    scans = (synth_scans(rng, "A", (2.5, 1.8, 0.4), mA, M.Sweep("roll180", period=12), 130)
             + synth_scans(rng, "B", (4.2, 2.6, -2.0), mB, M.Sweep("pan_tilt", period=3, pan_period=9), 130))
    times = []
    for s in scans:
        t1 = time.perf_counter()
        eng.process(s)
        times.append((time.perf_counter() - t1) * 1000)
    check(eng.map_version() == len(scans), "map_version")
    job = eng.map_copy()
    res = job.build()
    js, files, meta = res["json"], res["files"], res["meta"]
    for k in ("voxel", "count", "bounds", "points", "agents"):
        check(k in js, f"json ohne {k}")
    check(js["points"]["url"] == "{base}/points.bin?v={version}" and js["points"]["format"] == "float32-xyz-le",
          "points-Eintrag")
    data, ctype = files["points.bin"]
    check(ctype == "application/octet-stream", ctype)
    p = np.frombuffer(data, "<f4").reshape(-1, 3).astype(float)
    check(len(p) == js["count"] == js["points"]["count"] == meta["count"] and len(p) > 20000, f"count {len(p)}")
    check(set(js["agents"]) == {"A", "B"} and js["agents"]["A"]["scans"] == 130 and js["agents"]["B"]["height"] == 1.5,
          str(js["agents"]))
    st = eng.agent_states()
    check(st["A"]["state"] == "3D" and np.allclose(st["A"]["pose"], (2.5, 1.8, 0.4)), str(st["A"]))
    err, face, _ = face_error(p)
    b = np.array(js["bounds"])
    check(np.all(b[:3] > -0.05) and np.all(b[3:] < np.array(ROOM) + 0.05), f"bounds {b}")
    # Abdeckung: alle sechs Flaechen (x0, x6, y0, y4, z0, z2.5)
    side = np.argmin(np.c_[p[:, 0], ROOM[0] - p[:, 0], p[:, 1], ROOM[1] - p[:, 1], p[:, 2], ROOM[2] - p[:, 2]], 1)
    per_face = np.bincount(side, minlength=6)
    check(per_face.min() > 300, f"Flaechen nicht alle getroffen: {per_face}")
    check(err.max() < 0.05, f"max Fehler {err.max():.3f} m")
    check(np.mean(times) < 10 and np.percentile(times, 95) < 15, f"process {np.mean(times):.1f} ms")
    events = eng.new_events()
    check(len(events) == 2 and not eng.new_events(), "Ereignisse")
    eng.reset_agent("A")
    check("A" not in eng.agent_states() and eng.map_copy().build()["json"]["count"] == len(p), "reset_agent")
    PREVIEW["box"] = p
    # Fallback-Pose: ohne pose_hint letzte bekannte Pose
    eng2 = Map3DEngine()
    s = synth_scans(rng, "C", (1.0, 1.0, 0.0), mA, M.Sweep("roll180"), 2)
    eng2.process(s[0])
    s[1].pose_hint = None
    eng2.process(s[1])
    check(eng2.agent_states()["C"]["state"] == "3D-POSE-ALT", "Fallback-Pose")
    return (f"{len(p)} Punkte aus {len(scans)} Umdrehungen (2 Kraefte, Rauschen 1 cm), Fehler zur Flaeche "
            f"mittel {err.mean() * 100:.2f} cm, 99% {np.percentile(err, 99) * 100:.2f} cm, max {err.max() * 100:.2f} cm; "
            f"Punkte je Flaeche {per_face.tolist()}; process mittel {np.mean(times):.2f} ms, "
            f"max {np.max(times):.2f} ms; build {meta['build_ms']} ms, {meta['bytes'] / 1e6:.2f} MB")


def test_end_to_end_sim():
    """Sim3D (wahre, nicht ganz lineare Gelenke) -> Revolution -> JSON -> parse -> Scan -> Engine."""
    rng = np.random.default_rng(3)
    world = BoxWorld()
    sim = Sim3D(world, sim_args(["--sweep", "roll180", "--sweep-period", "8", "--mount-height", "1.3"]))
    head = parse_message({"agent": "S", "kind": "scan3d", "mount": sim.mount, "scans": [{}]})
    eng = Map3DEngine()
    from fleet.protocol import point_times
    pose = np.array([3.3, 2.1, 1.0])
    for k in range(90):
        a = c1_angles(rng)
        t_end = 0.1 * (k + 1)
        tp = point_times(a, t_end, 0.1)
        dist, j0, j1 = sim.revolution(a, tp, np.tile(pose, (len(a), 1)))
        mm = np.where(np.isfinite(dist), dist * 1000.0, 0.0)
        keep = mm > 0
        rev = Revolution(k + 1, t_end, 0.1, a[keep].tolist(), mm[keep].tolist(), j0, j1)
        e = parse_scan_entry(revolution_to_json(rev), "scan3d")
        s = Scan("S", "scan3d", e["seq"], e["t"], e["period"], e["angle"], e["dist"], e["joints0"], e["joints1"],
                 head["mount"])
        s.pose_hint = tuple(pose)
        eng.process(s)
    p = np.frombuffer(eng.map_copy().build()["files"]["points.bin"][0], "<f4").reshape(-1, 3).astype(float)
    err, _, _ = face_error(p)
    check(err.max() < 0.05, f"Ende-zu-Ende max Fehler {err.max():.3f} m")
    return (f"{len(p)} Punkte, Fehler zur Flaeche mittel {err.mean() * 100:.2f} cm, 99% "
            f"{np.percentile(err, 99) * 100:.2f} cm, max {err.max() * 100:.2f} cm (inkl. Umkehrpunkte, JSON-Rundung)")


def test_sim3d_office():
    """Wenn fleet.sim.world vorhanden: Sim3D in einer echten Sim-Welt + Engine, Punkte auf Waenden/Boden/Decke."""
    try:
        from fleet.sim.world import load_world
        world = load_world("office")
    except Exception as e:   # Sim-Modul (noch) nicht da
        return f"uebersprungen ({type(e).__name__}: {e})"
    rng = np.random.default_rng(5)
    sim = Sim3D(world, sim_args([]))
    eng = Map3DEngine()
    from fleet.protocol import point_times
    t_ms = []
    for name, sp in (("O1", world.spawns[0]), ("O2", world.spawns[-1])):
        pose = np.array(sp, float)
        for k in range(70):
            a = c1_angles(rng)
            tp = point_times(a, 0.1 * (k + 1), 0.1)
            t1 = time.perf_counter()
            dist, j0, j1 = sim.revolution(a, tp, np.tile(pose, (len(a), 1)))
            t_ms.append((time.perf_counter() - t1) * 1000)
            keep = np.isfinite(dist)
            s = Scan(name, "scan3d", k, 0.1 * (k + 1), 0.1, a[keep], dist[keep] * 1000, j0, j1, sim.mount)
            s.pose_hint = tuple(pose)
            eng.process(s)
    p = np.frombuffer(eng.map_copy().build()["files"]["points.bin"][0], "<f4").reshape(-1, 3).astype(float)
    seg = world.segments
    P, E = seg[:, :2], seg[:, 2:] - seg[:, :2]
    L2 = (E ** 2).sum(1)
    u = np.clip(((p[:, None, :2] - P[None]) * E[None]).sum(2) / L2[None], 0, 1)
    dxy = np.linalg.norm(p[:, None, :2] - (P[None] + u[..., None] * E[None]), axis=2).min(1)
    e = np.minimum(dxy, np.minimum(np.abs(p[:, 2]), np.abs(p[:, 2] - world.wall_height)))
    from fleet.sim.scan3d import points_in_polygon
    for poly, zt in getattr(world, "tops", None) or []:
        inside = points_in_polygon(p[:, 0], p[:, 1], poly)
        e = np.where(inside, np.minimum(e, np.abs(p[:, 2] - zt)), e)
    check(np.percentile(e, 99) < 0.05, f"office: 99% {np.percentile(e, 99):.3f} m")
    PREVIEW["office"] = p
    return (f"{len(world.segments)} Segmente (segment_z {'ja' if sim.segment_z is not None else 'nein'}, "
            f"{len(sim.tops)} tops), 2 Standorte, {len(p)} Punkte, Fehler 99% {np.percentile(e, 99) * 100:.2f} cm, "
            f"max {e.max() * 100:.2f} cm; Sim3D {np.mean(t_ms):.1f} ms je Umdrehung")


# --- live3d ---------------------------------------------------------------------------------
def test_live3d_fake():
    csv = os.path.join(HERE, "captures", "scan_20261204_210651.csv")
    if not os.path.exists(csv):
        return "uebersprungen (keine Aufnahme)"
    from fleet.sources.live3d import Live3DSource
    p = argparse.ArgumentParser()
    p.add_argument("--name")
    Live3DSource.add_args(p)
    args = p.parse_args(["--fake", csv, "--motors", "sim", "--duration", "3.0", "--warmup", "0.5",
                         "--sweep", "roll180", "--sweep-period", "4", "--mount-height", "1.4", "--no-park"])
    src = Live3DSource(args)
    meta = src.meta()
    check(kin.normalize_mount(meta["mount"])["height"] == 1.4, str(meta))
    import io
    import contextlib
    revs = []
    with contextlib.redirect_stdout(io.StringIO()):
        src.start()
        t0 = time.monotonic()
        while not src.finished() and time.monotonic() - t0 < 10:
            revs.extend(src.poll())
            src.on_reply({})
            src.status()
            time.sleep(src.poll_interval)
        src.close()
    check(len(revs) >= 15, f"nur {len(revs)} Umdrehungen")
    t = np.array([r.t_end for r in revs])
    check(np.all(np.diff(t) > 0), "t_end nicht streng steigend")
    j0 = np.array([r.joints0 for r in revs])
    j1 = np.array([r.joints1 for r in revs])
    check(np.all((j1[:, 1] >= -0.5) & (j1[:, 1] <= 180.5)) and np.allclose(j1[:, 0], 0), "Gelenke ausserhalb")
    gaps = np.array([r.seq for r in revs])
    cont = [abs(j1[k, 1] - j0[k + 1, 1]) for k in range(len(revs) - 1) if gaps[k + 1] == gaps[k] + 1]
    check(max(cont) < 3.0, f"joints1 -> joints0 der naechsten Umdrehung springt um {max(cont):.1f} Grad")
    rate = np.abs(j1[:, 1] - j0[:, 1]) / np.array([r.period for r in revs])
    check(np.median(rate) > 60 and np.median(rate) < 120, f"Kippgeschwindigkeit {np.median(rate):.0f} Grad/s (Soll 90)")
    head = parse_message({"agent": "T", "kind": "scan3d", "source": "live3d", **meta, "scans": [{}]})
    eng = Map3DEngine()
    for r in revs:
        e = parse_scan_entry(revolution_to_json(r), "scan3d")
        eng.process(Scan("T", "scan3d", e["seq"], e["t"], e["period"], e["angle"], e["dist"],
                         e["joints0"], e["joints1"], head["mount"]))
    check(eng.agent_states()["T"]["scans"] == len(revs), "Engine")
    return (f"{len(revs)} Umdrehungen in {t[-1] - t[0]:.1f} s, Umlauf {np.median(np.diff(t)) * 1000:.0f} ms, "
            f"Kippen {np.median(rate):.0f} Grad/s (Soll 90), Sprung zwischen Umdrehungen max {max(cont):.2f} Grad, "
            f"JSON/Server-Parser/Engine ok")


# --- Serielles Protokoll --------------------------------------------------------------------
class FakeController:
    """Ahmt firmware/mount3d nach (serial-artig: write/readline/close), Bewegung ueber SimMotors.
    Geraeteuhr mit Versatz nahe am 32-Bit-Ueberlauf, Uebertragungsverzoegerung 1-4 ms, jede
    corrupt-te P-Zeile mit kaputter Pruefsumme, dazwischen Muell."""

    def __init__(self, ms0=(1 << 32) - 900, rate_err=0.0, corrupt=29, lag_ms=0):
        self.mot = M.SimMotors(vmax=180, amax=720, limits=((-90, 90), (0, 180)))
        self.mot.connect()
        self.mono0, self.ms0, self.rate_err = time.monotonic(), ms0, rate_err
        self.lag_ms, self.corrupt = lag_ms, corrupt
        self.out = queue.Queue()
        self.rate = 0
        self.next_p = None
        self.n_p = 0
        self.inbuf = b""
        self.received = []
        self.closed = False
        self.rng = random.Random(4)
        self.out.put(b"# mount3d bereit\n")
        self.out.put(b"\x00\xffgarbage\n")

    def dev_ms(self, t):
        return int((t - self.mono0) * 1000.0 * (1 + self.rate_err) + self.ms0) % (1 << 32)

    def _reply(self, body):
        self.out.put((M.with_checksum(body) + "\n").encode())

    def write(self, data):
        self.inbuf += data
        while b"\n" in self.inbuf:
            line, self.inbuf = self.inbuf.split(b"\n", 1)
            self._handle(line.decode().strip())
        return len(data)

    def _handle(self, line):
        self.received.append(line)
        if "*" in line:
            body, _, cs = line.rpartition("*")
            if M.checksum(body) != cs:
                return self._reply("ERR ? pruefsumme")
            line = body
        p = line.split()
        c = p[0]
        if c == "V?":
            return self._reply(f"V mount3d 1 servo {self.lag_ms} -90.00 90.00 0.00 180.00 180.00 180.00 720.00 720.00")
        if c == "R":
            self.rate = int(p[1])
            self.next_p = time.monotonic()
            return self._reply("OK R")
        if c == "M":
            self.mot.set_target(float(p[1]), float(p[2]))
            return self._reply("OK M")
        if c == "S":
            if p[1] == "TILT":
                v = [float(x) for x in p[2:6]]
                self.mot.start_sweep(M.Sweep("tilt", pan=v[0], tilt_min=v[1], tilt_max=v[2], period=v[3]))
                return self._reply("OK S")
            return self._reply("ERR S spin_nur_mit_schrittmotor")
        if c == "X":
            self.mot.stop()
            return self._reply("OK X")
        if c == "H":
            self.mot.home()
            return self._reply("OK H")
        return self._reply("ERR ? unbekannt")

    def readline(self):
        deadline = time.monotonic() + 0.05
        while not self.closed:
            try:
                return self.out.get_nowait()
            except queue.Empty:
                pass
            now = time.monotonic()
            if self.rate and now >= self.next_p + 0.001:
                t = self.next_p
                self.next_p += 1.0 / self.rate
                j = self.mot.angles_at(t)
                self.n_p += 1
                body = f"P {self.dev_ms(t)} {j[0]:.2f} {j[1]:.2f} S"
                line = M.with_checksum(body)
                if self.n_p % self.corrupt == 0:
                    line = line.replace("P ", "P 1", 1)          # Pruefsumme passt nicht mehr
                time.sleep(self.rng.uniform(0, 0.003))
                return (line + "\n").encode()
            if now > deadline:
                return b""
            time.sleep(0.0005)
        return b""

    def close(self):
        self.closed = True


def test_serial_parser():
    P = M.parse_line
    ok = M.with_checksum("P 123456 -12.50 90.25 S")
    check(P(ok) == {"type": "P", "t_ms": 123456, "j1": -12.5, "j2": 90.25, "state": "S"}, str(P(ok)))
    check(P(ok.encode() + b"\r\n")["t_ms"] == 123456, "bytes/CRLF")
    check(P("P 5 1.0 2.0") is not None, "ohne Pruefsumme")
    check(P(ok[:-1] + ("0" if ok[-1] != "0" else "1")) is None, "falsche Pruefsumme angenommen")
    check(P("P 1x 2 3") is None and P("P -5 1 2") is None and P("P 1 nan 2") is None and P("") is None, "Muell")
    check(P("P 1 2") is None and P("Q 1 2 3") is None and P(b"\xff\xfe\n") is None, "Muell 2")
    check(P("OK M") == {"type": "OK", "cmd": "M"} and P("ERR S spin nicht")["text"] == "spin nicht", "OK/ERR")
    v = P(M.with_checksum("V mount3d 1 servo 40 -90.00 90.00 0.00 180.00 180.00 180.00 720.00 720.00"))
    check(v["lag_ms"] == 40 and v["limits"] == ((-90, 90), (0, 180)) and v["motor"] == "servo", str(v))
    check(P("# hallo welt")["text"] == "hallo welt", "Kommentar")
    check(M.checksum("V?") == "%02X" % (ord("V") ^ ord("?")), "Pruefsumme")
    # Uhrabgleich: Ueberlauf und Neustart
    c = M.DeviceClock()
    th = [c.to_host(ms, 1000.0 + (ms if ms > 1000 else ms + (1 << 32)) / 1000.0 + 0.002)[0]
          for ms in ((1 << 32) - 20, (1 << 32) - 10, 0, 10, 20)]
    check(np.all(np.diff(th) > 0.0099) and c.resets == 0, f"Ueberlauf {np.diff(th)}")
    _, reset = c.to_host(5, 2000.0)
    check(reset and c.resets == 1, "Neustart nicht erkannt")
    return "P/OK/ERR/V/#, Pruefsumme, Muell, millis()-Ueberlauf, Neustart"


def test_serial_motors():
    fake = FakeController(lag_ms=0)
    logs = []
    sm = M.SerialMotors("FAKE", ser=fake, boot_wait=0.3, log=logs.append)
    sm.connect()
    check(sm.limits == ((-90, 90), (0, 180)) and sm.lag == 0.0, "V-Zeile")
    sm.start_sweep(M.Sweep("roll180", period=4))
    t_start = time.monotonic()
    time.sleep(2.0)
    try:
        sm.start_sweep(M.Sweep("spin"))
        raise AssertionError("ERR S nicht gemeldet")
    except RuntimeError as e:
        check("spin" in str(e), str(e))
    ts, _, _ = sm.history()
    ts = np.array(ts)
    check(len(ts) > 150, f"nur {len(ts)} Proben")
    check(np.all(np.diff(ts) > 0) and np.diff(ts).max() < 0.035, f"Luecke {np.diff(ts).max():.3f} s")
    check(sm.clock.resets == 0 and sm.clock._wrap == 1 << 32, "Ueberlauf nicht abgewickelt")
    check(sm.bad >= 3, f"kaputte Zeilen nicht gezaehlt ({sm.bad})")
    tq = np.linspace(max(ts[0], t_start + 0.5), ts[-1] - 0.02, 200)
    err = [np.abs(np.array(sm.angles_at(t)) - np.array(fake.mot.angles_at(t))).max() for t in tq]
    check(max(err) < 0.6, f"Stellung weicht um {max(err):.2f} Grad ab")
    sm.home()
    sm.stop()
    status = sm.status()
    sm.close()
    check(fake.received[-1].startswith("R 0"), "Strom beim Schliessen nicht abgeschaltet")
    check(all("*" in r for r in fake.received), "Host sendet ohne Pruefsumme")
    # Nachlauf aus der V-Zeile verschiebt die Zeitachse
    fake2 = FakeController(lag_ms=50, corrupt=10 ** 9)
    sm2 = M.SerialMotors("FAKE2", ser=fake2, boot_wait=0.3)
    sm2.connect()
    sm2.start_sweep(M.Sweep("roll180", period=4))
    time.sleep(0.8)
    t = sm2.latest_time() - 0.1
    j_rep = sm2.angles_at(t)[1]
    j_dev = fake2.mot.angles_at(t - 0.05)[1]
    sm2.close()
    check(abs(j_rep - j_dev) < 0.5 and sm2.lag == 0.05, f"Nachlauf {j_rep:.2f} vs {j_dev:.2f}")
    return (f"{len(ts)} Proben in 2 s ({sm.rate_meas:.0f} Hz), Ueberlauf abgewickelt, {sm.bad} kaputte Zeilen verworfen, "
            f"Stellung vs. Controller max {max(err):.3f} Grad, ERR erkannt, Nachlauf 50 ms ok; Status: {status}")


# --- Vorschau -------------------------------------------------------------------------------
def save_preview():
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as e:
        return f"uebersprungen ({e})"
    sets = [(k, PREVIEW[k]) for k in ("box", "office") if k in PREVIEW]
    if not sets:
        return "uebersprungen (keine Punkte)"
    fig = plt.figure(figsize=(7 * len(sets), 6))
    rng = np.random.default_rng(0)
    for i, (name, p) in enumerate(sets):
        ax = fig.add_subplot(1, len(sets), i + 1, projection="3d")
        sel = p[rng.choice(len(p), min(len(p), 25000), replace=False)]
        sel = sel[sel[:, 2] < 2.3] if name == "office" else sel[(sel[:, 2] < 2.45)]   # Decke weglassen
        ax.scatter(sel[:, 0], sel[:, 1], sel[:, 2], c=sel[:, 2], cmap="viridis", s=0.3, linewidths=0)
        ax.set_title({"box": "Raum 6 x 4 x 2,5 m (synthetisch, ohne Decke)",
                      "office": "Sim-Welt office (Sim3D, ohne Decke)"}[name])
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_zlabel("z [m]")
        r = np.ptp(sel, axis=0)
        ax.set_box_aspect(tuple(np.maximum(r, 0.5)))
        ax.view_init(elev=55 if name == "office" else 35, azim=-60)
    os.makedirs(os.path.join(HERE, "captures"), exist_ok=True)
    path = os.path.join(HERE, "captures", "test_3d.png")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def main():
    fast = "--fast" in sys.argv
    tests = [test_kinematics, test_sweeps, test_sim3d_rays, test_sim3d_table_door, test_map3d_box, test_end_to_end_sim, test_sim3d_office,
             test_serial_parser]
    if not fast:
        tests += [test_live3d_fake, test_serial_motors]
    failed = 0
    print(f"Python {sys.version.split()[0]}, numpy {np.__version__}")
    for t in tests:
        t0 = time.perf_counter()
        try:
            info = t()
            print(f"OK    {t.__name__:22s} {time.perf_counter() - t0:5.1f} s  {info}")
        except Exception:
            failed += 1
            print(f"FEHLER {t.__name__} ({time.perf_counter() - t0:.1f} s)")
            traceback.print_exc()
    print(f"Vorschau: {save_preview()}")
    print(f"{len(tests) - failed}/{len(tests)} Tests bestanden")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
