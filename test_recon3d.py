#!/usr/bin/env python3
"""Tests und Experimente fuer die 3D-Rekonstruktion (fleet/recon3d, Engine "recon3d").

    python3 test_recon3d.py            # schnelle Regressionstests (< 2 min), Grafiken nach captures/recon3d_*.png
    python3 test_recon3d.py --full     # ganze Experimentmatrix (parallel, einige Minuten)
                                       # -> captures/recon3d_results.json, captures/recon3d_table.md + Grafiken
    python3 test_recon3d.py --table    # Tabelle aus vorhandenen Ergebnissen neu bauen
    python3 test_recon3d.py --figures  # nur die Modell-/Posen-Grafiken
    py -3.13 test_recon3d.py           # Windows

Schnelltests (feste Schwellen, Szenarien mit festem Seed):
  scenario     Scan-Folge wie vom Server (Gelenke je Punkt, Wahrheit, Rundung), reproduzierbar
  truth        Abstand Punkt -> wahre Flaeche (Wand, Tischplatte, Boden) analytisch
  carving      bewegte Person: Freiraum-Loeschung entfernt die Geisterspur (Wahrheits-Posen)
  model        Struktur aus der Wahrheits-Karte: Boden/Decke, Waende, Durchgang mit Sturz, Tischplatte, Export
  stand        ICP3D stehend (tilt, roll180): Posenfehler klein, keine falsche Sicherheit
  walk_imu     ICP3D gehend mit (simulierter) IMU, tilt +-45: Posenfehler klein
  honesty      Integrationsfall des Koordinators (office, Spawn 0, Seed 7, gehend, roll180 Standard):
               2D-Engine und recon3d melden fast nie VERFOLGT mit grossem Fehler
  stationary_two  Integrationsfall 2: stehendes 3D-Geraet + gehende 2D-Kraft - Stativ-Pose bleibt (2D-Engine)
  engine       Engine "recon3d": JSON-Format (ARCHITECTURE.md 3D + model), Dateien, Rechenzeit
"""
import json
import os
import sys
import time
import traceback

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from fleet.recon3d.scenario import ScenarioConfig, make_scenario        # noqa: E402
from fleet.recon3d import pipeline as PL                                # noqa: E402
from fleet.recon3d.evaluate import model_metrics                        # noqa: E402
from fleet.recon3d.truth import TruthModel                              # noqa: E402

CAP = os.path.join(HERE, "captures")
_SC = {}


def check(cond, text):
    if not cond:
        raise AssertionError(text)


def scen(**kw):
    key = tuple(sorted(kw.items()))
    if key not in _SC:
        _SC[key] = make_scenario(ScenarioConfig(**kw))
    return _SC[key]


def false_tracked(r, lim=0.3):
    st = np.array(r["states"])
    e = np.nan_to_num(r["err"]["err"], nan=9.0)
    return float(np.mean((st == "VERFOLGT") & (e > lim)))


# --- Tests --------------------------------------------------------------------------------------
def test_scenario():
    a = make_scenario(ScenarioConfig(motion="walk", sweep="tilt", period=6, duration=6, seed=4))
    b = make_scenario(ScenarioConfig(motion="walk", sweep="tilt", period=6, duration=6, seed=4))
    check(len(a.scans) == len(b.scans) and len(a.scans) >= 55, f"{len(a.scans)} Umdrehungen")
    s = a.scans[30]
    check(s.kind == "scan3d" and s.joints is not None and s.joints.shape == (len(s.angle_deg), 2), "Gelenke je Punkt")
    check(np.allclose(a.truth, b.truth) and np.allclose(s.dist_mm, b.scans[30].dist_mm), "reproduzierbar")
    check(abs(s.joints[-1, 1] - s.joints[0, 1]) > 1.0, "Kippen waehrend der Umdrehung")
    return f"{len(a.scans)} Umdrehungen in 6 s, {np.mean([len(x.angle_deg) for x in a.scans]):.0f} Punkte/Umdrehung"


def test_truth():
    sc = scen(motion="stand", sweep="tilt", period=6, duration=4, seed=2)
    tm = TruthModel(sc.world)
    seg, sz = tm.seg[0], tm.segz[0]
    mid = (seg[:2] + seg[2:]) / 2
    n = np.array([-(seg[3] - seg[1]), seg[2] - seg[0]])
    n /= np.linalg.norm(n)
    z = (sz[0] + sz[1]) / 2
    p = np.array([[mid[0], mid[1], z], [*(mid + 0.1 * n), z], [5.0, 5.0, 0.0], [5.0, 5.0, tm.H]])
    d = tm.distance(p)
    check(d[0] < 1e-6 and abs(min(d[1], 0.1) - 0.1) < 1e-6 and d[2] < 1e-6 and d[3] < 1e-6, f"{d}")
    tabs = [o for o in tm.objects if o["table"]]
    q = np.array([[*tabs[0]["center"], tabs[0]["z1"] + 0.03]])
    check(abs(tm.distance(q)[0] - 0.03) < 1e-6, "Tischplatte")
    return f"{len(tm.seg)} Flaechen-Segmente, {len(tm.tops)} Deckel, {len(tm.objects)} Objekte, {len(tm.doors)} Tueren"


def test_carving():
    sc = scen(motion="stand", sweep="roll180", period=6, duration=30, person=True, seed=2)
    out = {}
    for carve in (False, True):
        m = PL.build_map(sc, sc.truth, carve=carve)
        pts, model = PL.build_model(m)
        out[carve] = model_metrics(pts, model, sc.world, sc.truth[:, :2], person_box=sc.person_box)
    g0, g1 = out[False]["ghost_points"], out[True]["ghost_points"]
    check(g0 >= 50 and g1 <= 0.35 * g0, f"Geisterpunkte ohne/mit Loeschung {g0}/{g1}")
    check(out[True]["surf_p95_cm"] < 2.0, f"Flaechenfehler 95 % {out[True]['surf_p95_cm']:.2f} cm")
    return (f"Geisterpunkte der Person ohne/mit Freiraum-Loeschung {g0}/{g1}, Punkt-Flaeche 95 % "
            f"{out[False]['surf_p95_cm']:.2f}/{out[True]['surf_p95_cm']:.2f} cm")


def test_model():
    sc = scen(motion="walk", sweep="tilt", period=6, duration=40, seed=2)
    m = PL.build_map(sc, sc.truth)
    pts, model = PL.build_model(m)
    met = model_metrics(pts, model, sc.world, sc.truth[:, :2])
    check(abs(met["floor_err_cm"]) < 3 and abs(met["height_err_cm"]) < 3, f"Boden/Raumhoehe {met}")
    check(sum(w["full"] for w in model["walls"]) >= 5, "mind. 5 Raumwaende")
    check(met.get("doors_found", 0) >= 2 and met.get("lintel_err_cm", 99) < 10, f"Durchgaenge {met}")
    check(met.get("tables_found", 0) >= 1 and met.get("table_h_err_cm", 99) < 5, f"Tische {met}")
    from fleet.recon3d.model import to_obj, to_ply
    obj = to_obj(model, pts[model["labels"] == "floor"])
    ply = to_ply(pts, model["labels"])
    check(obj.count("\nf ") > 20 and ply.startswith(b"ply"), "Export")
    os.makedirs(CAP, exist_ok=True)
    with open(os.path.join(CAP, "recon3d_model.obj"), "w") as f:
        f.write(obj)
    from fleet.recon3d.plots import model_figure
    model_figure(os.path.join(CAP, "recon3d_model_truth.png"), sc, pts, model, title="(Wahrheits-Posen, gehend, tilt +-45 6 s)")
    return (f"Boden {met['floor_err_cm']:+.1f} cm, Raumhoehe {met['height_err_cm']:+.1f} cm, "
            f"{len(model['walls'])} Wandstuecke, Durchgaenge {met['doors_found']}/{met['doors_visible']} "
            f"(Sturz {met.get('lintel_err_cm', float('nan')):.1f} cm), Tische {met['tables_found']}/{met['tables_visible']} "
            f"(Hoehe {met.get('table_h_err_cm', float('nan')):.1f} cm), Wandabdeckung {met['wall_cover_pct']:.0f} %")


def test_stand():
    res = []
    for sw, p in (("tilt", 6.0), ("roll180", 12.0)):
        sc = scen(motion="stand", sweep=sw, period=p, duration=40, seed=2)
        r = PL.run_localizer(sc, PL.make_localizer("icp3d"))
        e = r["err"]
        check(e["mean"] < 0.10 and false_tracked(r) < 0.02, f"{sw}: mittel {e['mean']:.3f} m, falsch sicher {false_tracked(r):.3f}")
        res.append(f"{sw} {p:g} s: {e['mean'] * 100:.1f} cm (95 % {e['p95'] * 100:.1f}), {r['ms']:.1f} ms")
    return "; ".join(res)


def test_walk_imu():
    sc = scen(motion="walk", sweep="tilt", period=6, duration=40, seed=2)
    runs = {}
    for name in ("baseline2d", "virtual2d", "icp3d", "icp3d+imu"):
        base, _, flag = name.partition("+")
        runs[name] = PL.run_localizer(sc, PL.make_localizer(base), imu=flag == "imu")
    r = runs["icp3d+imu"]
    check(r["err"]["mean"] < 0.15 and false_tracked(r) < 0.02, f"icp3d+imu mittel {r['err']['mean']:.3f}")
    from fleet.recon3d.plots import pose_figure
    pose_figure(os.path.join(CAP, "recon3d_pose_walk_tilt.png"), sc, runs,
                title=f"office, gehend {sc.mean_speed:.1f} m/s im Mittel, tilt +-45 Grad / 6 s")
    return ", ".join(f"{k} {v['err']['mean'] * 100:.0f} cm/{np.mean(np.array(v['states']) == 'VERFOLGT'):.0%} verfolgt"
                     for k, v in runs.items())


def test_honesty():
    """Fall aus dem Integrationstest: office, Spawn 0, Seed 7, Autopilot gehend, Standard-Sweep (roll180 12 s).
    Vorher meldete die 2D-Engine VERFOLGT bei 4 m Fehler."""
    sc = scen(motion="walk", speed=(1.0, 1.4), sweep="roll180", duration=40, seed=7, spawn=0, settle=0.0)
    r2 = PL.run_localizer(sc, PL.make_localizer("baseline2d"))
    r3 = PL.run_localizer(sc, PL.make_localizer("icp3d"))
    f2, f3 = false_tracked(r2, 1.0), false_tracked(r3, 1.0)
    check(f2 == 0.0, f"2D-Engine falsch sicher (> 1 m) {f2:.3f}")
    check(f3 <= 0.05, f"recon3d falsch sicher (> 1 m) {f3:.3f}")
    return (f"VERFOLGT mit > 1 m Fehler: 2D-Engine {f2:.1%} (vorher bis 4 m), recon3d {f3:.1%}; "
            f"recon3d meldet {np.mean(np.array(r3['states']) == 'VERFOLGT'):.0%} VERFOLGT")


def test_stationary_two():
    """Integrationsfall 2 des Koordinators: STEHENDES 3D-Geraet (Standard-Sweep roll180 12 s) + 5 s spaeter eine
    gehende 2D-Kraft. Die 2D-Engine darf die Pose des Stativs nie verlieren oder verdrehen."""
    import math
    from fleet.engines.map2d import Map2DEngine
    from fleet.recon3d.localize import compose, inverse
    from fleet.recon3d.scenario import two_agent_stationary
    scans, _ = two_agent_stationary(duration=90)
    e = Map2DEngine()
    t0 = None
    worst_d = worst_th = 0.0
    states = []
    for s in scans:
        e.process(s)
        if s.agent != "Stativ":
            continue
        st = e.agent_states().get("Stativ", {})
        p = st.get("pose")
        if p is None:
            states.append("KEINE")
            continue
        if t0 is None:
            t0 = tuple(s.truth)
        ref = compose(inverse(t0), tuple(s.truth))
        worst_d = max(worst_d, math.hypot(p[0] - ref[0], p[1] - ref[1]))
        worst_th = max(worst_th, abs(math.degrees((p[2] - ref[2] + math.pi) % (2 * math.pi) - math.pi)))
        states.append(st["state"])
    ev = [txt for _, txt in e.new_events() if txt.startswith("Stativ") and ("verloren" in txt or "wiedergefunden" in txt)]
    first = states.index("VERFOLGT") if "VERFOLGT" in states else len(states)
    after = states[first:]
    check(not ev, f"Ereignisse: {ev}")
    # Winkel: die Sim laesst auch "stehende" Kraefte mit der Hand zittern (+-0,8 Grad OU, Spitzen ~3 Grad); die
    # 2D-Pose folgt dem nur bei waagrechten Umdrehungen -> Schwelle 4 Grad
    check("KEINE" not in after and worst_d < 0.05 and worst_th < 4.0,
          f"Pose verloren/verdreht: {worst_d:.3f} m, {worst_th:.2f} Grad, Zustaende {set(after)}")
    return (f"{len(states)} Stativ-Umdrehungen, max. Lagefehler {worst_d * 100:.1f} cm, Winkel {worst_th:.2f} Grad, "
            f"VERFOLGT {after.count('VERFOLGT') / max(len(after), 1):.0%} ab der ersten Bestaetigung")


def test_engine():
    from fleet.engines import ENGINES, load_engine
    check("recon3d" in ENGINES, "Registry")
    sc = scen(motion="walk", sweep="tilt", period=6, duration=40, seed=2)
    PL.attach_hints(sc)
    eng = load_engine("recon3d")()
    ms = []
    for s in sc.scans:
        t0 = time.perf_counter()
        eng.process(s)
        ms.append((time.perf_counter() - t0) * 1000)
    out = eng.map_copy().build()
    js = out["json"]
    for k in ("voxel", "count", "bounds", "points", "agents", "model"):
        check(k in js, f"JSON ohne {k}")
    check(js["points"]["format"] == "float32-xyz-le" and js["points"]["count"] == js["count"], "points")
    check(len(out["files"]["points.bin"][0]) == 12 * js["count"], "points.bin")
    check({"model.obj", "model.ply"} <= set(out["files"]), "Dateien")
    json.dumps(js)
    st = eng.agent_states()["A"]
    check(st["state"] in ("VERFOLGT", "UNSICHER", "VERLOREN", "WARTET"), st["state"])
    check(np.mean(ms) < 25.0, f"Rechenzeit {np.mean(ms):.1f} ms")
    mdl = js["model"]
    return (f"{js['count']} Punkte, {len(mdl['walls'])} Waende, {len(mdl['openings'])} Durchgaenge, "
            f"{len(mdl['surfaces'])} Flaechen, {len(mdl['objects'])} Objekte; process {np.mean(ms):.1f} ms "
            f"(95 % {np.percentile(ms, 95):.1f}), build {out['meta']['build_ms']:.0f} ms")


TESTS = [test_scenario, test_truth, test_carving, test_model, test_stand, test_walk_imu, test_honesty,
         test_stationary_two, test_engine]


# --- Experimentmatrix ---------------------------------------------------------------------------
def fmt(v, nd=0):
    if v is None or (isinstance(v, float) and not np.isfinite(v)):
        return "-"
    return f"{v:.{nd}f}"


def table(results):
    """Markdown-Tabellen aus den Ergebnissen (Mittel ueber Seeds, Ausfaelle gezaehlt)."""
    import collections
    ok = [r for r in results if "error" not in r]
    base = [r for r in ok if r["world"] == "office" and r["noise"] == 1.0 and not r["joint_bias"]
            and not r["offset_err_cm"] and not r["lag_ms"] and not r["person"]]
    groups = collections.OrderedDict()
    for r in sorted(base, key=lambda r: (["stand", "slow", "walk"].index(r["motion"]), r["sweep"], r["period"] or 0)):
        groups.setdefault((r["motion"], r["sweep"], r["period"]), []).append(r)
    L = ["| Bewegung | Sweep | Periode | Tempo | 2D-Engine heute | virt. 2D | ICP3D | ICP3D+IMU | Punkt-Flaeche 95 % (ICP3D / +IMU / Wahrheits-Posen) | Wandabdeckung (ICP3D / +IMU / Wahrheit) | Tische* | Tueren* |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]

    def cell(rs, name):
        m = [r.get(f"{name}.mean_cm") for r in rs]
        good = [x for x in m if x is not None and x < 30]
        ft = np.mean([r.get(f"{name}.false_tracked", 0) for r in rs]) * 100
        tr = np.mean([r.get(f"{name}.tracked", 0) for r in rs]) * 100
        med = np.median([x if x is not None else 999 for x in m])
        return f"{fmt(med)} cm ({len(good)}/{len(rs)} ok, {tr:.0f} % V, {ft:.0f} % falsch)"
    for (mo, sw, p), rs in groups.items():
        def med(key):
            v = [r.get(key) for r in rs]
            v = [x for x in v if x is not None]
            return float(np.median(v)) if v else None
        best = "icp3d" if mo == "stand" else "icp3d+imu"
        tabs = sum(r.get(f"model[{best}].tables_found", 0) for r in rs), sum(r.get(f"model[{best}].tables_visible", 0) for r in rs)
        drs = sum(r.get(f"model[{best}].doors_found", 0) for r in rs), sum(r.get(f"model[{best}].doors_visible", 0) for r in rs)
        L.append(f"| {mo} | {sw} | {fmt(p)} s | {np.mean([r['speed'] for r in rs]):.2f} m/s | {cell(rs, 'baseline2d')} | "
                 f"{cell(rs, 'virtual2d')} | {cell(rs, 'icp3d')} | {cell(rs, 'icp3d+imu')} | "
                 f"{fmt(med('model[icp3d].surf_p95_cm'), 1)} / {fmt(med('model[icp3d+imu].surf_p95_cm'), 1)} / "
                 f"{fmt(med('model[truth].surf_p95_cm'), 1)} cm | {fmt(med('model[icp3d].wall_cover_pct'))} / "
                 f"{fmt(med('model[icp3d+imu].wall_cover_pct'))} / {fmt(med('model[truth].wall_cover_pct'))} % | "
                 f"{tabs[0]}/{tabs[1]} | {drs[0]}/{drs[1]} |")
    L += ["", "Posenspalten: Median des mittleren Lagefehlers ueber 3 Seeds (999 = keine Pose), ok = Mittel < 30 cm, "
          "V = Anteil Umdrehungen als VERFOLGT gemeldet, falsch = VERFOLGT mit > 30 cm Fehler. "
          "* gefunden/sichtbar, Modell aus ICP3D (stehend) bzw. ICP3D+IMU (gehend), Summe ueber Seeds."]
    L += ["", "Sonderfaelle (Seed 2, office; Modell aus ICP3D ohne IMU, Pose: Mittel cm):", "",
          "| Szenario | ICP3D Pose | ICP3D+IMU Pose | Punkt-Flaeche Mittel/95 % (ICP3D) | Punkt-Flaeche 95 % (Wahrheits-Posen) | Raumhoehe | Geisterpunkte |",
          "|---|---|---|---|---|---|---|"]
    special = [r for r in ok if r not in base]
    for r in special:
        L.append(f"| {r['name']} | {fmt(r.get('icp3d.mean_cm'))} | {fmt(r.get('icp3d+imu.mean_cm'))} | "
                 f"{fmt(r.get('model[icp3d].surf_mean_cm'), 1)}/{fmt(r.get('model[icp3d].surf_p95_cm'), 1)} cm | "
                 f"{fmt(r.get('model[truth].surf_p95_cm'), 1)} cm | {fmt(r.get('model[icp3d].height_err_cm'), 1)} cm | "
                 f"{r.get('model[icp3d].ghost_points', '-')} |")
    bad = [r for r in results if "error" in r]
    if bad:
        L += ["", f"Fehlgeschlagene Laeufe: {len(bad)}"] + [f"- {r['name']}: {r['error']}" for r in bad]
    return "\n".join(L)


def figures():
    """Modell-Grafiken aus geschaetzten Posen (gehend mit IMU, stehend ohne IMU)."""
    from fleet.recon3d.plots import model_figure, pose_figure
    out = []
    for kw, name, title in (
            (dict(motion="walk", sweep="tilt", period=6, duration=40, seed=2), "icp3d+imu",
             "ICP3D+IMU, gehend, tilt +-45 Grad / 6 s"),
            (dict(motion="stand", sweep="roll180", period=12, duration=40, seed=2), "icp3d",
             "ICP3D ohne IMU, stehend, roll180 12 s"),
            (dict(motion="walk", sweep="roll180", period=6, duration=40, seed=2), "icp3d+imu",
             "ICP3D+IMU, gehend, roll180 6 s")):
        sc = scen(**kw)
        base, _, flag = name.partition("+")
        r = PL.run_localizer(sc, PL.make_localizer(base), imu=flag == "imu", keep_points=True)
        m = PL.build_map(sc, r["poses"], r["world_pts"], use=r["good"])
        pts, model = PL.build_model(m)
        fn = os.path.join(CAP, f"recon3d_model_{kw['motion']}_{kw['sweep']}{kw['period']:g}_{name.replace('+', '_')}.png")
        model_figure(fn, sc, pts, model, T=r["err"]["T"], title=f"({title}, Posenfehler {r['err']['mean'] * 100:.0f} cm)")
        out.append(fn)
        runs = {n: PL.run_localizer(sc, PL.make_localizer(n.partition("+")[0]), imu=n.endswith("imu"))
                for n in ("baseline2d", "icp3d", "icp3d+imu")}
        fn2 = os.path.join(CAP, f"recon3d_pose_{kw['motion']}_{kw['sweep']}{kw['period']:g}.png")
        pose_figure(fn2, sc, runs, title=f"office, {kw['motion']}, {kw['sweep']} {kw['period']:g} s")
        out.append(fn2)
    return out


def run_full():
    cfgs = PL.matrix(full=True)
    print(f"Experimentmatrix: {len(cfgs)} Szenarien ...", flush=True)
    t0 = time.time()
    res = PL.run_matrix(cfgs)
    os.makedirs(CAP, exist_ok=True)
    with open(os.path.join(CAP, "recon3d_results.json"), "w") as f:
        json.dump(res, f, indent=1)
    md = table(res)
    with open(os.path.join(CAP, "recon3d_table.md"), "w") as f:
        f.write(md + "\n")
    print(md)
    print(f"\n{len(res)} Laeufe in {time.time() - t0:.0f} s -> captures/recon3d_results.json, captures/recon3d_table.md")
    print("Grafiken:", *figures())
    return 0


def main():
    if "--full" in sys.argv:
        return run_full()
    if "--figures" in sys.argv:
        print(*figures(), sep="\n")
        return 0
    if "--table" in sys.argv:
        with open(os.path.join(CAP, "recon3d_results.json")) as f:
            print(table(json.load(f)))
        return 0
    print(f"Python {sys.version.split()[0]}, numpy {np.__version__}")
    os.makedirs(CAP, exist_ok=True)
    failed = 0
    t_all = time.perf_counter()
    for t in TESTS:
        t0 = time.perf_counter()
        try:
            info = t()
            print(f"OK    {t.__name__:15s} {time.perf_counter() - t0:5.1f} s  {info}", flush=True)
        except Exception:
            failed += 1
            print(f"FEHLER {t.__name__} ({time.perf_counter() - t0:.1f} s)")
            traceback.print_exc()
    print(f"{len(TESTS) - failed}/{len(TESTS)} Tests bestanden in {time.perf_counter() - t_all:.0f} s "
          f"(Grafiken: captures/recon3d_*.png)")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
