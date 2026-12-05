#!/usr/bin/env python3
"""Tests der Simulation ohne Server.

    python3 test_sim.py              # alle Tests, Karten-Test in der Welt office (~1 min)
    python3 test_sim.py --all        # Karten-Test zusaetzlich in house und warehouse
    python3 test_sim.py --only fleetmap --world house --seed 3
    /mnt/c/Python313/python.exe test_sim.py

Tests:
  raycast    Raycast gegen analytische Werte, Hoehenbereiche (Tisch unsichtbar), Laufzeit
  worlds     alle Welten laden, Starts frei, Hoehenvielfalt in office/house
  c1         C1Model-Statistik gegen die echte Laufaufnahme (Punkte/Umdrehung, Umlauf, Winkelschritt, Echo)
  autopilot  60 s Simulationszeit je Welt ohne Uhr: keine Kollision, kommt herum
  manual     Tastenbefehle -> Bewegung (halten, ausrollen, drehen, stehen)
  source     SimSource im Zeitraffer: Revolutionen, Uhr, others_truth als Kreise im Scan
  fleetmap   simulierte Scans zweier Kraefte direkt in fleetmap.FleetMap, Posenfehler gegen die Wahrheit
             (starre Ausrichtung per Kabsch auf A); Grafik captures/sim_test.png
"""
import argparse
import math
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
os.chdir(ROOT)

from fleet.protocol import Scan  # noqa: E402
from fleet.sim.lidar import C1Model  # noqa: E402
from fleet.sim.motion import ManualControl, Walker  # noqa: E402
from fleet.sim.simulator import Simulator  # noqa: E402
from fleet.sim.world import World, list_worlds, load_world, world_from_dict  # noqa: E402

WALK = "captures/scan_20261204_211110.csv"
RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print(f"  [{'OK ' if ok else 'FEHLER'}] {name}" + (f" - {detail}" if detail else ""), flush=True)
    return ok


# --- Raycast ----------------------------------------------------------------------------------
def test_raycast():
    print("raycast")
    room = [[0, 0, 10, 0], [10, 0, 10, 10], [10, 10, 0, 10], [0, 10, 0, 0]]
    w = World("quadrat", room, spawns=[(5, 5, 0)])
    o = np.array([[5.0, 5.0]])
    ang = np.radians([0, 90, 180, 270, 45, 30])
    dirs = np.c_[np.cos(ang), np.sin(ang)]
    d, cos_inc, seg = w.raycast_ex(np.repeat(o, len(ang), 0), dirs)
    exp = np.array([5, 5, 5, 5, 5 * math.sqrt(2), 5 / math.cos(math.radians(30))])
    check("Distanzen im Quadrat", np.allclose(d, exp, atol=1e-4), f"max Fehler {np.abs(d - exp).max():.2e} m")
    check("Einfallswinkel", np.allclose(cos_inc, [1, 1, 1, 1, math.cos(math.radians(45)), math.cos(math.radians(30))],
                                        atol=1e-4))
    check("max_range -> inf", np.isinf(w.raycast(o, [[1.0, 0.0]], max_range=4.0)[0]))
    check("ausserhalb, weg gerichtet -> inf", np.isinf(w.raycast([[12.0, 5.0]], [[1.0, 0.0]])[0]))
    dc = w.raycast_ex(o, [[1.0, 0.0]], circles=[(8.0, 5.0, 0.25)])[0][0]
    check("Kreis (andere Kraft)", abs(dc - 2.75) < 1e-6, f"{dc:.4f} m")
    # Hoehen: Tisch 0..0.75 unsichtbar, Schrank 0..1.9 sichtbar, Sturz 2.0..2.5 unsichtbar
    wd = world_from_dict({"name": "h", "wall_height": 2.5, "walls": room,
                          "boxes": [{"p": [3, 5, 1, 1], "z": [0, 0.75]}, {"p": [7, 5, 1, 1], "z": [0, 1.9]}],
                          "lines": [{"p": [5, 2, 5, 3], "z": [2.0, 2.5]}], "spawns": [[5, 5, 0]]})
    dl = wd.raycast(np.repeat(o, 3, 0), [[-1.0, 0.0], [1.0, 0.0], [0.0, -1.0]])
    check("Hoehenbereich: Tisch/Sturz unsichtbar, Schrank sichtbar", np.allclose(dl, [5.0, 1.5, 5.0], atol=1e-4),
          f"{np.round(dl, 3)}")
    check("Kollision zaehlt Tisch, nicht Sturz", (not wd.is_free((3.6, 5.0), 0.25)) and wd.is_free((5.0, 2.5), 0.25))
    check("Deckflaechen (tops)", len(wd.tops) == 2 and abs(wd.tops[0][1] - 0.75) < 1e-9, f"{len(wd.tops)} tops")
    # Laufzeit: 505 Strahlen
    a = np.radians(np.linspace(0, 360, 505, endpoint=False))
    dirs = np.c_[np.cos(a), np.sin(a)]
    for name in ("warehouse", "office"):
        wl = load_world(name)
        org = np.repeat([wl.spawns[0][:2]], 505, 0)
        wl.raycast(org, dirs)
        t = time.perf_counter()
        for _ in range(40):
            wl.raycast(org, dirs)
        ms = (time.perf_counter() - t) / 40 * 1000
        check(f"Laufzeit {name} ({len(wl.ray_idx)} Segmente auf Sensorhoehe)", ms < 5.0, f"{ms:.2f} ms / 505 Strahlen")


# --- Welten -----------------------------------------------------------------------------------
def test_worlds():
    print("worlds")
    names = list_worlds()
    check("Welten vorhanden", {"office", "house", "warehouse"} <= set(names), ", ".join(names))
    for n in names:
        w = load_world(n)
        free = [w.is_free(s[:2], 0.25) for s in w.spawns]
        check(f"{n}: laedt, Starts frei", all(free) and len(w.spawns) >= 2, repr(w))
    for n in ("office", "house"):
        w = load_world(n)
        low = int((w.segment_z[:, 1] < w.sensor_z).sum())
        hang = int((w.segment_z[:, 0] > 0).sum())
        check(f"{n}: Hoehenvielfalt", low > 20 and hang > 4 and len(w.tops) > 10,
              f"{low} Segmente unter Sensorhoehe, {hang} haengend, {len(w.tops)} Deckflaechen")
    fp = "captures/scan_20261204_211110_floorplan.json"
    if os.path.exists(fp):
        w = load_world(fp)
        check("Grundriss einer Aufnahme laden", len(w.segments) >= 5 and w.is_free(w.spawns[0][:2], 0.25), repr(w))


# --- C1Model gegen echte Aufnahme --------------------------------------------------------------------
def real_stats():
    import json

    from rplidar_capture import iter_revolutions, load_capture

    data = load_capture(WALK)
    n, ne, steps, first = [], [], [], []
    for _r, _t, a, dist, _q in iter_revolutions(data, with_no_echo=True):
        n.append(len(a))
        ne.append(np.mean(dist == 0))
        au = a + 360 * np.r_[0, np.cumsum(np.diff(a) < -180)]
        steps.append(np.diff(au))
        first.append(a[0])
    meta = json.load(open(WALK.replace(".csv", ".json")))
    return {"pts": np.median(n), "noecho": np.mean(ne), "step": np.median(np.concatenate(steps)),
            "period": meta["duration_s"] / meta["revolutions"], "first": np.median(first)}


def test_c1():
    print("c1")
    sim = Simulator("office", spawn=0, seed=5)
    raw = []
    orig = sim.lidar.measure

    def spy(*a, **k):
        r = orig(*a, **k)
        raw.append(r)
        return r
    sim.lidar.measure = spy
    revs = sim.advance(30.0)
    n = np.median([len(r) for r in raw])
    ne = np.mean([np.mean(r == 0) for r in raw])
    per = np.array([r.period for r in revs])
    dt = np.diff([r.t_end for r in revs])
    steps = np.concatenate([np.diff(r.angle_deg + 360 * np.r_[0, np.cumsum(np.diff(r.angle_deg) < -180)])
                            for r in revs])
    st = steps[steps < 0.8]
    if os.path.exists(WALK):
        real = real_stats()
        print(f"    echt: {real['pts']:.0f} Punkte/U, Umlauf {real['period'] * 1000:.1f} ms, "
              f"ohne Echo {real['noecho'] * 100:.1f} %, Schritt {real['step']:.4f} Grad")
    else:
        real = {"pts": 505, "noecho": 0.21, "step": 0.7031, "period": 0.099}
        print("    (Aufnahme fehlt - Sollwerte aus dem Datenblatt)")
    print(f"    sim:  {n:.0f} Punkte/U, Umlauf {per.mean() * 1000:.1f} +- {per.std() * 1000:.1f} ms, "
          f"ohne Echo {ne * 100:.1f} %, Schritt {np.median(st):.4f} Grad")
    check("Punkte/Umdrehung", abs(n - real["pts"]) / real["pts"] < 0.03, f"{n:.0f} vs {real['pts']:.0f}")
    check("Umlauf", abs(per.mean() - real["period"]) / real["period"] < 0.05 and 0.0005 < per.std() < 0.005,
          f"{per.mean() * 1000:.1f} vs {real['period'] * 1000:.1f} ms")
    check("Umdrehungen lueckenlos (t_end-Abstand = Umlauf)", np.allclose(dt, per[1:], atol=0.003))
    check("Winkelschritt", abs(np.median(st) - real["step"]) < 0.03, f"{np.median(st):.4f} vs {real['step']:.4f}")
    check("Anteil ohne Echo", abs(ne - real["noecho"]) < 0.07, f"{ne * 100:.1f} vs {real['noecho'] * 100:.1f} %")
    # Rauschen an einer Wand: senkrecht auf 3 m
    m = C1Model(drop_scale=0.0)
    mm = m.measure(np.full(20000, 3.0), np.random.default_rng(1), np.ones(20000), np.ones(20000))
    dev = mm[mm > 0] - 3000.0
    rob = np.median(np.abs(dev)) * 1.4826
    check("Distanzrauschen 3 m (robust 1..8 mm wie echt)", 1.0 < rob < 8.0, f"{rob:.1f} mm")
    check("kein Echo jenseits 12 m", (m.measure(np.array([12.5, np.inf]), np.random.default_rng(0)) == 0).all())


# --- Autopilot --------------------------------------------------------------------------------
def run_autopilot(world, seed, secs=60.0):
    sim = Simulator(world, spawn=0, seed=seed)
    tr = []
    t = 0.0
    while t < secs:
        t += 0.25
        sim.advance(t)
        tr.append((sim.walker.x, sim.walker.y))
    tr = np.array(tr)
    return sim, tr


def test_autopilot(worlds):
    print("autopilot")
    for wn in worlds:
        t0 = time.perf_counter()
        sim, tr = run_autopilot(wn, seed=11)
        clear = sim.world.wall_distance(tr).min()
        cells = len({(int(x), int(y)) for x, y in tr})
        check(f"{wn}: 60 s ohne Kollision", sim.walker.collisions == 0 and clear >= 0.25 - 1e-6,
              f"{sim.walker.collisions} Anstoesse, min. Wandabstand {clear:.2f} m")
        check(f"{wn}: kommt herum", sim.walker.distance > 30 and cells >= 20 and sim.autopilot.goals_reached >= 2,
              f"{sim.walker.distance:.0f} m, {cells} Felder (1 m), {sim.autopilot.goals_reached} Ziele, "
              f"{time.perf_counter() - t0:.1f} s Rechenzeit")


# --- Manuell ----------------------------------------------------------------------------------
def test_manual():
    print("manual")
    w = load_world("office")
    wk = Walker(w, (2.0, 7.0, -math.pi / 2), np.random.default_rng(0), wobble=False)   # Blick nach +x, Flur
    mc = ManualControl(speed=1.2)
    t, dt = 0.0, 0.01

    def run(secs, keys_every=None, key=None):
        nonlocal t
        nxt = t
        end = t + secs
        while t < end:
            if key and keys_every and t >= nxt:
                mc.key(key, t, wk.th)
                nxt += keys_every
            wk.set_command(*mc.control(wk, t))
            wk.step(dt)
            t += dt

    x0 = wk.x
    run(2.0, 0.05, "w")                  # W gehalten (Tastenwiederholung 20/s)
    check("W halten -> gehen", wk.x - x0 > 1.5 and abs(wk.v - 1.2) < 0.05, f"{wk.x - x0:.2f} m, {wk.v:.2f} m/s")
    run(2.5)                              # losgelassen -> ausrollen
    check("loslassen -> ausrollen", abs(wk.v) < 0.1, f"v = {wk.v:.2f} m/s nach 2.5 s")
    th0 = wk.th
    mc.key("a", t, wk.th)
    run(1.0)
    check("A = 15 Grad links", abs(math.degrees(wk.th - th0) - 15) < 1.5, f"{math.degrees(wk.th - th0):.1f} Grad")
    mc.key("w", t, wk.th)
    run(0.4)
    mc.key(" ", t, wk.th)
    run(0.8)
    check("Leertaste -> stehen", abs(wk.v) < 0.01, f"v = {wk.v:.2f}")
    mc.key("+", t, wk.th)
    check("+ -> schneller", mc.speed > 1.2, f"{mc.speed} m/s")
    sim = Simulator("office", seed=1, control="manual")
    check("Tab-Umschaltung", sim.toggle_mode() == "auto" and sim.autopilot is not None and sim.toggle_mode() == "manual")


# --- Quelle -----------------------------------------------------------------------------------
def test_source():
    print("source")
    from fleet.sources import load_source

    cls = load_source("sim")
    ap = argparse.ArgumentParser()
    ap.add_argument("--name")
    cls.add_args(ap)
    args = ap.parse_args(["--name", "A", "--speed", "20", "--duration", "3", "--seed", "2", "--spawn", "2.0,7.0,-90"])
    src = cls(args)
    check("Quelle: name/sim/kind/meta", src.name == "sim" and src.sim and src.kind == "scan2d"
          and src.meta() == {"world": "office"})
    src.start()
    revs = []
    t = time.monotonic()
    # andere Kraft 1.5 m vor A (Blick nach +x) -> Strahl nach vorne (0 Grad) trifft sie bei ~1.25 m
    while not src.finished() and time.monotonic() - t < 10:
        src.on_reply({"ok": True, "others_truth": [["B", src.sim.walker.x + 1.5, src.sim.walker.y], ["A", 0, 0]]})
        revs += src.poll()
        time.sleep(0.005)
    status = src.status()
    src.close()
    te = np.array([r.t_end for r in revs])
    check("Zeitraffer 3 s -> ~30 Umdrehungen, t_end steigend", 25 <= len(revs) <= 32 and np.all(np.diff(te) > 0),
          f"{len(revs)} Umdrehungen")
    check("truth gesetzt", all(r.truth is not None and len(r.truth) == 3 for r in revs))
    first = revs[0]
    a = np.asarray(first.angle_deg)
    d = np.asarray(first.dist_mm)
    front = (np.abs((a + 180) % 360 - 180) < 3) & (d > 0)
    check("andere Kraft im Scan sichtbar", front.any() and np.median(d[front]) < 1400,
          f"vorne {np.median(d[front]) if front.any() else float('nan'):.0f} mm")
    check("Statuszeile", "SIM office" in status and len(status) < 80, status)
    if "--3d" in [o for a_ in ap._actions for o in a_.option_strings]:
        a3 = ap.parse_args(["--name", "A", "--3d", "--speed", "20", "--duration", "1", "--seed", "2"])
        s3 = cls(a3)
        s3.start()
        r3 = []
        t = time.monotonic()
        while not s3.finished() and time.monotonic() - t < 10:
            r3 += s3.poll()
            time.sleep(0.005)
        s3.close()
        check("--3d: scan3d mit Gelenkwinkeln", s3.kind == "scan3d" and "mount" in s3.meta() and r3
              and r3[-1].joints0 is not None, f"{len(r3)} Umdrehungen")


# --- Karten-Engine ----------------------------------------------------------------------------
def kabsch(P, Q):
    """R, t mit Q ~ R P + t (2D, starr)."""
    pc, qc = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - pc).T @ (Q - qc))
    D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, qc - R @ pc


def run_fleetmap(world="office", seed=1, secs=60.0, b_enter=12.0, b_spawn=1):
    import fleetmap as F

    cfg = [("A", 0, 0.0), ("B", b_spawn, b_enter)]
    sims = {n: Simulator(world, spawn=sp, seed=seed * 10 + i) for i, (n, sp, _) in enumerate(cfg)}
    enter = {n: e for n, _, e in cfg}
    ev = []
    for n, s in sims.items():
        for r in s.advance(secs - enter[n]):
            ev.append((r.t_end + enter[n], n, r))
    ev.sort(key=lambda e: e[0])
    fm = F.FleetMap()
    truth = {n: [] for n in sims}
    tt = {n: [] for n in sims}
    t0 = time.perf_counter()
    for t, n, r in ev:
        x = Scan(n, "scan2d", r.seq, t, r.period, r.angle_deg, r.dist_mm).xy_filtered()
        if x is None:
            continue
        fm.process(n, *x)
        truth[n].append(r.truth)
        tt[n].append(t)
    cpu = time.perf_counter() - t0
    res = {}
    for n in sims:
        L = np.array([(l[2], l[3], l[4]) for l in fm.agents[n].log])
        res[n] = {"est": L, "truth": np.array(truth[n]), "t": np.array(tt[n]),
                  "state": [l[1] for l in fm.agents[n].log]}
    A = res["A"]
    ok = np.isfinite(A["est"][:, 0])
    R, tr = kabsch(A["truth"][ok, :2], A["est"][ok, :2])          # Sim-Welt -> Kartenrahmen
    dth = math.atan2(R[1, 0], R[0, 0])
    # zum Vergleich: Ausrichtung nur am ersten Posen-Paar von A
    e0, t0_ = A["est"][0], A["truth"][0]
    dth0 = F.wrap(e0[2] - t0_[2])
    R0 = np.array([[math.cos(dth0), -math.sin(dth0)], [math.sin(dth0), math.cos(dth0)]])
    tr0 = e0[:2] - R0 @ t0_[:2]
    for n, r in res.items():
        ok = np.isfinite(r["est"][:, 0])
        tm = r["truth"][:, :2] @ R.T + tr
        e = np.hypot(*(r["est"][:, :2] - tm).T)
        ea = np.degrees(np.abs(F.wrap(r["est"][:, 2] - r["truth"][:, 2] - dth)))
        e_first = np.hypot(*(r["est"][:, :2] - (r["truth"][:, :2] @ R0.T + tr0)).T)
        r.update(ok=ok, err=e, err_ang=ea, err_first=e_first, truth_map=tm,
                 registered=bool(ok.any()), tracked=float(np.mean([s == "VERFOLGT" for s in r["state"]])))
    return fm, sims, res, (R, tr, dth), cpu


def plot_fleetmap(fm, sims, res, align, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # Farben: Referenzpalette (dataviz), Einsatzkraft = feste Farbe; Wahrheit = Text-Grau
    C = {"A": "#257de0", "B": "#f47230"}
    INK, INK2, GRID, SURF = "#191919", "#666666", "#e6e6e6", "#ffffff"
    R, tr, _ = align
    w = sims["A"].world
    fig, axs = plt.subplots(1, 3, figsize=(22, 7.2), gridspec_kw={"width_ratios": [1, 1, 0.8]})
    fig.patch.set_facecolor(SURF)
    for ax in axs:
        ax.set_facecolor(SURF)
        for s in ax.spines.values():
            s.set_color(GRID)
        ax.tick_params(colors=INK2, labelsize=8)

    def draw_world(ax, faint=False):
        vis = np.zeros(len(w.segments), bool)
        vis[w.ray_idx] = True
        low = w.segment_z[:, 1] < w.sensor_z
        for s in w.segments[~vis & low] if not faint else []:
            ax.plot(s[[0, 2]], s[[1, 3]], color="#b0b0b0", lw=0.6, zorder=1)
        for s in w.segments[vis]:
            ax.plot(s[[0, 2]], s[[1, 3]], color="#d4d4d4" if faint else INK, lw=1.2 if faint else 1.0, zorder=2)

    ax = axs[0]
    draw_world(ax)
    for n, r in res.items():
        T = r["truth"]
        ax.plot(T[:, 0], T[:, 1], color=C[n], lw=2, label=f"{n} wahr", zorder=4)
        ax.plot(T[0, 0], T[0, 1], "o", color=C[n], ms=8, mec=SURF, mew=2, zorder=5)
    ax.plot([], [], color="#b0b0b0", lw=1, label="unter Sensorhoehe (Tische, Sofa)")
    ax.set_title(f"Welt '{w.name}' und wahre Wege", color=INK, fontsize=11, loc="left")

    ax = axs[1]
    # Karte und Schaetzung in den Sim-Weltrahmen zurueckgedreht (Kabsch-Ausrichtung von A)
    occ = fm.grid.occupied_points()
    occ_w = (occ - tr) @ R
    draw_world(ax, faint=True)
    ax.scatter(occ_w[:, 0], occ_w[:, 1], s=1.2, color=INK, lw=0, zorder=3, label="Karte (Engine, belegte Zellen)")
    for n, r in res.items():
        E = r["est"][r["ok"]]
        Ew = (E[:, :2] - tr) @ R
        ax.plot(r["truth"][:, 0], r["truth"][:, 1], color=INK2, lw=1, ls=(0, (3, 2)), zorder=4)
        ax.plot(Ew[:, 0], Ew[:, 1], color=C[n], lw=2, zorder=5,
                label=f"{n} geschaetzt (Median {np.median(r['err'][r['ok']]) * 100:.1f} cm)")
    ax.plot([], [], color=INK2, lw=1, ls=(0, (3, 2)), label="wahr")
    ax.plot([], [], color="#d4d4d4", lw=1.2, label="Welt (Sensorhoehe)")
    ax.set_title("Karte der Engine + geschaetzte vs. wahre Spur", color=INK, fontsize=11, loc="left")

    for ax in axs[:2]:
        ax.set_aspect("equal")
        b = w.bounds
        ax.set_xlim(b[0] - 0.8, b[2] + 0.8)
        ax.set_ylim(b[1] - 0.8, b[3] + 0.8)
        ax.grid(color=GRID, lw=0.5)
        ax.set_axisbelow(True)
        lg = ax.legend(loc="upper left", fontsize=8, framealpha=0.9, bbox_to_anchor=(0, -0.06), ncol=2)
        for t in lg.get_texts():
            t.set_color(INK)

    ax = axs[2]
    for n, r in res.items():
        ok = r["ok"]
        ax.plot(r["t"][ok], r["err"][ok] * 100, color=C[n], lw=1.5, label=n)
    ax.axhline(15, color=INK2, lw=1, ls=(0, (4, 3)))
    ax.text(0.5, 15.5, "Ziel: Median < 15 cm", color=INK2, fontsize=8)
    ax.set_xlabel("Zeit [s]", color=INK2)
    ax.set_ylabel("Positionsfehler [cm]", color=INK2)
    ax.set_ylim(0, max(30, min(100, max(np.nanpercentile(r["err"][r["ok"]] * 100, 99) for r in res.values()) * 1.1)))
    ax.grid(color=GRID, lw=0.5)
    ax.legend(fontsize=8, title="Einsatzkraft", title_fontsize=8)
    ax.set_title("Fehler je Scan (nach Kabsch-Ausrichtung)", color=INK, fontsize=11, loc="left")
    fig.suptitle(title, color=INK, fontsize=12, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(path, dpi=80, facecolor=SURF)
    plt.close(fig)


def test_fleetmap(worlds, seed=1, png="captures/sim_test.png"):
    print("fleetmap")
    for k, wn in enumerate(worlds):
        fm, sims, res, align, cpu = run_fleetmap(wn, seed=seed)
        a, b = res["A"], res["B"]
        for n, r in res.items():
            e = r["err"][r["ok"]]
            print(f"    {wn} {n}: {r['ok'].sum()}/{len(r['ok'])} Posen, verfolgt {r['tracked'] * 100:.0f} %, "
                  f"Position Median {np.median(e) * 100:.1f} cm, p90 {np.percentile(e, 90) * 100:.1f} cm, "
                  f"max {e.max() * 100:.1f} cm | Winkel Median {np.median(r['err_ang'][r['ok']]):.2f} Grad | "
                  f"nur 1. Paar ausgerichtet: Median {np.nanmedian(r['err_first'][r['ok']]) * 100:.1f} cm")
        for t, txt in fm.events:
            if "eingeordnet" in txt or "legt" in txt or "verloren" in txt:
                print(f"      {t:5.1f} s  {txt}")
        check(f"{wn}: A Median < 15 cm", np.median(a["err"][a["ok"]]) < 0.15,
              f"{np.median(a['err'][a['ok']]) * 100:.1f} cm ({cpu:.0f} s Rechenzeit, {len(a['ok']) + len(b['ok'])} Scans)")
        check(f"{wn}: B eingeordnet, Median < 15 cm", b["registered"] and np.median(b["err"][b["ok"]]) < 0.15,
              f"{np.median(b['err'][b['ok']]) * 100:.1f} cm" if b["registered"] else "nicht eingeordnet")
        if k == 0 and png:
            plot_fleetmap(fm, sims, res, align, png,
                          f"Simulation '{wn}' -> fleetmap.FleetMap: A ab 0 s, B ab 12 s (gleicher Eingang), 60 s, "
                          f"Seed {seed}")
            print(f"    Grafik: {png}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--all", action="store_true", help="Karten-Test in allen Welten (office, house, warehouse)")
    ap.add_argument("--only", default=None, help="nur diese Tests, z.B. raycast,c1")
    ap.add_argument("--world", default=None, help="Welt fuer den Karten-Test")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--png", default="captures/sim_test.png")
    args = ap.parse_args()
    only = set(args.only.split(",")) if args.only else None
    worlds = [args.world] if args.world else (["office", "house", "warehouse"] if args.all else ["office"])
    t0 = time.perf_counter()
    tests = [("raycast", test_raycast, ()), ("worlds", test_worlds, ()), ("c1", test_c1, ()),
             ("autopilot", test_autopilot, (["office", "house", "warehouse"],)), ("manual", test_manual, ()),
             ("source", test_source, ()), ("fleetmap", test_fleetmap, (worlds, args.seed, args.png))]
    for name, fn, a in tests:
        if only is None or name in only:
            fn(*a)
    bad = [r for r in RESULTS if not r[1]]
    print(f"\n{len(RESULTS) - len(bad)}/{len(RESULTS)} Pruefungen bestanden ({time.perf_counter() - t0:.0f} s)")
    for name, _, detail in bad:
        print(f"  FEHLER: {name} {detail}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
