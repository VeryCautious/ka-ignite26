#!/usr/bin/env python3
"""Tests der Minecraft-Bruecke ohne Minecraft (gegen den nachgebauten RCON-Server in fleet/minecraft/fakeserver.py).

    python3 test_minecraft.py                 # alle Tests (~40 s, der letzte spielt eine Aufnahme ab)
    python3 test_minecraft.py --only rcon,blocks,builder,bridge     # ohne Ende-zu-Ende-Lauf (~5 s)
    python3 test_minecraft.py --png captures/minecraft_test.png      # Schraegbild des Ende-zu-Ende-Baus

Tests:
  rcon     RCON-Client gegen den Nachbau: Anmeldung, falsches Passwort, Umlaute, lange Antworten, Neuverbinden,
           Verbindungs-Pool ohne Protokollverletzung (Minecraft vertraegt kein Pipelining)
  blocks   Differenz Soll/Ist -> Quader: exakt, ueberschneidungsfrei, hoechstens 32768 Bloecke, Waende = 1 Quader
  builder  kuenstlicher Raum (gedreht): Hauptrichtung, gerade Waende, Boden, Durchgang mit Sturz, Himmelsrichtungen
  bridge   Bruecke gegen einen Fleet-Server-Ersatz: Welt == Soll, Figur/Team/Bossbar/Chat, Chunks laden mit
           Verzoegerung, kleineres fill-Limit, Neustart des Fleet-Servers, Aufraeumen (clear)
  e2e      echter fleet_server.py + abgespielte Aufnahme + Bruecke + Nachbau

Was diese Tests NICHT zeigen: dass ein echter Minecraft-Server jeden Befehl annimmt. Dafuer gibt es
`mc_bridge.py selftest` (siehe MINECRAFT.md).
"""
import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
os.chdir(ROOT)

from fleet.minecraft import blocks as B  # noqa: E402
from fleet.minecraft import builder  # noqa: E402
from fleet.minecraft.bridge import Bridge, FleetApi  # noqa: E402
from fleet.minecraft.fakeserver import FakeMinecraft, FakeRconServer  # noqa: E402
from fleet.minecraft.rcon import Rcon, RconError, RconPool  # noqa: E402
from fleet.pngutil import png_palette  # noqa: E402

WALK = "captures/scan_20261204_211110.csv"
RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print(f"  [{'OK ' if ok else 'FEHLER'}] {name}" + (f" - {detail}" if detail else ""), flush=True)
    return ok


# --- rcon ---------------------------------------------------------------------------------------
def test_rcon():
    print("rcon")
    srv = FakeRconServer(password="geheim", world=FakeMinecraft(all_loaded=True)).start()
    try:
        r = Rcon(srv.host, srv.port, "geheim").connect()
        check("Anmeldung + Befehl", "players online" in r.command("list"))
        check("Block setzen und lesen", "Changed" in r.command("setblock 1 2 3 minecraft:stone")
              and r.command("execute if block 1 2 3 minecraft:stone") == "Test passed")
        try:
            Rcon(srv.host, srv.port, "falsch").connect()
            ok = False
        except RconError as e:
            ok = "Passwort" in str(e)
        check("falsches Passwort wird gemeldet", ok)
        r.command('tellraw @a {"text":"Tür geöffnet – 12 m²"}')
        check("Umlaute kommen an (UTF-8)", srv.world.chat[-1] == '{"text":"Tür geöffnet – 12 m²"}', srv.world.chat[-1])
        try:
            r.command("say " + "x" * 2000)
            ok = False
        except RconError:
            ok = True
        check("zu langer Befehl wird abgelehnt, bevor er die Verbindung kostet", ok and "players" in r.command("list"))
        long = r.command("unbekannt " + "y" * 1300 + " " + "z" * 100)
        srv.world.execute("say hallo")
        big = "A" * 9000
        srv.world._c_gross = lambda a, cmd: big          # Antwort in drei Stuecken
        check("lange Antwort (3 Pakete) wird zusammengesetzt", r.command("gross") == big and "Unknown" in long)
        for c in list(srv._clients):                      # Server wirft alle Verbindungen ab
            c.close()
        time.sleep(0.05)
        check("verbindet nach Abbruch neu", "players" in r.command("list"))
        pool = RconPool(srv.host, srv.port, "geheim", size=4).connect()
        cmds = [f"setblock {i} 0 0 minecraft:stone" for i in range(400)]
        t0 = time.perf_counter()
        res = pool.run_many(cmds)
        dt = time.perf_counter() - t0
        ok = all(x == f"Changed the block at {i}, 0, 0" for i, x in enumerate(res))
        check("Pool: 400 Befehle, Antworten in der richtigen Reihenfolge", ok, f"{dt * 1000:.0f} ms, {400 / dt:.0f} Befehle/s")
        check("kein Pipelining (Minecraft schliesst sonst die Verbindung)", srv.protocol_violations == 0,
              f"{srv.protocol_violations} Verletzungen")
        res = pool.run_many(["list"] * 2000, budget_s=0.02)
        n = sum(x is not None for x in res)
        check("Zeitbudget bricht ab, Rest bleibt None", 0 < n < 2000 and all(x is None for x in res[n + 8:]), f"{n} von 2000")
        pool.close()
        r.close()
    finally:
        srv.stop()


# --- blocks -------------------------------------------------------------------------------------
def _apply(have, boxes):
    seen = np.zeros(have.data.shape, np.uint8)
    for t, b in boxes:
        B.mark_sent(have, t, b)
        x0, y0, z0, x1, y1, z1 = b
        seen[x0 - have.x0:x1 - have.x0 + 1, y0:y1 + 1, z0 - have.z0:z1 - have.z0 + 1] += 1
    return seen


def test_blocks():
    print("blocks")
    rng = np.random.default_rng(1)
    have = B.Volume(12)
    have.ensure(-20, -30, 45, 25)
    want = have.like()
    want.data[:] = rng.choice([B.AIR, B.AIR, B.FLOOR, B.WALL, B.OBSTACLE], size=want.data.shape, p=[.4, .2, .2, .1, .1])
    have.data[:] = rng.choice([B.AIR, B.FLOOR, B.WALL], size=have.data.shape)
    n_diff = int((want.data != have.data).sum())
    boxes = B.diff_boxes(want, have)
    seen = _apply(have, boxes)
    check("Zufallsvolumen: nach den Quadern ist Ist == Soll", np.array_equal(have.data, want.data),
          f"{n_diff} Zellen in {len(boxes)} Quadern")
    check("Quader ueberschneiden sich nicht und treffen nur geaenderte Zellen", seen.max() == 1 and int(seen.sum()) == n_diff)
    check("danach keine Unterschiede mehr", B.diff_boxes(want, have) == [])

    have = B.Volume(11)
    have.ensure(0, 0, 200, 200)
    want = have.like()
    want.data[10:150, 0, 20:180] = B.FLOOR                 # Boden 140 x 160
    want.data[10:150, 1:11, 20] = B.WALL                   # eine gerade Wand, 10 hoch
    want.data[40, 1:11, 60:120] = B.WALL                   # eine quer
    boxes = B.diff_boxes(want, have)
    walls = [b for t, b in boxes if t == B.WALL]
    floors = [b for t, b in boxes if t == B.FLOOR]
    check("jede gerade Wand ist ein einziger Quader", len(walls) == 2, f"{len(walls)} Wand-Quader")
    check("rechteckiger Boden ist ein einziger Quader", len(floors) == 1, f"{len(floors)}")
    big = B.Volume(40)
    big.ensure(0, 0, 100, 100, pad=0)
    wb = big.like()
    wb.data[:] = B.WALL                                    # 400 000 Bloecke
    bx = B.diff_boxes(wb, big)
    vol = [(b[3] - b[0] + 1) * (b[4] - b[1] + 1) * (b[5] - b[2] + 1) for _t, b in bx]
    check("grosse Quader werden auf 32768 Bloecke geteilt", max(vol) <= 32768 and sum(vol) == 400000,
          f"{len(bx)} Quader, groesster {max(vol)}")
    bx = B.diff_boxes(wb, big, limit=1000)
    check("kleineres Limit wird eingehalten", max((b[3] - b[0] + 1) * (b[4] - b[1] + 1) * (b[5] - b[2] + 1) for _t, b in bx) <= 1000)
    v = B.Volume(5)
    v.ensure(0, 0, 4, 4, pad=2)
    v.data[1 - v.x0, 2, 2 - v.z0] = B.WALL
    v.ensure(-50, -10, 3, 80)
    check("Vergroessern behaelt den Inhalt an derselben Blockkoordinate",
          v.data[1 - v.x0, 2, 2 - v.z0] == B.WALL and int((v.data != B.AIR).sum()) == 1 and v.bounds[0] <= -50 and v.bounds[3] >= 80)
    pal = B.apply_block_overrides("wall=bricks, floor=minecraft:oak_planks")
    ok = pal[B.WALL] == "minecraft:bricks" and pal[B.FLOOR] == "minecraft:oak_planks" and B.PALETTE[B.WALL] != pal[B.WALL]
    try:
        B.apply_block_overrides("wall=stone; say hi")
        ok = False
    except ValueError:
        pass
    check("--blocks: Blockarten aendern, Unsinn wird abgelehnt", ok)


# --- builder ------------------------------------------------------------------------------------
def make_room(rot_deg=0.0, res=0.05, w=6.0, h=4.0, door=(2.0, 3.0), off=(0.0, 0.0)):
    """Rechteckraum w x h m, linke untere Ecke bei off, um rot_deg gedreht; Durchgang in der Suedwand
    zwischen door[0] und door[1]. -> MapData (Raster wie die 2D-Engine, Strecken wie floorplan)."""
    a = math.radians(rot_deg)
    c, s = math.cos(a), math.sin(a)
    rot = lambda p: (c * p[0] - s * p[1], s * p[0] + c * p[1])      # noqa: E731
    ext = 12.0
    n = int(2 * ext / res)
    ras = np.zeros((n, n), np.uint8)
    jj, ii = np.meshgrid(np.arange(n), np.arange(n))
    x = -ext + (jj + 0.5) * res
    y = ext - (ii + 0.5) * res
    xr, yr = c * x + s * y - off[0], -s * x + c * y - off[1]         # zurueck in den Raumrahmen
    inside = (xr > 0) & (xr < w) & (yr > 0) & (yr < h)
    ras[inside] = 1
    t = 0.08
    wall = ((np.abs(xr) < t) | (np.abs(xr - w) < t)) & (yr > -t) & (yr < h + t)
    wall |= ((np.abs(yr - h) < t) & (xr > -t) & (xr < w + t))
    wall |= ((np.abs(yr) < t) & (xr > -t) & (xr < w + t) & ~((xr > door[0]) & (xr < door[1])))
    ras[wall] = 2
    ras[(np.hypot(xr - 4.5, yr - 2.5) < 0.2)] = 2                    # ein Hindernis mitten im Raum
    segs = [[(0, 0), (door[0], 0)], [(door[1], 0), (w, 0)], [(w, 0), (w, h)], [(w, h), (0, h)], [(0, h), (0, 0)]]
    md = builder.MapData()
    md.raster, md.origin, md.res = ras, (-ext, ext), res
    sh = lambda p: rot((p[0] + off[0], p[1] + off[1]))                # noqa: E731
    md.walls = np.array([[*sh(p), *sh(q)] for p, q in segs])
    md.doors = np.array([[*sh((door[0], 0)), *sh((door[1], 0))]])
    return md


def test_builder():
    print("builder")
    lay = builder.Layout(scale=4.0)
    p = lay.to_block([[1.0, 0.1], [0.1, 1.0]])
    check("Osten = +x, Norden = -z (nichts gespiegelt)", p[0, 0] == 4 and p[0, 1] == -1 and p[1, 1] == -4, str(p.tolist()))
    yaws = [lay.yaw_deg(th) for th in (0.0, math.pi / 2, math.pi, -math.pi / 2)]
    check("Blickrichtung: Norden 180, Westen 90, Sueden 0, Osten -90 Grad (Minecraft)",
          np.allclose([abs(yaws[0]), yaws[1], yaws[2], yaws[3]], [180, 90, 0, -90]), str(yaws))
    img = (np.random.default_rng(2).integers(0, 3, (37, 53))).astype(np.uint8)
    check("PNG der 2D-Engine wird gelesen", np.array_equal(builder.decode_png_indexed(png_palette(img, [(0, 0, 0, 0)] * 3)), img))

    md = make_room(rot_deg=23.0, off=(0.13, 0.07))     # Waende nicht genau auf Blockgrenzen
    axis, total, share = builder.dominant_axis(md.walls)
    check("Hauptrichtung der Waende", abs(axis - 23.0) < 0.2 and share > 0.99, f"{axis:.2f} Grad, {total:.1f} m")
    lay = builder.Layout(scale=4.0, axis_deg=axis)
    have = B.Volume(lay.ny)
    want = builder.compose(lay, have, builder.plan_2d(lay, md))
    d = want.data
    wall = d[:, 1, :] == B.WALL
    xs, zs = np.nonzero(wall)
    span = (xs.max() - xs.min() + 1, zs.max() - zs.min() + 1)
    check("Raum 6 x 4 m -> 24 x 16 Bloecke (+ Wand)", span[0] in (24, 25, 26) and span[1] in (16, 17, 18), f"{span}")
    # gerade Waende: die vier Seiten liegen je in genau einer Blockreihe
    rows = [int(wall[xs.min(), :].sum()), int(wall[xs.max(), :].sum()), int(wall[:, zs.min()].sum()),
            int(wall[:, zs.max()].sum())]
    check("gedrehter Raum ergibt gerade Waende im Blockraster", min(rows) >= 16 and wall.sum() <= 2 * (span[0] + span[1]),
          f"Wandbloecke je Seite {rows}, gesamt {int(wall.sum())}")
    check("Waende raumhoch (2,5 m = 10 Bloecke)", (d[:, 1:11, :] == B.WALL).sum() == 10 * wall.sum() and (d[:, 11:, :] != B.AIR).sum() == 0)
    floor = int((d[:, 0, :] == B.FLOOR).sum())
    check("Boden entspricht der freien Flaeche", abs(floor - 24 * 16) < 0.2 * 24 * 16 + wall.sum(), f"{floor} Bloecke fuer 24 m²")
    door = d[:, 0, :] == B.DOOR_FLOOR
    dx, dz = np.nonzero(door)
    lint = (d[:, lay.door_h + 1:lay.wall_h + 1, :] == B.LINTEL).any(1)
    passage = (d[:, 1:lay.door_h + 1, :][door[:, None, :].repeat(lay.door_h, 1)] == B.AIR).all()
    check("Durchgang: Schwelle, frei bis 2 m, Sturz darueber", 3 <= door.sum() <= 6 and passage and np.array_equal(lint, door),
          f"{int(door.sum())} Bloecke breit")
    obst = d[:, 1, :] == B.OBSTACLE
    check("Hindernis halbhoch (1 m = 4 Bloecke)", 1 <= obst.sum() <= 9 and (d[:, 1:5, :] == B.OBSTACLE).sum() == 4 * obst.sum()
          and (d[:, 5:, :] == B.OBSTACLE).sum() == 0, f"{int(obst.sum())} Zellen")
    # Spur + 3D-Punkte
    a = math.radians(23.0)
    rot = lambda x, y: (math.cos(a) * x - math.sin(a) * y, math.sin(a) * x + math.cos(a) * y)      # noqa: E731
    tr = builder.trail_cells(lay, [rot(1.1, 1.1), rot(3.1, 1.1), rot(3.1, 3.1)])
    pts = np.array([[*rot(1.0 + 0.05 * i, 2.0 + 0.05 * j), 1.3 + 0.05 * k] for i in range(5) for j in range(5) for k in range(5)])
    want = builder.compose(lay, have, builder.plan_2d(lay, md), builder.plan_3d(lay, pts), {1: tr})
    d = want.data
    n_trail = int((d[:, 0, :] == B.TRAIL0 + 1).sum())
    vox = (d >= B.VOX0) & (d < B.VOX0 + B.N_VOX)
    ys = np.nonzero(vox.any((0, 2)))[0]
    check("Spur faerbt den Boden (2 m + 2 m = 16 Bloecke)", 14 <= n_trail <= 20, f"{n_trail}")
    check("3D-Punkte in 1,3-1,5 m Hoehe -> Bloecke in Schicht 6", vox.sum() >= 1 and set(ys.tolist()) <= {6, 7}, f"Schichten {ys.tolist()}")
    lay2 = builder.Layout(scale=2.0, axis_deg=axis)
    w2 = builder.compose(lay2, B.Volume(lay2.ny), builder.plan_2d(lay2, md))
    check("anderer Massstab (2 Bloecke/m): Wand 5 hoch", (w2.data[:, 1:6, :] == B.WALL).any() and (w2.data[:, 6:, :] != B.AIR).sum() == 0)


# --- Fleet-Server-Ersatz ------------------------------------------------------------------------
class FleetStub:
    """Liefert /api/state, /api/map und das Raster wie fleet_server.py - Inhalt wird vom Test gesetzt."""

    def __init__(self):
        self.t0 = time.monotonic()
        self.version = 0
        self.md = None
        self.agents = []
        self.events = []
        stub = self

        class H(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *a):
                pass

            def do_GET(self):
                path = self.path.split("?")[0]
                if path == "/api/state":
                    body = json.dumps(stub.state()).encode()
                elif path == "/api/map":
                    body = json.dumps(stub.map()).encode()
                elif path == "/api/2d/map.png":
                    body = png_palette(stub.md.raster, [(0, 0, 0, 0)] * 3)
                else:
                    body = b"{}"
                self.send_response(200)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.httpd.daemon_threads = True
        self.url = f"http://127.0.0.1:{self.httpd.server_address[1]}"
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def set_map(self, md):
        self.md = md
        self.version += 1

    def state(self):
        return {"uptime_s": time.monotonic() - self.t0, "agents": self.agents, "events": self.events,
                "map": {"version": self.version, "wall_length_m": 20.0, "doors": 1},
                "engines": [{"name": "2d", "map": {"version": self.version}}], "comms": {"version": 0}}

    def map(self):
        md = self.md
        if md is None:
            return {"version": 0}
        h, w = md.raster.shape
        return {"version": self.version, "walls": md.walls.tolist(), "edges": [], "doors": md.doors.tolist(),
                "raster": {"url": f"/api/2d/map.png?v={self.version}", "origin": list(md.origin), "res": md.res,
                           "width": w, "height": h}}

    def stop(self):
        self.httpd.shutdown()


def agent(name, x, y, th, state="VERFOLGT", online=True):
    return {"name": name, "state": state, "online": online,
            "pose": {"x": x, "y": y, "theta": th, "theta_deg": math.degrees(th)}}


def world_matches(bridge, world):
    """Stimmt die Blockwelt des Nachbaus Zelle fuer Zelle mit dem Soll-Volumen ueberein? -> (ok, text)"""
    want = bridge.want
    exp = {}
    xs, ys, zs = np.nonzero(want.data != B.AIR)
    for x, y, z in zip(xs.tolist(), ys.tolist(), zs.tolist()):
        exp[(x + want.x0 + bridge.ox, y + bridge.oy, z + want.z0 + bridge.oz)] = bridge.palette[int(want.data[x, y, z])]
    got = world.snapshot()
    missing = sum(1 for k, v in exp.items() if got.get(k) != v)
    extra = sum(1 for k in got if k not in exp)
    return missing == 0 and extra == 0, f"{len(exp)} Bloecke, {missing} fehlen/falsch, {extra} zu viel"


def run_steps(bridge, n=40, until=None, pause=0.0):
    for _ in range(n):
        bridge.step()
        if until and until():
            return True
        if pause:
            time.sleep(pause)
    return until is None


def test_bridge():
    print("bridge")
    stub = FleetStub()
    world = FakeMinecraft(load_delay=0.15, fill_limit=300)
    srv = FakeRconServer(password="pw", world=world).start()
    tmp = tempfile.mkdtemp(prefix="mcbridge_")
    state_file = os.path.join(tmp, "state.json")
    logs = []
    opts = {"origin": (100, 64, -200), "state_file": state_file, "budget_s": 1.0}
    try:
        pool = RconPool(srv.host, srv.port, "pw").connect()
        br = Bridge(FleetApi(stub.url), pool, opts, log=logs.append)
        br.setup()
        stub.set_map(make_room(rot_deg=23.0))
        stub.agents = [agent("Alice", *_rot(23, 1.1, 1.1), math.radians(23.0))]
        stub.events = [{"id": 1, "t": 0, "text": "alt"}]
        ok = run_steps(br, 60, until=lambda: br.want is not None and br.pending == 0 and br.stats["fills"] > 0, pause=0.02)
        same, txt = world_matches(br, world)
        check("Welt des Nachbaus == Soll-Volumen (Zelle fuer Zelle)", ok and same, txt)
        check("Bau liegt am gewaehlten Ursprung", world.bounds()[1] == 64 and world.bounds()[4] == 74
              and abs(world.bounds()[0] - 100) < 12 and world.bounds()[5] <= -200 + 8, str(world.bounds()))
        check("Chunks wurden erst geladen (forceload), 'not loaded' wird wiederholt statt verloren",
              len(world.forced) > 0 and br.stats["not_loaded"] > 0 and same, f"{br.stats['not_loaded']} Wiederholungen")
        check("kleineres fill-Limit des Servers: Bruecke teilt kleiner", br.fill_limit == 300 and same, f"Limit {br.fill_limit}")
        check("Ausrichtung an den Waenden uebernommen", abs(br.layout.axis_deg - 23.0) < 0.3, f"{br.layout.axis_deg:.2f}")
        e = [x for x in world.entities if "lidar_Alice" in x["tags"]]
        ex = e[0] if e else None
        check("Figur wird erst geholt, wenn ihr Chunk geladen ist, und nur einmal", world.summoned_unloaded == 0 and len(e) == 1,
              f"{len(e)} Figur(en), {world.summoned_unloaded} in ungeladenem Chunk")
        check("Figur: geholt, benannt, eingefaerbt, auf Koerpergroesse", ex is not None and ex["name"] == "Alice"
              and world.teams.get("lidar_0", {}).get("color") == "aqua" and abs(ex["attributes"].get("minecraft:scale", 0) - 3.59) < 0.05,
              str(ex and (ex["name"], ex["attributes"])))
        check("Figur steht bei (1,1 m; 1,1 m) im Raum und blickt nach Norden",
              ex is not None and abs(ex["pos"][0] - 104.4) < 0.02 and abs(ex["pos"][2] - (-204.4)) < 0.02 and ex["pos"][1] == 65
              and abs(abs(ex["rot"][0]) - 180) < 0.5, str(ex and (ex["pos"], ex["rot"])))
        # Bewegung, Spur, Ereignis
        for i in range(1, 9):
            stub.agents = [agent("Alice", *_rot(23, 1.1 + 0.25 * i, 1.1), math.radians(23.0 - 90.0))]
            br.step()
        stub.events.append({"id": 2, "t": 0, "text": "Alice: Durchgang gefunden"})
        run_steps(br, 20, until=lambda: br.pending == 0 and not br.dirty)
        ex = [x for x in world.entities if "lidar_Alice" in x["tags"]][0]
        check("Figur laeuft mit (2 m nach Osten, Blick Osten = -90 Grad)", abs(ex["pos"][0] - 112.4) < 0.02 and abs(ex["rot"][0] + 90) < 0.5,
              str((ex["pos"], ex["rot"])))
        trail = [k for k, v in world.snapshot().items() if v == br.palette[B.TRAIL0]]
        check("Spur liegt als gefaerbter Boden hinter der Figur", len(trail) == 9 and all(k[1] == 64 and k[2] == -205 for k in trail),
              f"{len(trail)} Bloecke")
        chat = " ".join(world.chat)
        check("neue Ereignisse stehen im Chat, alte nicht", "Durchgang gefunden" in chat and '"[Lidar] alt"' not in chat)
        check("Bossbar zeigt die Kartenwerte", re.search(r"2[2-4] m² abgesucht", world.bossbars.get("lidar:karte", {}).get("name", "")) is not None,
              world.bossbars.get("lidar:karte", {}).get("name", "")[:70])
        # Karte aendert sich: Wand faellt weg -> Bloecke verschwinden
        md2 = make_room(rot_deg=23.0, w=6.0, h=4.0, door=(1.0, 5.0))
        stub.set_map(md2)
        n_before = world.blocks_changed
        run_steps(br, 30, until=lambda: br.md.version2d == stub.version and br.pending == 0 and not br.dirty)
        same, txt = world_matches(br, world)
        check("Kartenaenderung (breiterer Durchgang) wird nachgebaut, nur die Differenz geschickt",
              same and 0 < world.blocks_changed - n_before < 400, f"{world.blocks_changed - n_before} Bloecke geaendert; {txt}")
        errs = [e for e in world.errors if "not loaded" not in e[1] and "Too many" not in e[1] and "No entity" not in e[1]]
        check("keine abgelehnten Befehle (ausser den erwarteten)", not errs, str(errs[:2]))
        # Fleet-Server neu gestartet -> Karte weg -> Bau weg
        stub.t0 = time.monotonic() + 100
        stub.t0 = time.monotonic()
        br.fleet_uptime = 1000.0
        stub.md, stub.version, stub.agents = None, 0, []
        run_steps(br, 30, until=lambda: br.pending == 0 and not br.dirty and br.stats["steps"] > 3)
        check("Neustart des Fleet-Servers: alter Bau und Figur verschwinden", len(world.snapshot()) == 0 and not world.entities,
              f"{len(world.snapshot())} Bloecke, {len(world.entities)} Figuren")
        # wieder aufbauen, beenden, mit neuer Bruecke aufraeumen
        stub.set_map(make_room(rot_deg=-10.0))
        run_steps(br, 60, until=lambda: br.md.version2d == stub.version and br.pending == 0 and len(world.snapshot()) > 500, pause=0.02)
        n_built = len(world.snapshot())
        br.close()
        check("Beenden: Bau bleibt, Anzeige/Figuren/forceload weg", n_built > 500 and len(world.snapshot()) == n_built
              and not world.bossbars and not world.forced and os.path.exists(state_file), f"{n_built} Bloecke")
        br2 = Bridge(FleetApi(stub.url), pool, opts, log=logs.append)
        n = br2.clear_previous()
        check("clear: der gemerkte Bau wird vollstaendig entfernt", n == n_built and len(world.snapshot()) == 0 and not world.forced,
              f"{n} entfernt")
        check("clear ohne gemerkten Bau tut nichts", br2.clear_previous() is None)
        # --carve: Gelaende im Weg wird weggeraeumt
        world.all_loaded = True
        for x in range(100, 130):
            for z in range(-215, -200):
                world.blocks[(x, 66, z)] = "minecraft:dirt"
        br3 = Bridge(FleetApi(stub.url), pool, dict(opts, carve=True, state_file=""), log=logs.append)
        stub.set_map(make_room(rot_deg=0.0))
        run_steps(br3, 60, until=lambda: br3.want is not None and br3.pending == 0 and br3.stats["fills"] > 0)
        same, txt = world_matches(br3, world)
        check("--carve raeumt Gelaende im Baubereich weg", same and "minecraft:dirt" not in set(world.snapshot().values()), txt)
        pool.close()
    finally:
        srv.stop()
        stub.stop()


def _rot(deg, x, y):
    a = math.radians(deg)
    return math.cos(a) * x - math.sin(a) * y, math.sin(a) * x + math.cos(a) * y


# --- Ende zu Ende -------------------------------------------------------------------------------
def test_e2e(png=None, speed=4.0, seconds=14.0):
    print("e2e")
    import socket

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    url = f"http://127.0.0.1:{port}"
    world = FakeMinecraft(load_delay=0.1)
    srv = FakeRconServer(password="pw", world=world).start()
    procs = [subprocess.Popen([sys.executable, "fleet_server.py", "--host", "127.0.0.1", "--port", str(port), "--quiet",
                               "--status", "0"], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)]
    logs = []
    try:
        api = FleetApi(url)
        for _ in range(100):
            try:
                api.json("/api/state")
                break
            except Exception:      # noqa: BLE001
                time.sleep(0.1)
        procs.append(subprocess.Popen([sys.executable, "fleet_client.py", "replay", WALK, "--name", "Alice", "--server", url,
                                       "--speed", str(speed), "--quiet"], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT))
        pool = RconPool(srv.host, srv.port, "pw").connect()
        br = Bridge(api, pool, {"state_file": ""}, log=logs.append)
        br.setup()
        t0 = time.monotonic()
        sizes = []
        br.run(duration=seconds, status_every=0, on_step=lambda b, st: sizes.append(len(world.blocks)))
        run_steps(br, 40, until=lambda: br.pending == 0 and not br.dirty, pause=0.05)
        dt = time.monotonic() - t0
        blocks = world.snapshot()
        kinds = {}
        for v in blocks.values():
            kinds[v] = kinds.get(v, 0) + 1
        same, txt = world_matches(br, world)
        check("Aufnahme -> Fleet-Server -> Bruecke -> Bloecke", len(blocks) > 3000, f"{len(blocks)} Bloecke nach {dt:.0f} s: "
              + ", ".join(f"{k.split(':')[1]} {v}" for k, v in sorted(kinds.items(), key=lambda kv: -kv[1])))
        check("Welt == Soll-Volumen", same, txt)
        check("Waende, Boden und Spur sind dabei", kinds.get(B.PALETTE[B.WALL], 0) > 500 and kinds.get(B.PALETTE[B.FLOOR], 0) > 1000
              and kinds.get(B.PALETTE[B.TRAIL0], 0) > 10)
        grow = [b - a for a, b in zip(sizes, sizes[1:])]
        n_grow = sum(1 for g in grow if g > 0)
        check("der Bau waechst waehrend der Aufnahme (nicht erst am Ende)", n_grow >= 5 and sizes[len(sizes) // 3] > 500,
              f"{n_grow} Schritte mit Zuwachs, nach einem Drittel {sizes[len(sizes) // 3]} Bloecke")
        e = [x for x in world.entities if "lidar_Alice" in x["tags"]]
        check("Einsatzkraft laeuft als Figur mit", len(e) == 1 and world.counts["tp"] > 20, f"{world.counts['tp']} Versetzungen")
        errs = [x for x in world.errors if "not loaded" not in x[1] and "No entity" not in x[1]]
        check("Nachbau hat keinen Befehl abgelehnt", not errs and srv.protocol_violations == 0, str(errs[:2]))
        lat = pool.ms
        check("RCON-Last bleibt klein", br.stats["commands"] / dt < 400, f"{br.stats['commands'] / dt:.0f} Befehle/s, {lat:.2f} ms je Befehl")
        if png:
            from fleet.minecraft.preview import render_world

            render_world(world, png, title=f"test_minecraft.py e2e: {len(blocks)} Bloecke aus {WALK}")
            print(f"  Bild: {png}")
        br.close()
        pool.close()
    finally:
        for p in reversed(procs):
            p.terminate()
        for p in procs:
            try:
                p.wait(3)
            except subprocess.TimeoutExpired:
                p.kill()
        srv.stop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", default=None, help="nur diese Tests, z.B. rcon,blocks")
    ap.add_argument("--png", default=None, help="Schraegbild des Ende-zu-Ende-Baus schreiben")
    args = ap.parse_args()
    only = set(args.only.split(",")) if args.only else None
    t0 = time.perf_counter()
    tests = [("rcon", test_rcon, ()), ("blocks", test_blocks, ()), ("builder", test_builder, ()),
             ("bridge", test_bridge, ()), ("e2e", test_e2e, (args.png,))]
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
