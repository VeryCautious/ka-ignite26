#!/usr/bin/env python3
"""Minecraft-Bruecke: baut die Live-Karte der Lidar-Daten als Bloecke in eine Minecraft-Welt.

    Lidar -> fleet_client.py -> fleet_server.py --HTTP--> mc_bridge.py --RCON--> Minecraft-Server (Java Edition)

Waende wachsen raumhoch aus dem Boden, abgesuchter Boden wird gepflastert, jede Einsatzkraft laeuft als
leuchtende Figur mit Namensschild durch die Karte und zieht eine farbige Spur. Einrichtung des
Minecraft-Servers (RCON einschalten) und alle Einzelheiten: MINECRAFT.md.

Alles in einem (startet Fleet-Server und Sender selbst):
    py -3.13 mc_bridge.py live   --rcon 192.168.0.20 --password geheim --name Alice   # Laptop mit Lidar
    py -3.13 mc_bridge.py replay captures/scan_20261204_222842.csv --rcon 127.0.0.1 --password geheim --speed 4
    py -3.13 mc_bridge.py sim    --world office --agents 2 --rcon 127.0.0.1 --password geheim

An einen laufenden Fleet-Server haengen (beliebig viele Sender, wie in SERVER.md):
    py -3.13 mc_bridge.py run --server http://127.0.0.1:8765 --rcon 127.0.0.1 --password geheim

Hilfen:
    py -3.13 mc_bridge.py selftest --rcon 127.0.0.1 --password geheim    # prueft jeden Befehlstyp am echten Server
    py -3.13 mc_bridge.py clear    --rcon 127.0.0.1 --password geheim    # nimmt den Bau wieder heraus
    py -3.13 mc_bridge.py replay captures/scan_20261204_211110.csv --fake --preview vorschau.png   # ohne Minecraft

Passwort auch ueber die Umgebungsvariable MC_RCON_PASSWORD oder --password-file.
Abhaengigkeiten: numpy (dazu die des Fleet-Servers bei live/replay/sim); --preview braucht Pillow.
"""
import argparse
import os
import signal
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from fleet.minecraft import blocks as B  # noqa: E402
from fleet.minecraft.bridge import Bridge, FleetApi, default_options  # noqa: E402
from fleet.minecraft.rcon import RconError, RconPool  # noqa: E402


def add_common(p):
    g = p.add_argument_group("Minecraft-Server")
    g.add_argument("--rcon", default="127.0.0.1:25575", metavar="HOST[:PORT]",
                   help="RCON-Adresse des Minecraft-Servers (rcon.port in server.properties, Standard 25575)")
    g.add_argument("--password", default=None, help="RCON-Passwort (oder MC_RCON_PASSWORD / --password-file)")
    g.add_argument("--password-file", default=None, help="Datei, deren erste Zeile das RCON-Passwort ist")
    g.add_argument("--fake", action="store_true",
                   help="ohne Minecraft: eingebauter Nachbau des RCON-Servers (zum Ausprobieren, mit --preview)")
    g.add_argument("--origin", type=int, nargs=3, default=[0, -60, 0], metavar=("X", "Y", "Z"),
                   help="Block, auf dem der Kartenursprung liegt; Y = Bodenschicht des Baus "
                        "(flache Welt: -60 = erste freie Schicht, Standard)")
    g.add_argument("--dimension", default=None, help="andere Dimension, z.B. minecraft:the_end (Standard Oberwelt)")
    g = p.add_argument_group("Bau")
    g.add_argument("--scale", type=float, default=4.0, help="Bloecke je Meter (4 = 25-cm-Bloecke, 2 = wie ein "
                                                            "Minecraft-Haus begehbar, 10 = fein)")
    g.add_argument("--wall-height", type=float, default=2.5, help="m, Hoehe erkannter Waende")
    g.add_argument("--obstacle-height", type=float, default=1.0, help="m, Hoehe sonstiger Hindernisse")
    g.add_argument("--max-height", type=float, default=3.0, help="m, bis hierhin werden 3D-Punkte gebaut")
    g.add_argument("--mode", choices=("auto", "2d", "3d"), default="auto",
                   help="auto = 2D-Karte hochgezogen plus 3D-Punkte, 2d = ohne 3D, 3d = nur Boden + 3D-Punkte")
    g.add_argument("--align", default="auto", help="auto = Bau an der Hauptrichtung der Waende ausrichten, "
                                                    "off = Kartenrahmen lassen, oder Winkel in Grad")
    g.add_argument("--blocks", default="", metavar="NAME=BLOCK,...",
                   help=f"Blockarten aendern, z.B. wall=bricks,floor=oak_planks (Namen: {', '.join(B.NAMES)})")
    g.add_argument("--marker", default="minecraft:villager",
                   help="Figur je Einsatzkraft (z.B. minecraft:armor_stand), 'none' = keine")
    g.add_argument("--no-trail", action="store_true", help="keine farbige Spur der Einsatzkraefte")
    g.add_argument("--no-hud", action="store_true", help="keine Bossbar mit Kartenwerten")
    g.add_argument("--no-chat", action="store_true", help="Ereignisse und Funk nicht in den Chat schreiben")
    g.add_argument("--no-effects", action="store_true", help="keine Partikel an neu gebauten Waenden")
    g.add_argument("--day", action="store_true", help="beim Start Mittag und klares Wetter setzen")
    g.add_argument("--carve", action="store_true",
                   help="Bereich des Baus vorher leerraeumen (normale Welt mit Gelaende); sonst wird Luft angenommen")
    g.add_argument("--keep", action="store_true", help="alten Bau der letzten Sitzung beim Start stehen lassen")
    g.add_argument("--keep-loaded", action="store_true", help="forceload der Chunks beim Beenden nicht zuruecknehmen")
    g.add_argument("--max-commands", type=int, default=400, help="fill-Befehle je Schritt (Drossel)")
    g.add_argument("--state-file", default=os.path.join(ROOT, ".mc_bridge_state.json"),
                   help="merkt sich, wo der letzte Bau steht (fuer clear / Neustart)")
    g = p.add_argument_group("Ablauf")
    g.add_argument("--duration", type=float, default=0.0, help="nach so vielen Sekunden beenden (0 = Strg+C)")
    g.add_argument("--preview", default=None, metavar="PNG", help="nur mit --fake: Schraegbild des Baus (am Ende)")
    g.add_argument("--preview-every", type=float, default=0.0, metavar="S",
                   help="nur mit --fake: das Bild alle S Sekunden neu schreiben")
    g.add_argument("--gif", default=None, metavar="GIF", help="nur mit --fake: Zeitraffer des Baus als GIF")
    g.add_argument("--quiet", action="store_true", help="keine Statuszeilen")


def add_fleet(p):
    g = p.add_argument_group("Fleet-Server (wird selbst gestartet)")
    g.add_argument("--fleet-port", type=int, default=8765, help="Port des Fleet-Servers (Dashboard im Browser)")
    g.add_argument("--engines", default="2d,3d", help="Karten-Engines des Fleet-Servers")
    g.add_argument("--linger", type=float, default=4.0,
                   help="s nach dem Ende aller Sender weiterlaufen (Rest der Karte bauen); -1 = bis Strg+C")


def password_of(args):
    if args.password is not None:
        return args.password
    if args.password_file:
        with open(args.password_file, encoding="utf-8") as f:
            return f.readline().strip()
    return os.environ.get("MC_RCON_PASSWORD", "")


def options_of(args):
    o = default_options()
    o.update(origin=tuple(args.origin), dimension=args.dimension, scale=args.scale, wall_height=args.wall_height,
             obstacle_height=args.obstacle_height, max_height=args.max_height, mode=args.mode, align=args.align,
             trail=not args.no_trail, hud=not args.no_hud, chat=not args.no_chat, effects=not args.no_effects,
             day=args.day, carve=args.carve, keep=args.keep, keep_loaded=args.keep_loaded,
             max_commands=args.max_commands, state_file=args.state_file,
             marker=None if args.marker.lower() in ("none", "") else
             (args.marker if ":" in args.marker else "minecraft:" + args.marker),
             palette=B.apply_block_overrides(args.blocks))
    if not 0.5 <= o["scale"] <= 20:
        raise SystemExit("--scale: 0.5 bis 20 Bloecke je Meter")
    if o["align"] not in ("auto", "off"):
        try:
            float(o["align"])
        except ValueError:
            raise SystemExit("--align: auto, off oder ein Winkel in Grad") from None
    if o["marker"] and not all(c.isalnum() or c in "_:." for c in o["marker"]):
        raise SystemExit("--marker: unerlaubte Zeichen")
    return o


def connect(args):
    """-> (RconPool, FakeRconServer oder None)."""
    fake = None
    if args.fake:
        from fleet.minecraft.fakeserver import FakeRconServer

        fake = FakeRconServer(password="fake").start()
        host, port, pw = fake.host, fake.port, "fake"
        print(f"Nachgebauter Minecraft-Server (--fake) auf {host}:{port} - es wird KEIN echtes Minecraft benutzt")
        if args.state_file == os.path.join(ROOT, ".mc_bridge_state.json"):
            args.state_file = ""          # der Nachbau ist nach dem Lauf weg: nichts merken
    else:
        host, _, port = args.rcon.partition(":")
        port, pw = int(port or 25575), password_of(args)
        if not pw:
            raise SystemExit("RCON-Passwort fehlt: --password, --password-file oder MC_RCON_PASSWORD "
                             "(rcon.password in server.properties; siehe MINECRAFT.md)")
    pool = RconPool(host, port, pw)
    try:
        pool.connect()
    except RconError as e:
        raise SystemExit(f"Minecraft-Server: {e}\n  enable-rcon=true, rcon.port und rcon.password in "
                         f"server.properties gesetzt? Server neu gestartet? Firewall?") from None
    return pool, fake


class Children:
    """Selbst gestartete Prozesse (Fleet-Server, Sender); beendet sie zuverlaessig."""

    def __init__(self):
        self.procs = []

    def spawn(self, argv, quiet=True):
        out = subprocess.DEVNULL if quiet else None
        p = subprocess.Popen([sys.executable] + argv, cwd=ROOT, stdout=out, stderr=None if not quiet else subprocess.STDOUT)
        self.procs.append(p)
        return p

    def stop(self):
        for p in reversed(self.procs):
            if p.poll() is None:
                p.terminate()
        t_end = time.monotonic() + 3.0
        for p in self.procs:
            try:
                p.wait(max(0.1, t_end - time.monotonic()))
            except subprocess.TimeoutExpired:
                p.kill()


def start_fleet(args, kids):
    url = f"http://127.0.0.1:{args.fleet_port}"
    kids.spawn(["fleet_server.py", "--port", str(args.fleet_port), "--engines", args.engines, "--quiet", "--status", "0"])
    api = FleetApi(url)
    t_end = time.monotonic() + 20.0
    while time.monotonic() < t_end:
        try:
            api.json("/api/state")
            print(f"Fleet-Server laeuft: Dashboard http://127.0.0.1:{args.fleet_port}/  "
                  f"(weitere Sender: fleet_client.py live --name B --server http://<diese-ip>:{args.fleet_port})")
            return url
        except Exception:      # noqa: BLE001 - er faehrt noch hoch
            if kids.procs[0].poll() is not None:
                break
            time.sleep(0.2)
    kids.stop()
    raise SystemExit(f"Fleet-Server startet nicht auf Port {args.fleet_port} (belegt? --fleet-port waehlen)")


def run_bridge(args, url, kids=None, clients=()):
    opts = options_of(args)
    pool, fake = connect(args)
    logf = (lambda s: None) if args.quiet else (lambda s: print(s, flush=True))
    br = Bridge(FleetApi(url), pool, opts, log=lambda s: print(s, flush=True))
    stop_flag = {"stop": False}

    def on_signal(_sig, _frm):
        stop_flag["stop"] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    frames, t_prev, t_frame = [], [time.monotonic()], [time.monotonic()]
    ended = {"t": None}

    def on_step(bridge, _st):
        now = time.monotonic()
        if fake and args.preview and args.preview_every and now - t_prev[0] >= args.preview_every:
            t_prev[0] = now
            save_preview(fake, bridge, args.preview)
        if fake and args.gif and now - t_frame[0] >= 1.0:
            t_frame[0] = now
            frames.append(snapshot(fake))
        if clients and all(c.poll() is not None for c in clients) and ended["t"] is None:
            ended["t"] = now
            if getattr(args, "linger", -1) >= 0:
                print("Alle Sender sind fertig - baue den Rest der Karte", flush=True)

    def should_stop():
        if stop_flag["stop"]:
            return True
        lg = getattr(args, "linger", -1)
        return (ended["t"] is not None and lg >= 0 and time.monotonic() - ended["t"] >= lg and br.pending == 0)

    ox, oy, oz = opts["origin"]
    try:
        br.setup()
        print(f"Baue bei {ox} {oy} {oz}, {opts['scale']:g} Bloecke je Meter. In Minecraft:  /tp @s {ox} {oy + 20} {oz + 12}   "
              f"(Strg+C beendet; der Bau bleibt stehen, `mc_bridge.py clear` entfernt ihn)", flush=True)
        br.log = logf if args.quiet else br.log
        br.run(duration=args.duration or None, stop=should_stop, on_step=on_step,
               status_every=0 if args.quiet else 2.0)
    except RconError as e:
        print(f"Minecraft-Server: {e}", file=sys.stderr)
        return 1
    finally:
        if kids:
            kids.stop()
        if fake and args.gif:
            frames.append(snapshot(fake))
        if fake and args.preview:
            save_preview(fake, br, args.preview)
            print(f"Vorschau: {args.preview}")
        try:
            br.close()
        except RconError:
            pass
        s = br.stats
        print(f"Fertig: {s['blocks']:,} Bloecke in {s['fills']:,} fill-Befehlen, {s['commands']:,} RCON-Befehle, "
              f"{s['errors']} abgelehnt".replace(",", "."), flush=True)
        if fake:
            w = fake.world
            if w.errors:
                print(f"Nachbau: {len(w.errors)} abgelehnte Befehle, z.B. {w.errors[0]}")
            if args.gif and frames:
                save_gif(frames, args.gif)
                print(f"Zeitraffer: {args.gif}")
            fake.stop()
        pool.close()
    return 0


def snapshot(fake):
    w = fake.world
    with w.lock:
        teams = {sel: t.get("color") for t in w.teams.values() for sel in t["members"]}
        ents = []
        for e in w.entities:
            color = next((c for sel, c in teams.items() if any(f"tag={t}]" in sel for t in e["tags"])), None)
            ents.append({"pos": list(e["pos"]), "name": e["name"], "color": color,
                         "height": 1.95 * next(iter(e["attributes"].values()), 1.0)})
        return dict(w.blocks), ents


def save_preview(fake, bridge, path):
    from fleet.minecraft.preview import render

    blocks, ents = snapshot(fake)
    s = bridge.stats
    title = (f"Minecraft-Bau aus Lidar-Daten: {len(blocks):,} Bloecke, {s['fills']:,} fill-Befehle, "
             f"{bridge.md.free_area_m2():.0f} m² abgesucht").replace(",", ".")
    tmp = path + ".tmp.png"
    render(blocks, ents, tmp, title=title)
    os.replace(tmp, path)


def save_gif(frames, path, width=900):
    from fleet.minecraft.preview import render

    keys = [k for blocks, _e in frames for k in blocks]
    if not keys:
        return
    xs, ys, zs = zip(*keys)
    bounds = (min(xs), min(ys), min(zs), max(xs), max(ys), max(zs))
    imgs = [render(b, e, None, width=width, bounds=bounds, ss=1) for b, e in frames]
    imgs = [im.quantize(96) for im in imgs]
    imgs[0].save(path, save_all=True, append_images=imgs[1:] + [imgs[-1]] * 6, duration=180, loop=0)


# --- Unterkommandos -----------------------------------------------------------------------------
def cmd_run(args):
    return run_bridge(args, args.server)


def cmd_replay(args):
    kids = Children()
    url = start_fleet(args, kids)
    names = args.names.split(",") if args.names else [chr(ord("A") + i) for i in range(len(args.csv))]
    if len(names) != len(args.csv):
        raise SystemExit("--names: je Aufnahme ein Name")
    try:
        starts = [float(v) for v in str(args.start).split(",")]
    except ValueError:
        raise SystemExit("--start: Sekunden, je Aufnahme ein Wert mit Komma") from None
    starts = starts * len(args.csv) if len(starts) == 1 else starts
    if len(starts) != len(args.csv):
        raise SystemExit("--start: ein Wert oder je Aufnahme einer")
    clients = []
    for name, path, start in zip(names, args.csv, starts):
        argv = ["fleet_client.py", "replay", path, "--name", name, "--server", url, "--speed", str(args.speed), "--quiet"]
        if start:
            argv += ["--start", str(start)]
        clients.append(kids.spawn(argv))
        print(f"Spiele {path} als '{name}' ab (Tempo x{args.speed:g})")
    return run_bridge(args, url, kids, clients)


def cmd_live(args):
    kids = Children()
    url = start_fleet(args, kids)
    argv = ["fleet_client.py", args.source, "--name", args.name, "--server", url]
    if args.port:
        argv += ["--port", args.port]
    argv += args.client_args.split() if args.client_args else []
    args.linger = -1
    client = kids.spawn(argv + ["--quiet"])
    print(f"Lidar-Sender gestartet: {' '.join(argv)}")
    return run_bridge(args, url, kids, [client])


def cmd_sim(args):
    kids = Children()
    url = start_fleet(args, kids)
    clients = []
    for i in range(args.agents):
        argv = ["fleet_client.py", "sim", "--name", f"S{i + 1}", "--world", args.world, "--server", url, "--quiet"]
        if args.three_d:
            argv.append("--3d")
        argv += args.client_args.split() if args.client_args else []
        clients.append(kids.spawn(argv))
    args.linger = -1
    print(f"{args.agents} simulierte Einsatzkraefte in der Welt '{args.world}'")
    return run_bridge(args, url, kids, clients)


def cmd_clear(args):
    opts = options_of(args)
    pool, _fake = connect(args)
    br = Bridge(FleetApi("http://127.0.0.1:9"), pool, opts)
    n = br.clear_previous()
    br.cmd("bossbar remove lidar:karte")
    if n is None:
        print("Kein gemerkter Bau fuer diesen Server (Zustandsdatei leer). Nichts entfernt.")
    else:
        print(f"{n:,} Bloecke entfernt.".replace(",", "."))
    pool.close()
    return 0


def cmd_selftest(args):
    """Jeden Befehlstyp einmal am Server ausprobieren (ein Block am Ursprung, wird wieder entfernt)."""
    opts = options_of(args)
    pool, _fake = connect(args)
    x, y, z = opts["origin"]
    pre = f"execute in {opts['dimension']} run " if opts["dimension"] else ""
    tag = "lidar_selftest"
    steps = [
        ("Verbindung", "list", lambda r: "players" in r or "Spieler" in r),
        ("Chunk laden", f"{pre}forceload add {x} {z} {x} {z}", lambda r: "Marked" in r or "No chunks" in r),
        ("Block setzen (fill)", f"{pre}fill {x} {y} {z} {x} {y + 1} {z} {opts['palette'][B.WALL]}",
         lambda r: "filled" in r),
        ("Block lesen", f"{pre}execute if block {x} {y} {z} {opts['palette'][B.WALL]}", lambda r: "passed" in r),
        *[(f"Blockart {name}", f"{pre}fill {x} {y} {z} {x} {y} {z} {opts['palette'][i]}",
           lambda r: "filled" in r or "No blocks" in r) for name, i in B.NAMES.items() if i != B.AIR],
        ("Block entfernen", f"{pre}fill {x} {y} {z} {x} {y + 1} {z} minecraft:air", lambda r: "filled" in r),
        ("Figur holen", f'{pre}summon {opts["marker"] or "minecraft:villager"} {x}.5 {y} {z}.5 '
                        f'{{Tags:["lidar","{tag}"],NoAI:1b,Silent:1b,Invulnerable:1b,NoGravity:1b,Glowing:1b,'
                        f'CustomNameVisible:1b,CustomName:"Test"}}', lambda r: r.startswith("Summoned")),
        ("Figur versetzen", f"{pre}tp @e[tag={tag},limit=1] {x}.50 {y} {z}.50 90.0 0", lambda r: "Teleported" in r),
        ("Figur skalieren", f"attribute @e[tag={tag},limit=1] minecraft:scale base set 2.00", lambda r: "set to" in r),
        ("Team anlegen", "team add lidar_selftest", lambda r: "Created" in r or "already" in r),
        ("Team faerben", "team modify lidar_selftest color aqua", lambda r: "Updated" in r or "nothing" in r.lower()),
        ("Team beitreten", f"team join lidar_selftest @e[tag={tag}]", lambda r: "Added" in r),
        ("Partikel", f"{pre}particle minecraft:end_rod {x}.5 {y + 2}.0 {z}.5 0.50 0.1 0.50 0.01 10 force",
         lambda r: "Displaying" in r or "not visible" in r),      # "not visible": gerade schaut kein Spieler zu
        ("Bossbar anlegen", 'bossbar add lidar:selftest {"text":"Lidar-Selbsttest"}', lambda r: "Created" in r),
        ("Bossbar aendern", 'bossbar set lidar:selftest name {"text":"Lidar m² Test"}', lambda r: "renamed" in r or "changed" in r.lower()),
        ("Bossbar entfernen", "bossbar remove lidar:selftest", lambda r: "Removed" in r),
        ("Chat", 'tellraw @a {"text":"[Lidar] Selbsttest","color":"green"}', lambda r: r.strip() == "" or "No player" in r),       # ohne Spieler online gibt es keinen Empfaenger
        ("Figur entfernen", f"kill @e[tag={tag}]", lambda r: "Killed" in r),
        ("Team entfernen", "team remove lidar_selftest", lambda r: "Removed" in r),
        ("Chunk freigeben", f"{pre}forceload remove {x} {z} {x} {z}", lambda r: "Unmarked" in r or "No chunks" in r),
    ]
    bad = 0
    for i, (name, cmd, ok) in enumerate(steps):
        if i == 2:
            time.sleep(1.0)               # der Chunk braucht einen Moment
        try:
            r = pool.command(cmd)
        except RconError as e:
            r = f"RCON-Fehler: {e}"
        good = ok(r)
        bad += not good
        print(f"  [{'OK ' if good else 'FEHLER'}] {name:22s} {r.strip()[:110]!r}" + ("" if good else f"\n           Befehl: {cmd}"))
    print(f"\n{len(steps) - bad}/{len(steps)} Befehlstypen angenommen" +
          ("" if not bad else " - die abgelehnten bitte melden (Minecraft-Version dazu)"))
    pool.close()
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("run", help="an einen laufenden Fleet-Server haengen")
    p.add_argument("--server", default="http://127.0.0.1:8765", help="Adresse des Fleet-Servers")
    add_common(p)
    p.set_defaults(fn=cmd_run)
    p = sub.add_parser("replay", help="Aufnahme(n) abspielen: startet Fleet-Server + Sender + Bruecke")
    p.add_argument("csv", nargs="+", help="Aufnahme(n) von rplidar_capture.py, je Aufnahme eine Einsatzkraft")
    p.add_argument("--names", default="", help="Namen der Einsatzkraefte, mit Komma (Standard A,B,...)")
    p.add_argument("--speed", type=float, default=1.0, help="Abspieltempo")
    p.add_argument("--start", default="0", help="ab dieser Sekunde der Aufnahme; je Aufnahme ein Wert mit Komma (0,11.5)")
    add_fleet(p)
    add_common(p)
    p.set_defaults(fn=cmd_replay)
    p = sub.add_parser("live", help="Lidar an diesem Laptop: startet Fleet-Server + Sender + Bruecke")
    p.add_argument("--name", default="Lidar", help="Name der Einsatzkraft")
    p.add_argument("--port", default=None, help="serieller Port des Lidars (sonst automatisch)")
    p.add_argument("--source", default="live", choices=("live", "hand3d", "live3d"),
                   help="Quelle des Senders (hand3d = Lidar von Hand kippen, live3d = Zwei-Motor-Halterung)")
    p.add_argument("--client-args", default="", help="weitere Optionen fuer fleet_client.py (in Anfuehrungszeichen)")
    add_fleet(p)
    add_common(p)
    p.set_defaults(fn=cmd_live)
    p = sub.add_parser("sim", help="simulierte Einsatzkraefte (ohne Lidar): startet Fleet-Server + Sender + Bruecke")
    p.add_argument("--world", default="office", help="Welt aus worlds/ (office, house, warehouse)")
    p.add_argument("--agents", type=int, default=2, help="Zahl der simulierten Einsatzkraefte")
    p.add_argument("--3d", dest="three_d", action="store_true", help="simulierte Kipp-Halterung (3D-Punkte)")
    p.add_argument("--client-args", default="", help="weitere Optionen fuer fleet_client.py sim (in Anfuehrungszeichen)")
    add_fleet(p)
    add_common(p)
    p.set_defaults(fn=cmd_sim)
    p = sub.add_parser("clear", help="den zuletzt gebauten Bereich wieder leeren")
    add_common(p)
    p.set_defaults(fn=cmd_clear)
    p = sub.add_parser("selftest", help="jeden Befehlstyp am Minecraft-Server pruefen")
    add_common(p)
    p.set_defaults(fn=cmd_selftest)
    args = ap.parse_args()
    return args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
