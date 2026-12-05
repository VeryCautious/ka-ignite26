"""Hauptschleife der Minecraft-Bruecke.

Je Schritt (Standard 5 Hz):
    1. /api/state des Fleet-Servers lesen; hat sich eine Karte geaendert, Karte (2D: JSON + Raster-PNG,
       3D: points.bin) nachladen
    2. Soll-Volumen neu aufbauen (builder.compose), mit dem Ist-Volumen vergleichen (blocks.diff_boxes)
    3. Quader in der Naehe der Einsatzkraefte zuerst als fill-Befehle schicken (Zeit-/Mengenbudget je
       Schritt - der Rest folgt im naechsten Schritt), vorher die noetigen Chunks per forceload laden
    4. Figuren der Einsatzkraefte versetzen, Anzeige (Bossbar) und Chat (Ereignisse, Funk) nachfuehren

Alles, was in Minecraft landet, steht im Ist-Volumen bzw. traegt das Tag "lidar" - `clear()` nimmt es
wieder heraus. Der zuletzt bebaute Quader wird in einer kleinen Zustandsdatei gemerkt, damit ein
Neustart den alten Bau entfernen kann (der Kartenrahmen ist nach jedem Server-Neustart ein anderer).
"""
import http.client
import json
import math
import re
import time
from urllib.parse import urlparse

import numpy as np

from fleet.minecraft import blocks as B
from fleet.minecraft import builder
from fleet.minecraft.rcon import RconError

BOSSBAR = "lidar:karte"
TAG = "lidar"
TILE = 4                      # Chunks je Kachelkante beim forceload (4 -> 64 x 64 Bloecke, 16 Chunks je Befehl)
TILE_SHIFT = 6                # log2(TILE * 16)
_FILLED = re.compile(r"filled (\d+)")
_MAXIMUM = re.compile(r"maximum (\d+)")
ERR_MARKS = ("Unknown", "Incorrect", "Expected", "Invalid", "Can't", "Could not", "No entity", "Too many",
             "out of this world", "<--[HERE]")


class FleetApi:
    """Kleiner HTTP-Client (Keep-Alive) fuer den Fleet-Server."""

    def __init__(self, url, timeout=4.0):
        u = urlparse(url if "//" in url else "http://" + url)
        self.host, self.port, self.timeout = u.hostname, u.port or 80, timeout
        self.conn = None

    def get(self, path):
        for attempt in (0, 1):
            try:
                if self.conn is None:
                    self.conn = http.client.HTTPConnection(self.host, self.port, timeout=self.timeout)
                self.conn.request("GET", path)
                r = self.conn.getresponse()
                data = r.read()
                if r.status != 200:
                    raise OSError(f"HTTP {r.status} bei {path}")
                return data
            except (OSError, http.client.HTTPException):
                self.close()
                if attempt:
                    raise
        return b""

    def json(self, path):
        return json.loads(self.get(path))

    def close(self):
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass
            self.conn = None


def default_options():
    """Alle Einstellungen der Bruecke mit Standardwerten (mc_bridge.py bildet sie auf Optionen ab)."""
    return {
        "origin": (0, -60, 0),          # Block der Karten-(0,0) in Minecraft; y = Bodenschicht (flache Welt: -60)
        "dimension": None,              # z.B. "minecraft:the_end"; None = Oberwelt
        "scale": 4.0,                   # Bloecke je Meter
        "wall_height": 2.5, "obstacle_height": 1.0, "door_height": 2.0, "max_height": 3.0,   # Meter
        "align": "auto",                # auto / off / Winkel in Grad
        "mode": "auto",                 # auto (2D hochgezogen + 3D-Punkte) / 2d (ohne 3D) / 3d (nur Boden + 3D-Punkte)
        "trail": True, "marker": "minecraft:villager", "marker_height": 1.75,
        "hud": True, "chat": True, "effects": True, "day": False,
        "carve": False,                 # True: Quader vorher leerraeumen (normale Welt), sonst wird Luft angenommen
        "keep": False,                  # True: alten Bau beim Start stehen lassen
        "keep_loaded": False,           # True: forceload beim Beenden nicht zuruecknehmen
        "max_commands": 400, "budget_s": 0.25,   # je Schritt
        "period": 0.2,                  # s zwischen Schritten
        "state_file": ".mc_bridge_state.json",
        "palette": None,
    }


class Bridge:
    def __init__(self, api, rcon, options=None, log=print):
        self.api, self.rcon, self.log = api, rcon, log
        o = default_options()
        o.update(options or {})
        self.o = o
        self.ox, self.oy, self.oz = (int(v) for v in o["origin"])
        self.prefix = f"execute in {o['dimension']} run " if o["dimension"] else ""
        self.palette = dict(o["palette"] or B.PALETTE)
        axis0 = 0.0
        self.axis_locked = o["align"] != "auto"
        if o["align"] not in ("auto", "off"):
            axis0 = float(o["align"])
        self.layout = builder.Layout(o["scale"], axis0, o["wall_height"], o["obstacle_height"], o["door_height"],
                                     o["max_height"])
        self.axis_len = 0.0                     # Wandlaenge, aus der die Ausrichtung stammt
        self.snap = builder.SnapLines()         # haelt Wandlinien ueber Kartenversionen ruhig
        self.prev_wall = None                   # Wandzellen des vorigen Plans (bleiben stehen, solange belegt)
        self.have = B.Volume(self.layout.ny, B.UNKNOWN if o["carve"] else B.AIR)
        self.want = None
        self.md = builder.MapData()
        self.dirty = False                      # Soll-Volumen neu aufbauen
        self.pending = 0                        # Quader, die noch nicht geschickt sind
        self.fill_limit = B.FILL_LIMIT
        self.forced = set()                     # per forceload geladene Kacheln (tx, tz), je TILE x TILE Chunks
        self.agents = {}                        # name -> dict(idx, summoned, pos, yaw, trail, n_trail)
        self.last_event = None
        self.last_comms = None
        self.radio_seen = set()
        self.fleet_uptime = None
        self.t_map3d = 0.0
        self.hud_text = None
        self.hud_players = 0.0
        self.t_state_saved = 0.0
        self.saved_box = None
        self.not_loaded_since = None
        self.warned = set()
        self.stats = {"blocks": 0, "fills": 0, "commands": 0, "steps": 0, "not_loaded": 0, "errors": 0,
                      "rebuilds": 0, "build_ms": 0.0}

    # --- kleine Helfer ------------------------------------------------------------------------
    def cmd(self, text):
        """Ein Befehl ueber die Hauptverbindung; Antworttext oder None bei Verbindungsfehler."""
        try:
            self.stats["commands"] += 1
            return self.rcon.command(text)
        except RconError as e:
            self._warn("rcon", f"RCON: {e}")
            return None

    def _warn(self, key, text):
        if key not in self.warned:
            self.warned.add(key)
            self.log("WARNUNG: " + text)

    def _lower_limit(self, resp):
        """Server lehnt einen fill als zu gross ab: sein Limit aus der Meldung uebernehmen, sonst halbieren."""
        m = _MAXIMUM.search(resp)
        new = int(m.group(1)) if m else self.fill_limit // 2
        self.fill_limit = max(1, min(new, self.fill_limit - 1))
        self._warn("limit", f"Server erlaubt hoechstens {self.fill_limit} Bloecke je fill - teile kleiner")

    @staticmethod
    def is_error(resp):
        return resp is not None and any(m in resp for m in ERR_MARKS)

    def _abs(self, box):
        x0, y0, z0, x1, y1, z1 = box
        return x0 + self.ox, y0 + self.oy, z0 + self.oz, x1 + self.ox, y1 + self.oy, z1 + self.oz

    def _text(self, text, color=None):
        """Textbaustein fuer tellraw/bossbar (gueltig als JSON und als SNBT neuerer Versionen)."""
        d = {"text": text}
        if color:
            d["color"] = color
        return json.dumps(d, ensure_ascii=False, separators=(",", ":"))

    # --- Start / Ende -------------------------------------------------------------------------
    def setup(self):
        resp = self.rcon.command("list")          # wirft RconError, wenn der Server nicht antwortet
        self.log(f"Minecraft-Server antwortet: {resp.strip()[:80]}")
        self.cmd(f"kill @e[tag={TAG}]")
        if not self.o["keep"]:
            self.clear_previous()
        if self.o["day"]:
            self.cmd("time set noon")
            self.cmd("weather clear")
        if self.o["hud"]:
            self.cmd(f"bossbar add {BOSSBAR} {self._text('LIDAR-Karte: warte auf Daten')}")
            self.cmd(f"bossbar set {BOSSBAR} color blue")
            self.cmd(f"bossbar set {BOSSBAR} players @a")
        if self.o["chat"]:
            self.cmd(f"tellraw @a {self._text('[Lidar] Bruecke verbunden - die Karte entsteht live aus den Lidar-Daten', 'green')}")

    def close(self):
        """Figuren und Anzeige entfernen, Chunks freigeben; die Bloecke bleiben stehen."""
        self.cmd(f"kill @e[tag={TAG}]")
        for name in list(self.agents):
            self.cmd(f"team remove lidar_{self.agents[name]['idx']}")
        if self.o["hud"]:
            self.cmd(f"bossbar remove {BOSSBAR}")
        self.save_state(force=True)
        if not self.o["keep_loaded"]:
            self.unforce()

    def unforce(self):
        for tx, tz in sorted(self.forced):
            x0, z0 = tx * TILE * 16, tz * TILE * 16
            self.cmd(f"{self.prefix}forceload remove {x0} {z0} {x0 + TILE * 16 - 1} {z0 + TILE * 16 - 1}")
        self.forced.clear()

    # --- Zustandsdatei (wo steht der letzte Bau?) ------------------------------------------------
    def _state_key(self):
        host = getattr(getattr(self.rcon, "main", self.rcon), "host", "?")
        port = getattr(getattr(self.rcon, "main", self.rcon), "port", "?")
        return f"{host}:{port}|{self.o['dimension'] or 'minecraft:overworld'}"

    def _load_state(self):
        try:
            with open(self.o["state_file"], encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def save_state(self, force=False):
        if not self.o["state_file"]:
            return
        ub = self.have.used_bounds()
        box = None if ub is None else list(self._abs(ub))
        if box is not None and self.saved_box is not None:     # nur wachsen lassen: alles je Bebaute abdecken
            s = self.saved_box
            box = [min(box[0], s[0]), min(box[1], s[1]), min(box[2], s[2]),
                   max(box[3], s[3]), max(box[4], s[4]), max(box[5], s[5])]
        elif box is None:
            box = self.saved_box
        now = time.monotonic()
        if not force and (box == self.saved_box or now - self.t_state_saved < 2.0):
            return
        self.saved_box, self.t_state_saved = box, now
        st = self._load_state()
        if box is None:
            st.pop(self._state_key(), None)
        else:
            st[self._state_key()] = {"box": box, "t": round(time.time(), 1)}
        try:
            with open(self.o["state_file"], "w", encoding="utf-8") as f:
                json.dump(st, f, indent=1)
        except OSError as e:
            self._warn("state", f"Zustandsdatei {self.o['state_file']}: {e}")

    def clear_previous(self):
        """Den in der Zustandsdatei gemerkten Bau entfernen. -> Zahl der geleerten Bloecke oder None."""
        st = self._load_state().get(self._state_key())
        if not st or not st.get("box"):
            return None
        n = self.clear_box(st["box"])
        self.saved_box = None
        self.save_state(force=True)
        return n

    def clear_box(self, box, timeout=30.0):
        """Absoluten Quader mit Luft fuellen (Chunks vorher laden). -> Zahl der entfernten Bloecke."""
        x0, y0, z0, x1, y1, z1 = (int(v) for v in box)
        self.log(f"Entferne alten Bau {x0} {y0} {z0} .. {x1} {y1} {z1}")
        self._ensure_loaded([(x0, y0, z0, x1, y1, z1)])
        todo = B._split((x0, y0, z0, x1, y1, z1), self.fill_limit)
        removed, t_end = 0, time.monotonic() + timeout
        while todo and time.monotonic() < t_end:
            cmds = [f"{self.prefix}fill {b[0]} {b[1]} {b[2]} {b[3]} {b[4]} {b[5]} minecraft:air" for b in todo]
            res = self.rcon.run_many(cmds)
            again = []
            for b, r in zip(todo, res):
                if r is None or "not loaded" in r:
                    again.append(b)
                elif "Too many" in r:
                    self._lower_limit(r)
                    again.extend(B._split(b, self.fill_limit))
                else:
                    m = _FILLED.search(r)
                    removed += int(m.group(1)) if m else 0
            todo = again
            if todo:
                time.sleep(0.25)
        if todo:
            self._warn("clear", "alter Bau nicht vollstaendig entfernt (Chunks nicht geladen? Server pausiert ohne Spieler?)")
        self.cmd(f"kill @e[tag={TAG}]")
        if not self.o["keep_loaded"]:
            self.unforce()
        return removed

    # --- Chunks -------------------------------------------------------------------------------
    def _force_tiles(self, tiles):
        """Kacheln (je TILE x TILE Chunks) per forceload laden, soweit noch nicht geschehen."""
        for tx, tz in sorted(set(tiles) - self.forced):
            x0, z0 = tx * TILE * 16, tz * TILE * 16
            x1, z1 = x0 + TILE * 16 - 1, z0 + TILE * 16 - 1
            r = self.cmd(f"{self.prefix}forceload add {x0} {z0} {x1} {z1}")
            if r is None:
                continue
            if self.is_error(r) and "No chunks" not in r:
                self._warn("forceload", f"forceload abgelehnt: {r.strip()[:120]}")
            self.forced.add((tx, tz))

    def _ensure_loaded(self, boxes_abs):
        """Alle Chunks unter den (absoluten) Quadern laden."""
        sh = TILE_SHIFT
        need = set()
        for x0, _y0, z0, x1, _y1, z1 in boxes_abs:
            for tx in range(x0 >> sh, (x1 >> sh) + 1):
                for tz in range(z0 >> sh, (z1 >> sh) + 1):
                    need.add((tx, tz))
        self._force_tiles(need)

    # --- Daten vom Fleet-Server -----------------------------------------------------------------
    def fetch(self):
        """-> state-dict oder None (Fleet-Server nicht erreichbar)."""
        try:
            st = self.api.json("/api/state")
        except (OSError, ValueError, http.client.HTTPException) as e:
            self._warn("fleet", f"Fleet-Server nicht erreichbar ({e}) - versuche es weiter")
            return None
        self.warned.discard("fleet")
        up = st.get("uptime_s") or 0.0
        if self.fleet_uptime is not None and up + 2.0 < self.fleet_uptime:
            self.log("Fleet-Server wurde neu gestartet - Karte wird neu aufgebaut")
            self.reset_map()
        self.fleet_uptime = up
        engines = {e["name"]: e for e in st.get("engines", [])}
        try:
            v2 = (engines.get("2d") or {}).get("map", {}).get("version", 0)
            if "2d" in engines and v2 != self.md.version2d:
                self._fetch_2d(v2)
            e3 = engines.get("3d") or engines.get("recon3d")
            if e3 and self.o["mode"] != "2d":
                v3 = e3.get("map", {}).get("version", 0)
                now = time.monotonic()
                if v3 != self.md.version3d and e3.get("map", {}).get("count", 0) and now - self.t_map3d >= 2.0:
                    self.t_map3d = now
                    self._fetch_3d(e3["name"], v3)
        except (OSError, ValueError, KeyError, http.client.HTTPException) as e:
            self._warn("map", f"Karte nicht lesbar ({type(e).__name__}: {e})")
        return st

    def _fetch_2d(self, version):
        m = self.api.json("/api/map?points=0")
        md, ras = self.md, m.get("raster") or {}
        md.walls = np.asarray(m.get("walls") or [], float).reshape(-1, 4)
        md.edges = np.asarray(m.get("edges") or [], float).reshape(-1, 4)
        md.doors = np.asarray(m.get("doors") or [], float).reshape(-1, 4)
        if ras.get("width") and ras.get("height") and m.get("version"):
            md.raster = builder.decode_png_indexed(self.api.get(ras["url"]))
            md.origin, md.res = (float(ras["origin"][0]), float(ras["origin"][1])), float(ras["res"])
        md.version2d = version
        self._maybe_align()
        self.dirty = True

    def _fetch_3d(self, engine, version):
        m = self.api.json(f"/api/map?engine={engine}")
        pts = m.get("points") or {}
        if pts.get("url") and pts.get("count"):
            raw = self.api.get(pts["url"])
            self.md.points3d = np.frombuffer(raw[:len(raw) // 12 * 12], "<f4").reshape(-1, 3)
        self.md.version3d = version
        self.dirty = True

    def _maybe_align(self):
        """Hauptrichtung der Waende einmal festlegen (und nur bei deutlich mehr Wand noch einmal aendern):
        jede Aenderung dreht den ganzen Bau."""
        if self.o["align"] != "auto":
            return
        axis, total, share = builder.dominant_axis(self.md.walls)
        if total < 6.0 or share < 0.5:
            return
        if self.axis_locked and (total < 3.0 * self.axis_len or abs(axis - self.layout.axis_deg) < 2.0):
            return
        self.log(f"Ausrichtung: Waende liegen bei {axis:+.1f} Grad ({total:.0f} m Wand) - Bau wird daran ausgerichtet")
        self.layout = self.layout.with_axis(axis)
        self.axis_locked, self.axis_len = True, total
        self.snap, self.prev_wall = builder.SnapLines(), None

    def reset_map(self):
        self.md = builder.MapData()
        for a in self.agents.values():
            a["trail"] = []
        if self.o["align"] == "auto":
            self.axis_locked, self.axis_len = False, 0.0
            self.layout = self.layout.with_axis(0.0)
        self.snap, self.prev_wall = builder.SnapLines(), None
        self.last_event = None
        self.dirty = True

    # --- Bloecke --------------------------------------------------------------------------------
    def rebuild(self):
        t0 = time.perf_counter()
        mode = self.o["mode"]
        plan = builder.plan_2d(self.layout, self.md, self.snap, self.prev_wall)
        self.prev_wall = plan["wall"]
        vox = builder.plan_3d(self.layout, self.md.points3d) if mode != "2d" and len(self.md.points3d) else None
        trails = None
        if self.o["trail"]:
            trails = {a["idx"]: builder.trail_cells(self.layout, a["trail"]) for a in self.agents.values() if a["trail"]}
        self.want = builder.compose(self.layout, self.have, plan, vox, trails, extrude=mode != "3d")
        self.dirty = False
        self.stats["rebuilds"] += 1
        self.stats["build_ms"] = (time.perf_counter() - t0) * 1000.0

    def send_blocks(self):
        """Unterschiede Soll/Ist als fill-Befehle schicken (Budget je Schritt). -> geschickte Quader."""
        if self.want is None:
            return 0
        if self.want.data.shape != self.have.data.shape:
            self.dirty = True
            return 0
        boxes = B.diff_boxes(self.want, self.have, self.fill_limit)
        self.pending = len(boxes)
        if not boxes:
            self.not_loaded_since = None
            return 0
        # nah an den Einsatzkraeften zuerst: die Karte waechst sichtbar um sie herum
        focus = [a["block"] for a in self.agents.values() if a.get("block") is not None] or [(0.0, 0.0)]
        fx, fz = np.asarray(focus, float).T
        cen = np.array([[(b[0] + b[3]) / 2.0, (b[2] + b[5]) / 2.0] for _t, b in boxes])
        dist = np.min(np.hypot(cen[:, :1] - fx[None, :], cen[:, 1:] - fz[None, :]), axis=1)
        order = np.argsort(dist, kind="stable")[:self.o["max_commands"]]
        batch = [boxes[i] for i in order.tolist()]
        absb = [self._abs(b) for _t, b in batch]
        self._ensure_loaded(absb)
        cmds = [f"{self.prefix}fill {a[0]} {a[1]} {a[2]} {a[3]} {a[4]} {a[5]} {self.palette[t]}"
                for (t, _b), a in zip(batch, absb)]
        res = self.rcon.run_many(cmds, self.o["budget_s"])
        sent, not_loaded, solid = 0, 0, []
        for (t, b), a, r, c in zip(batch, absb, res, cmds):
            if r is None:
                continue
            self.stats["commands"] += 1
            if "not loaded" in r:
                not_loaded += 1
                continue
            if "Too many" in r:
                self._lower_limit(r)
                continue
            if self.is_error(r) and "No blocks" not in r:
                self.stats["errors"] += 1
                self._warn("fill:" + r[:40], f"fill abgelehnt: {r.strip()[:160]}  [{c[:120]}]")
            B.mark_sent(self.have, t, b)
            sent += 1
            self.stats["fills"] += 1
            self.stats["blocks"] += (b[3] - b[0] + 1) * (b[4] - b[1] + 1) * (b[5] - b[2] + 1)
            if t not in (B.AIR, B.FLOOR) and not B.TRAIL0 <= t < B.TRAIL0 + B.N_TRAIL:
                solid.append(a)
        self.pending -= sent
        self.stats["not_loaded"] += not_loaded
        if not_loaded and not sent:
            now = time.monotonic()
            self.not_loaded_since = self.not_loaded_since or now
            if now - self.not_loaded_since > 8.0:
                self._warn("paused", "Chunks werden nicht geladen. Ist der Server ohne Spieler pausiert? Einem Spieler "
                                     "beitreten oder pause-when-empty-seconds=-1 in server.properties setzen.")
        elif sent:
            self.not_loaded_since = None
        if self.o["effects"] and solid:
            fx_cmds = []
            for a in solid[:6]:
                cx, cz, top = (a[0] + a[3] + 1) / 2.0, (a[2] + a[5] + 1) / 2.0, a[4] + 1.2
                dx, dz = (a[3] - a[0] + 1) / 4.0, (a[5] - a[2] + 1) / 4.0
                n = int(min(40, 4 + (a[3] - a[0] + a[5] - a[2]) * 2))
                fx_cmds.append(f"{self.prefix}particle minecraft:end_rod {cx:.1f} {top:.1f} {cz:.1f} "
                               f"{dx:.2f} 0.1 {dz:.2f} 0.01 {n} force")
            self.rcon.run_many(fx_cmds, 0.05)
            self.stats["commands"] += len(fx_cmds)
        return sent

    # --- Einsatzkraefte ---------------------------------------------------------------------------
    def update_agents(self, st):
        seen = set()
        for a in st.get("agents", []):
            name, pose = a["name"], a.get("pose")
            seen.add(name)
            ag = self.agents.get(name)
            if ag is None:
                ag = self.agents[name] = {"idx": len(self.agents), "summoned": False, "sent": None, "block": None,
                                          "trail": [], "online": False}
            ag["online"] = bool(a.get("online"))
            if pose is None:
                continue
            x, y, th = float(pose["x"]), float(pose["y"]), float(pose["theta"])
            bx, bz = self.layout.to_block_f([[x, y]])[0]
            ag["block"] = (float(bx), float(bz))
            if a.get("state") == "VERFOLGT" and ag["online"]:
                tr = ag["trail"]
                if not tr or math.hypot(x - tr[-1][0], y - tr[-1][1]) >= 0.5 / self.layout.scale + 0.05:
                    tr.append((x, y))
                    self.dirty = self.dirty or self.o["trail"]
            if not self.o["marker"]:
                continue
            px, py, pz = self.ox + bx, self.oy + 1, self.oz + bz
            yaw = self.layout.yaw_deg(th)
            tag = f"{TAG}_{name}"
            if not ag["summoned"]:
                ix, iz = int(math.floor(px)), int(math.floor(pz))
                self._ensure_loaded([(ix, py, iz, ix, py, iz)])
                # Erst wenn der Chunk wirklich geladen ist: eine Figur in einem ungeladenen Chunk entsteht
                # zwar, ist aber fuer tp/team/attribute unauffindbar (und wuerde spaeter doppelt geholt).
                r = self.cmd(f"{self.prefix}execute if loaded {ix} {py} {iz}")
                if r is None or "failed" in r:
                    continue
                self.cmd(f"kill @e[tag={tag}]")       # Rest einer frueheren Sitzung
                if self._summon(name, tag, ag["idx"], px, py, pz) is False:
                    continue
                ag["summoned"] = True
            key = (round(px, 2), round(pz, 2), round(yaw))
            if key != ag["sent"]:
                r = self.cmd(f"{self.prefix}tp @e[tag={tag},limit=1] {px:.2f} {py} {pz:.2f} {yaw:.1f} 0")
                if r is not None and "No entity" in r:
                    ag["summoned"] = False            # Figur weg (Chunk entladen, getoetet): neu holen
                else:
                    ag["sent"] = key
        for name in [n for n in self.agents if n not in seen]:
            ag = self.agents.pop(name)
            if ag["summoned"]:
                self.cmd(f"kill @e[tag={TAG}_{name}]")

    def _summon(self, name, tag, idx, px, py, pz):
        """Figur holen, einfaerben, auf Koerpergroesse bringen. -> False, wenn es (noch) nicht ging."""
        base = (f'Tags:["{TAG}","{tag}"],NoAI:1b,Silent:1b,Invulnerable:1b,PersistenceRequired:1b,'
                f'NoGravity:1b,Glowing:1b,CustomNameVisible:1b')
        # Schreibweise des Namens haengt von der Minecraft-Version ab (ab 1.21.5 Textbaustein, davor JSON-Text)
        variants = [base + f',CustomName:"{name}"', base + ',CustomName:\'{"text":"' + name + '"}\'', base]
        resp = None
        for nbt in variants:
            resp = self.cmd(f"{self.prefix}summon {self.o['marker']} {px:.2f} {py} {pz:.2f} {{{nbt}}}")
            if resp is None:
                return False
            if resp.startswith("Summoned"):
                break
            if "not loaded" in resp or "Unable to summon" in resp:
                return False
        else:
            self._warn("summon", f"Figur konnte nicht geholt werden: {(resp or '').strip()[:160]}")
            return False
        color = B.AGENT_COLORS[idx % len(B.AGENT_COLORS)]
        self.cmd(f"team add lidar_{idx}")
        self.cmd(f"team modify lidar_{idx} color {color}")
        self.cmd(f"team join lidar_{idx} @e[tag={tag}]")
        if self.o["marker_height"] and self.o["marker"].endswith(("villager", "zombie", "skeleton", "armor_stand")):
            f = min(16.0, max(0.0625, self.o["marker_height"] * self.layout.scale / 1.95))
            if abs(f - 1.0) > 0.05:      # Name der Eigenschaft: neu "minecraft:scale", 1.20.5-1.21.1 "generic.scale"
                r = self.cmd(f"attribute @e[tag={tag},limit=1] minecraft:scale base set {f:.2f}")
                if self.is_error(r):
                    r = self.cmd(f"attribute @e[tag={tag},limit=1] minecraft:generic.scale base set {f:.2f}")
                if self.is_error(r):
                    self._warn("scale", "Figur bleibt in Normalgroesse (Eigenschaft scale gibt es erst ab Minecraft 1.20.5)")
        if self.o["chat"]:
            self.cmd(f"tellraw @a {self._text(f'[Lidar] {name} ist in der Karte', color)}")
        return True

    # --- Anzeige ----------------------------------------------------------------------------------
    def update_hud(self, st):
        if not self.o["hud"]:
            return
        m = st.get("map") or {}
        online = [a["name"] for a in st.get("agents", []) if a.get("online")]
        area = self.md.free_area_m2()
        text = (f"LIDAR live | {area:.0f} m² abgesucht | {m.get('wall_length_m') or 0:.0f} m Wand | "
                f"{m.get('doors') or 0} Durchgaenge | " + (", ".join(online) if online else "kein Signal"))
        if text != self.hud_text:
            self.hud_text = text
            self.cmd(f"bossbar set {BOSSBAR} name {self._text(text)}")
            self.cmd(f"bossbar set {BOSSBAR} color {'green' if online else 'red'}")
        now = time.monotonic()
        if now - self.hud_players > 3.0:              # neu beigetretene Spieler sehen die Leiste auch
            self.hud_players = now
            self.cmd(f"bossbar set {BOSSBAR} players @a")

    def update_chat(self, st):
        if not self.o["chat"]:
            return
        ev = st.get("events") or []
        if self.last_event is None:                   # alte Ereignisse nicht nachreichen
            self.last_event = max([e["id"] for e in ev], default=0)
        new = [e for e in ev if e["id"] > self.last_event]
        for e in new[-4:]:
            self.cmd(f"tellraw @a {self._text('[Lidar] ' + str(e.get('text', ''))[:200], 'gray')}")
        if new:
            self.last_event = max(e["id"] for e in new)
        cv = (st.get("comms") or {}).get("version")
        if cv is not None and cv != self.last_comms:  # Funk: fertige Transkripte in den Chat
            first = self.last_comms is None
            self.last_comms = cv
            try:
                items = self.api.json("/api/comms?limit=8").get("items", [])
            except (OSError, ValueError, http.client.HTTPException):
                return
            for it in reversed(items):
                if it.get("transcript") and it["id"] not in self.radio_seen:
                    self.radio_seen.add(it["id"])
                    if not first:
                        idx = self.agents.get(it.get("agent"), {}).get("idx", 0)
                        self.cmd("tellraw @a " + self._text(f"<Funk {it.get('agent')}> {it['transcript'][:240]}",
                                                            B.AGENT_COLORS[idx % len(B.AGENT_COLORS)]))

    # --- Schritt / Schleife -----------------------------------------------------------------------
    def step(self):
        """Ein Durchlauf. -> state-dict des Fleet-Servers oder None."""
        self.stats["steps"] += 1
        st = self.fetch()
        if st is not None:
            self.update_agents(st)
        if self.dirty:
            self.rebuild()
        self.send_blocks()
        if st is not None:
            self.update_hud(st)
            self.update_chat(st)
        self.save_state()
        return st

    def status_line(self, st=None):
        s = self.stats
        who = []
        for a in (st or {}).get("agents", []):
            p = a.get("pose")
            who.append(f"{a['name']} " + (f"({p['x']:+.1f}, {p['y']:+.1f})" if p else "(sucht)"))
        return (f"Minecraft: {s['blocks']:,} Bloecke in {s['fills']:,} fill-Befehlen, offen {self.pending}, "
                f"RCON {getattr(self.rcon, 'ms', 0.0):.1f} ms | Karte v{self.md.version2d}, "
                f"{self.md.free_area_m2():.0f} m² | " + (", ".join(who) or "keine Einsatzkraft"))

    def run(self, duration=None, stop=None, on_step=None, status_every=2.0):
        t_end = None if duration is None else time.monotonic() + duration
        t_status = time.monotonic()
        while (t_end is None or time.monotonic() < t_end) and not (stop and stop()):
            t0 = time.monotonic()
            st = self.step()
            if on_step:
                on_step(self, st)
            if status_every and t0 - t_status >= status_every:
                t_status = t0
                self.log(self.status_line(st))
            rest = self.o["period"] - (time.monotonic() - t0)
            if rest > 0:
                time.sleep(rest)
