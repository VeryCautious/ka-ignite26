"""Nachgebauter Minecraft-RCON-Server: versteht die Befehle, die die Bruecke schickt, und fuehrt
eine Blockwelt im Speicher. Fuer Tests (test_minecraft.py), fuer die Vorschau ohne Minecraft
(mc_bridge.py --fake) und zum Ausprobieren.

Er bildet die Eigenheiten nach, an denen eine Bruecke scheitern kann:
  - genau ein RCON-Paket je Lesevorgang, sonst wird die Verbindung geschlossen (wie Minecraft)
  - fill hoechstens 32768 Bloecke ("Too many blocks ...")
  - Bloecke nur in geladenen Chunks ("That position is not loaded"); geladen wird per forceload,
    auf Wunsch erst nach einer Verzoegerung (load_delay)
  - unbekannte Befehle / kaputte Koordinaten liefern die englischen Fehlermeldungen des Servers
Antworttexte sind den echten nachempfunden (englisch, wie der Server sie ueber RCON liefert).

Er ist KEIN Minecraft: Befehls-Syntax wird nur grob geprueft. Ob ein echter Server jeden Befehl
annimmt, zeigt `mc_bridge.py selftest`.
"""
import re
import socket
import struct
import threading
import time
from collections import Counter

FILL_LIMIT = 32768
_BLOCK = re.compile(r"^[a-z0-9_.-]+:[a-z0-9_./-]+(\[[^\]]*\])?$")
_SEL = re.compile(r"^@([aeprs])(?:\[(.*)\])?$")
UNKNOWN = "Unknown or incomplete command, see below for error\n{}<--[HERE]"


class FakeMinecraft:
    """Blockwelt + Befehlsausfuehrung (ohne Netz). execute(text) -> Antworttext."""

    def __init__(self, all_loaded=False, load_delay=0.0, fill_limit=FILL_LIMIT):
        self.blocks = {}                  # (x, y, z) -> Blockname (Luft = nicht vorhanden)
        self.forced = {}                  # (cx, cz) -> Zeitpunkt, ab dem der Chunk geladen ist
        self.entities = []                # dicts: type, pos [x, y, z], rot [yaw, pitch], tags, name, nbt
        self.bossbars = {}                # id -> dict(name, players, value, max, color, ...)
        self.teams = {}                   # name -> dict(color, members-selektoren)
        self.chat = []                    # tellraw/say-Texte
        self.counts = Counter()           # Befehle je Art
        self.errors = []                  # (befehl, antwort) aller abgelehnten Befehle
        self.blocks_changed = 0
        self.summoned_unloaded = 0        # Figuren, die in einen ungeladenen Chunk geholt wurden (Fehler der Bruecke)
        self.all_loaded, self.load_delay, self.fill_limit = all_loaded, load_delay, fill_limit
        self.lock = threading.Lock()
        self.version = 0                  # steigt mit jeder Blockaenderung

    # --- Hilfen -------------------------------------------------------------------------------
    def _loaded(self, x, z):
        if self.all_loaded:
            return True
        t = self.forced.get((x >> 4, z >> 4))
        return t is not None and time.monotonic() >= t

    @staticmethod
    def _ints(tokens):
        try:
            return [int(t) for t in tokens]
        except ValueError:
            return None

    @staticmethod
    def _floats(tokens):
        try:
            return [float(t) for t in tokens]
        except ValueError:
            return None

    def _select(self, sel):
        m = _SEL.match(sel)
        if not m:
            return None
        kind, args = m.group(1), m.group(2) or ""
        if kind != "e":
            return []                     # keine Spieler im Nachbau
        tags = re.findall(r"tag=([A-Za-z0-9_.+-]+)", args)
        lim = re.search(r"limit=(\d+)", args)
        typ = re.search(r"type=([a-z0-9_:]+)", args)
        found = [e for e in self.entities if all(t in e["tags"] for t in tags)
                 and (typ is None or e["type"] == typ.group(1))]
        return found[:int(lim.group(1))] if lim else found

    # --- Befehle ------------------------------------------------------------------------------
    def execute(self, text):
        with self.lock:
            cmd = text.strip().lstrip("/")
            out = self._run(cmd)
            if out.startswith(("Unknown", "Incorrect", "That position", "Too many", "Expected", "Invalid",
                               "No entity", "Can't", "Could not")):
                self.errors.append((cmd, out))
            return out

    def _run(self, cmd):
        tok = cmd.split()
        if not tok:
            return UNKNOWN.format("")
        if tok[0] == "execute":           # execute in <dim> run <befehl> | execute if block x y z <block>
            if len(tok) >= 5 and tok[1] == "in" and tok[3] == "run":
                return self._run(cmd.split(" run ", 1)[1])
            if len(tok) == 6 and tok[1:3] == ["if", "loaded"]:
                p = self._ints(tok[3:6])
                if p is None:
                    return "Expected integer"
                return "Test passed" if self._loaded(p[0], p[2]) else "Test failed"
            if len(tok) == 7 and tok[1:3] == ["if", "block"]:
                p = self._ints(tok[3:6])
                if p is None:
                    return "Expected integer"
                self.counts["test"] += 1
                ok = self.blocks.get(tuple(p), "minecraft:air") == tok[6]
                return "Test passed" if ok else "Test failed"
            return UNKNOWN.format(cmd)
        name, args = tok[0], tok[1:]
        fn = getattr(self, "_c_" + name, None)
        if fn is None:
            return UNKNOWN.format(cmd)
        self.counts[name] += 1
        return fn(args, cmd)

    def _c_fill(self, a, cmd):
        if len(a) < 7:
            return UNKNOWN.format(cmd)
        p = self._ints(a[:6])
        if p is None:
            return "Expected integer"
        if not _BLOCK.match(a[6]):
            return f"Unknown block type '{a[6]}'"
        x0, x1 = sorted((p[0], p[3]))
        y0, y1 = sorted((p[1], p[4]))
        z0, z1 = sorted((p[2], p[5]))
        n = (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1)
        if n > self.fill_limit:
            return f"Too many blocks in the specified area (maximum {self.fill_limit}, specified {n})"
        if not (self._loaded(x0, z0) and self._loaded(x1, z1)):
            return "That position is not loaded"
        b, air, blocks, changed = a[6], a[6] == "minecraft:air", self.blocks, 0
        for x in range(x0, x1 + 1):
            for z in range(z0, z1 + 1):
                for y in range(y0, y1 + 1):
                    k = (x, y, z)
                    if air:
                        if blocks.pop(k, None) is not None:
                            changed += 1
                    elif blocks.get(k) != b:
                        blocks[k] = b
                        changed += 1
        if not changed:
            return "No blocks were filled"
        self.blocks_changed += changed
        self.version += 1
        return f"Successfully filled {changed} block(s)"

    def _c_setblock(self, a, cmd):
        if len(a) < 4:
            return UNKNOWN.format(cmd)
        p = self._ints(a[:3])
        if p is None:
            return "Expected integer"
        if not _BLOCK.match(a[3]):
            return f"Unknown block type '{a[3]}'"
        if not self._loaded(p[0], p[2]):
            return "That position is not loaded"
        k = tuple(p)
        if self.blocks.get(k, "minecraft:air") == a[3]:
            return "Could not set the block"
        if a[3] == "minecraft:air":
            self.blocks.pop(k, None)
        else:
            self.blocks[k] = a[3]
        self.blocks_changed += 1
        self.version += 1
        return f"Changed the block at {p[0]}, {p[1]}, {p[2]}"

    def _c_forceload(self, a, cmd):
        if not a or a[0] not in ("add", "remove", "query"):
            return UNKNOWN.format(cmd)
        if a[0] == "query":
            return f"{len(self.forced)} force loaded chunks were found in minecraft:overworld"
        if a[1:] == ["all"]:
            self.forced.clear()
            return "Unmarked all force loaded chunks in minecraft:overworld"
        p = self._ints(a[1:])
        if p is None or len(p) not in (2, 4):
            return "Expected integer"
        if len(p) == 2:
            p = p + p
        cx0, cx1 = sorted((p[0] >> 4, p[2] >> 4))
        cz0, cz1 = sorted((p[1] >> 4, p[3] >> 4))
        n = (cx1 - cx0 + 1) * (cz1 - cz0 + 1)
        if n > 256:
            return f"Too many chunks in the specified area (maximum 256, specified {n})"
        changed = 0
        for cx in range(cx0, cx1 + 1):
            for cz in range(cz0, cz1 + 1):
                if a[0] == "add" and (cx, cz) not in self.forced:
                    self.forced[(cx, cz)] = time.monotonic() + self.load_delay
                    changed += 1
                elif a[0] == "remove" and self.forced.pop((cx, cz), None) is not None:
                    changed += 1
        verb = "Marked" if a[0] == "add" else "Unmarked"
        if not changed:
            return f"No chunks were {'marked for' if a[0] == 'add' else 'removed from'} force loading"
        return f"{verb} {changed} chunks in minecraft:overworld to be force loaded"

    def _c_summon(self, a, cmd):
        if len(a) < 4:
            return UNKNOWN.format(cmd)
        p = self._floats(a[1:4])
        if p is None:
            return "Expected double"
        nbt = cmd.split(None, 5)[5] if len(a) > 4 else ""
        if nbt and not (nbt.startswith("{") and nbt.endswith("}")):
            return "Expected '{'"
        tags = re.findall(r'"([A-Za-z0-9_.+-]+)"', (re.search(r"Tags:\[([^\]]*)\]", nbt) or [None, ""])[1])
        nm = re.search(r'CustomName:(?:\'[^\']*"text":"([^"]*)"[^\']*\'|"([^"]*)")', nbt)
        self.summoned_unloaded += not self._loaded(int(p[0] // 1), int(p[2] // 1))
        self.entities.append({"type": a[0], "pos": p, "rot": [0.0, 0.0], "tags": tags, "nbt": nbt,
                              "name": (nm.group(1) or nm.group(2)) if nm else None, "attributes": {}})
        return f"Summoned new {a[0].split(':')[-1].replace('_', ' ').title()}"

    def _c_tp(self, a, cmd):
        if len(a) not in (4, 6):
            return UNKNOWN.format(cmd)
        ents = self._select(a[0])
        if ents is None:
            return UNKNOWN.format(cmd)
        v = self._floats(a[1:])
        if v is None:
            return "Expected double"
        if not ents:
            return "No entity was found"
        for e in ents:
            e["pos"] = v[:3]
            if len(v) == 5:
                e["rot"] = v[3:]
        return f"Teleported {len(ents)} entities"

    _c_teleport = _c_tp

    def _c_kill(self, a, cmd):
        ents = self._select(a[0]) if a else None
        if ents is None:
            return UNKNOWN.format(cmd)
        if not ents:
            return "No entity was found"
        ids = {id(e) for e in ents}
        self.entities = [e for e in self.entities if id(e) not in ids]
        return f"Killed {len(ents)} entities"

    def _c_attribute(self, a, cmd):
        if len(a) != 5 or a[2:4] != ["base", "set"]:
            return UNKNOWN.format(cmd)
        ents = self._select(a[0])
        v = self._floats(a[4:])
        if not ents or v is None:
            return "No entity was found"
        if a[1] not in ("minecraft:scale", "minecraft:generic.scale"):
            return f"Can't find element '{a[1]}' of type 'minecraft:attribute'"
        for e in ents:
            e["attributes"][a[1]] = v[0]
        return f"Base value for attribute Scale for entity set to {v[0]}"

    def _c_team(self, a, cmd):
        if len(a) >= 2 and a[0] == "add":
            if a[1] in self.teams:
                return "A team already exists by that name"
            self.teams[a[1]] = {"color": "reset", "members": []}
            return f"Created team [{a[1]}]"
        if len(a) >= 4 and a[0] == "modify" and a[1] in self.teams:
            self.teams[a[1]][a[2]] = a[3]
            return f"Updated the {a[2]} for team [{a[1]}] to {a[3]}"
        if len(a) >= 3 and a[0] == "join" and a[1] in self.teams:
            n = len(self._select(a[2]) or [])
            if not n:
                return "No entity was found"
            self.teams[a[1]]["members"].append(a[2])
            return f"Added {n} members to team [{a[1]}]"
        if len(a) >= 2 and a[0] == "remove":
            return f"Removed team [{a[1]}]" if self.teams.pop(a[1], None) else "Unknown team"
        return UNKNOWN.format(cmd)

    def _c_bossbar(self, a, cmd):
        if len(a) >= 3 and a[0] == "add":
            if a[1] in self.bossbars:
                return "A bossbar already exists with the ID '" + a[1] + "'"
            self.bossbars[a[1]] = {"name": cmd.split(None, 3)[3], "players": None}
            return f"Created custom bossbar [{a[1]}]"
        if len(a) >= 4 and a[0] == "set" and a[1] in self.bossbars:
            self.bossbars[a[1]][a[2]] = cmd.split(None, 4)[4]
            return f"Custom bossbar [{a[1]}] has changed {a[2]}"
        if len(a) >= 2 and a[0] == "remove":
            return f"Removed custom bossbar [{a[1]}]" if self.bossbars.pop(a[1], None) else "No bossbar exists"
        return UNKNOWN.format(cmd)

    def _c_tellraw(self, a, cmd):
        if len(a) < 2:
            return UNKNOWN.format(cmd)
        self.chat.append(cmd.split(None, 2)[2])
        return ""

    def _c_say(self, a, cmd):
        self.chat.append(" ".join(a))
        return ""

    def _c_particle(self, a, cmd):
        if len(a) < 4 or self._floats(a[1:4]) is None:
            return UNKNOWN.format(cmd)
        return f"Displaying particle {a[0]}"

    def _c_title(self, a, cmd):
        return "Showing new title for 0 players" if len(a) >= 2 else UNKNOWN.format(cmd)

    def _c_time(self, a, cmd):
        return "Set the time to 6000" if len(a) == 2 and a[0] == "set" else UNKNOWN.format(cmd)

    def _c_weather(self, a, cmd):
        return f"Set the weather to {a[0]}" if a else UNKNOWN.format(cmd)

    def _c_list(self, a, cmd):
        return "There are 0 of a max of 20 players online: "

    # --- Auswertung ---------------------------------------------------------------------------
    def snapshot(self):
        with self.lock:
            return dict(self.blocks)

    def bounds(self):
        """(x0, y0, z0, x1, y1, z1) aller Bloecke oder None."""
        with self.lock:
            if not self.blocks:
                return None
            xs, ys, zs = zip(*self.blocks)
            return min(xs), min(ys), min(zs), max(xs), max(ys), max(zs)


class FakeRconServer:
    """TCP-Huelle um FakeMinecraft: spricht RCON wie der Minecraft-Server."""

    def __init__(self, password="test", host="127.0.0.1", port=0, world=None, latency_ms=0.0):
        self.world = world or FakeMinecraft()
        self.password, self.latency = password, latency_ms / 1000.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.listen(16)
        self.host, self.port = self.sock.getsockname()
        self.protocol_violations = 0      # mehr als ein Paket je Lesevorgang (Pipelining)
        self._stop = False
        self._clients = []
        self._thread = threading.Thread(target=self._accept, daemon=True)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop = True
        for s in [self.sock] + self._clients:
            try:
                s.close()
            except OSError:
                pass

    def _accept(self):
        while not self._stop:
            try:
                c, _addr = self.sock.accept()
            except OSError:
                return
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._clients.append(c)
            threading.Thread(target=self._client, args=(c,), daemon=True).start()

    @staticmethod
    def _packet(rid, typ, text):
        body = text.encode("utf-8")
        return struct.pack("<iii", len(body) + 10, rid, typ) + body + b"\0\0"

    def _client(self, c):
        authed = False
        try:
            while not self._stop:
                buf = c.recv(1460)
                if len(buf) < 14:
                    return
                size, rid, typ = struct.unpack("<iii", buf[:12])
                if size != len(buf) - 4:           # wie Minecraft: kein zweites Paket im selben Lesevorgang
                    self.protocol_violations += 1
                    return
                text = buf[12:-2].decode("utf-8", "replace")
                if typ == 3:
                    authed = text == self.password
                    c.sendall(self._packet(rid if authed else -1, 2, ""))
                elif typ == 2 and authed:
                    if self.latency:
                        time.sleep(self.latency)
                    out = self.world.execute(text)
                    data = out.encode("utf-8")
                    parts = [data[i:i + 4096] for i in range(0, len(data), 4096)] or [b""]
                    for part in parts:
                        c.sendall(self._packet(rid, 0, part.decode("utf-8", "replace")))
                else:
                    return
        except OSError:
            pass
        finally:
            try:
                c.close()
            except OSError:
                pass
