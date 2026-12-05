"""Blockmodell der Bruecke: was in der Minecraft-Welt stehen SOLL und was schon geschickt IST.

Ein Volumen ist ein dichtes uint8-Feld [x, y, z] von Palettenindizes (0 = Luft) mit einem Versatz
in Blockkoordinaten relativ zum Ursprung der Bruecke (x = Osten, y = oben, z = Sueden wie in
Minecraft). diff_boxes() fasst alle Zellen, in denen Soll und Ist sich unterscheiden, zu wenigen
achsparallelen Quadern gleicher Blockart zusammen - je Quader ein fill-Befehl.

Die Palette (PALETTE) ist die einzige Stelle mit Minecraft-Blocknamen; --blocks in mc_bridge.py
ueberschreibt einzelne Eintraege.
"""
import numpy as np

# Palettenindizes ------------------------------------------------------------------------------
AIR, FLOOR, WALL, OBSTACLE, DOOR_FLOOR, LINTEL = 0, 1, 2, 3, 4, 5
TRAIL0, N_TRAIL = 8, 6            # 8..13  Spur je Einsatzkraft
VOX0, N_VOX = 16, 8               # 16..23 3D-Punkte, nach Hoehe eingefaerbt
UNKNOWN = 255                     # nur im Ist-Volumen: Inhalt unbekannt (--carve), wird sicher ueberschrieben

PALETTE = {
    AIR: "minecraft:air",
    FLOOR: "minecraft:smooth_stone",          # abgesuchter, freier Boden
    WALL: "minecraft:white_concrete",         # erkannte Wand (raumhoch)
    OBSTACLE: "minecraft:spruce_planks",      # belegt, aber keine Wand (Moebel, Kanten) - halbhoch
    DOOR_FLOOR: "minecraft:lime_concrete",    # Schwelle eines erkannten Durchgangs
    LINTEL: "minecraft:dark_oak_planks",      # Sturz ueber dem Durchgang
    TRAIL0 + 0: "minecraft:light_blue_concrete",
    TRAIL0 + 1: "minecraft:orange_concrete",
    TRAIL0 + 2: "minecraft:magenta_concrete",
    TRAIL0 + 3: "minecraft:yellow_concrete",
    TRAIL0 + 4: "minecraft:pink_concrete",
    TRAIL0 + 5: "minecraft:red_concrete",
    VOX0 + 0: "minecraft:blue_concrete",
    VOX0 + 1: "minecraft:light_blue_concrete",
    VOX0 + 2: "minecraft:cyan_concrete",
    VOX0 + 3: "minecraft:lime_concrete",
    VOX0 + 4: "minecraft:yellow_concrete",
    VOX0 + 5: "minecraft:orange_concrete",
    VOX0 + 6: "minecraft:red_concrete",
    VOX0 + 7: "minecraft:magenta_concrete",
}
NAMES = {"air": AIR, "floor": FLOOR, "wall": WALL, "obstacle": OBSTACLE, "door": DOOR_FLOOR, "lintel": LINTEL,
         **{f"trail{i}": TRAIL0 + i for i in range(N_TRAIL)}, **{f"vox{i}": VOX0 + i for i in range(N_VOX)}}
# Farben der Einsatzkraefte: Spur (Palette oben), Team-Farbe der Figur (leuchtender Umriss), Chat-Farbe
AGENT_COLORS = ["aqua", "gold", "light_purple", "yellow", "red", "dark_red"]

FILL_LIMIT = 32768                # Bloecke je fill-Befehl (Vorgabe des Minecraft-Servers)


def apply_block_overrides(spec, palette=None):
    """"wall=minecraft:bricks,floor=oak_planks" -> Kopie der Palette mit den Aenderungen."""
    pal = dict(PALETTE if palette is None else palette)
    for part in filter(None, (s.strip() for s in (spec or "").split(","))):
        key, _, val = part.partition("=")
        key, val = key.strip().lower(), val.strip()
        if key not in NAMES or not val:
            raise ValueError(f"--blocks: '{part}' - erwartet name=block, Namen: {', '.join(NAMES)}")
        if not all(c.isalnum() or c in "_:.-/[]=," for c in val):
            raise ValueError(f"--blocks: unerlaubte Zeichen in '{val}'")
        pal[NAMES[key]] = val if ":" in val.split("[")[0] else "minecraft:" + val
    return pal


class Volume:
    """Dichtes Blockfeld mit Versatz: data[x - x0, y, z - z0], y von 0 (Bodenschicht) bis ny-1."""

    def __init__(self, ny, fill=AIR):
        self.ny = int(ny)
        self.fill = fill
        self.x0 = self.z0 = 0
        self.data = np.full((0, self.ny, 0), fill, np.uint8)

    @property
    def bounds(self):
        """(x0, z0, x1, z1), x1/z1 ausschliesslich."""
        return self.x0, self.z0, self.x0 + self.data.shape[0], self.z0 + self.data.shape[2]

    def ensure(self, x0, z0, x1, z1, pad=16):
        """Feld so vergroessern, dass [x0, x1) x [z0, z1) hineinpasst (Inhalt bleibt)."""
        if x1 <= x0 or z1 <= z0:
            return
        if self.data.size == 0:
            self.x0, self.z0 = x0 - pad, z0 - pad
            self.data = np.full((x1 - x0 + 2 * pad, self.ny, z1 - z0 + 2 * pad), self.fill, np.uint8)
            return
        ax0, az0, ax1, az1 = self.bounds
        if x0 >= ax0 and z0 >= az0 and x1 <= ax1 and z1 <= az1:
            return
        nx0, nz0 = min(ax0, x0 - pad), min(az0, z0 - pad)
        nx1, nz1 = max(ax1, x1 + pad), max(az1, z1 + pad)
        new = np.full((nx1 - nx0, self.ny, nz1 - nz0), self.fill, np.uint8)
        new[ax0 - nx0:ax1 - nx0, :, az0 - nz0:az1 - nz0] = self.data
        self.data, self.x0, self.z0 = new, nx0, nz0

    def like(self, fill=AIR):
        """Leeres Volumen gleicher Lage und Groesse."""
        v = Volume(self.ny, fill)
        v.x0, v.z0 = self.x0, self.z0
        v.data = np.full(self.data.shape, fill, np.uint8)
        return v

    def used_bounds(self):
        """Blockgrenzen aller Nicht-Luft-Zellen (x0, y0, z0, x1, y1, z1 einschliesslich) oder None."""
        m = (self.data != AIR) & (self.data != UNKNOWN)
        if not m.any():
            return None
        xs, ys, zs = np.flatnonzero(m.any((1, 2))), np.flatnonzero(m.any((0, 2))), np.flatnonzero(m.any((0, 1)))
        return (int(xs[0]) + self.x0, int(ys[0]), int(zs[0]) + self.z0,
                int(xs[-1]) + self.x0, int(ys[-1]), int(zs[-1]) + self.z0)


def _boxes_of_mask(mask):
    """Boolesches Feld [x, y, z] -> Liste Quader (x0, y0, z0, x1, y1, z1), einschliesslich, lokal.
    Gierig: Laeufe entlang y (Waende sind senkrecht extrudiert), dann gleiche Laeufe entlang x,
    dann entlang z zusammenfassen."""
    nx, ny, nz = mask.shape
    m = np.ascontiguousarray(mask.transpose(2, 0, 1))          # [z, x, y]
    pad = np.zeros((nz, nx, 1), bool)
    d = np.diff(np.concatenate([pad, m, pad], 2).astype(np.int8), axis=2)
    zs, xs, y_start = np.nonzero(d == 1)
    _, _, y_end = np.nonzero(d == -1)                           # gleiche Reihenfolge (z, x, dann y)
    y_end = y_end - 1
    # Laeufe sind nach (z, x, y) sortiert -> entlang x zusammenfassen: gleicher (z, y0, y1), x fortlaufend
    rects = []                                                  # (z, x0, x1, y0, y1)
    open_ = {}
    last_z = None
    for z, x, a, b in zip(zs.tolist(), xs.tolist(), y_start.tolist(), y_end.tolist()):
        if z != last_z:
            rects.extend((last_z, r[0], r[1], k[0], k[1]) for k, r in open_.items())
            open_, last_z = {}, z
        k = (a, b)
        r = open_.get(k)
        if r is not None and r[1] == x - 1:
            r[1] = x
        else:
            if r is not None:
                rects.append((z, r[0], r[1], a, b))
            open_[k] = [x, x]
    rects.extend((last_z, r[0], r[1], k[0], k[1]) for k, r in open_.items())
    # entlang z zusammenfassen: gleicher (x0, x1, y0, y1), z fortlaufend
    rects.sort()
    boxes = []
    open_ = {}
    for z, x0, x1, a, b in rects:
        k = (x0, x1, a, b)
        r = open_.get(k)
        if r is not None and r[1] == z - 1:
            r[1] = z
        else:
            if r is not None:
                boxes.append((x0, a, r[0], x1, b, r[1]))
            open_[k] = [z, z]
    boxes.extend((k[0], k[2], r[0], k[1], k[3], r[1]) for k, r in open_.items())
    return boxes


def _split(box, limit=FILL_LIMIT):
    """Quader groesser als limit Bloecke entlang der laengsten Achse teilen."""
    x0, y0, z0, x1, y1, z1 = box
    dx, dy, dz = x1 - x0 + 1, y1 - y0 + 1, z1 - z0 + 1
    if dx * dy * dz <= limit:
        return [box]
    if dx >= dz and dx >= dy:
        mid = x0 + dx // 2
        return _split((x0, y0, z0, mid - 1, y1, z1), limit) + _split((mid, y0, z0, x1, y1, z1), limit)
    if dz >= dy:
        mid = z0 + dz // 2
        return _split((x0, y0, z0, x1, y1, mid - 1), limit) + _split((x0, y0, mid, x1, y1, z1), limit)
    mid = y0 + dy // 2
    return _split((x0, y0, z0, x1, mid - 1, z1), limit) + _split((x0, mid, z0, x1, y1, z1), limit)


def diff_boxes(want, have, limit=FILL_LIMIT):
    """Unterschiede Soll/Ist -> Liste (palettenindex, (x0, y0, z0, x1, y1, z1)) in Blockkoordinaten
    relativ zum Ursprung (x/z mit Versatz des Volumens, einschliesslich). want und have muessen
    gleiche Lage und Groesse haben."""
    assert want.data.shape == have.data.shape and (want.x0, want.z0) == (have.x0, have.z0)
    changed = want.data != have.data
    if not changed.any():
        return []
    # nur den Ausschnitt mit Aenderungen ansehen
    xs, zs = np.flatnonzero(changed.any((1, 2))), np.flatnonzero(changed.any((0, 1)))
    ax, bx, az, bz = int(xs[0]), int(xs[-1]) + 1, int(zs[0]), int(zs[-1]) + 1
    sub_w, sub_c = want.data[ax:bx, :, az:bz], changed[ax:bx, :, az:bz]
    out = []
    for t in np.unique(sub_w[sub_c]).tolist():
        for b in _boxes_of_mask(sub_c & (sub_w == t)):
            for x0, y0, z0, x1, y1, z1 in _split(b, limit):
                out.append((t, (x0 + ax + want.x0, y0, z0 + az + want.z0, x1 + ax + want.x0, y1, z1 + az + want.z0)))
    return out


def mark_sent(have, t, box):
    x0, y0, z0, x1, y1, z1 = box
    have.data[x0 - have.x0:x1 - have.x0 + 1, y0:y1 + 1, z0 - have.z0:z1 - have.z0 + 1] = t
