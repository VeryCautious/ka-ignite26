"""Schraegbild (isometrisch) einer Blockwelt als PNG - Vorschau dessen, was die Bruecke gebaut hat.

Gezeichnet wird der Inhalt eines FakeMinecraft (fakeserver.py), also genau die Bloecke, die ueber
RCON gesetzt wurden. Es ist eine eigene, einfache Darstellung mit Farbflaechen - kein Bild aus
Minecraft. Braucht Pillow.

Blick von Suedost nach Nordwest: Osten (+x) laeuft nach rechts unten, Sueden (+z) nach links unten.
"""
import numpy as np

COLORS = {
    "minecraft:smooth_stone": (150, 151, 153),
    "minecraft:white_concrete": (236, 239, 240),
    "minecraft:spruce_planks": (122, 90, 52),
    "minecraft:dark_oak_planks": (72, 47, 23),
    "minecraft:lime_concrete": (98, 172, 28),
    "minecraft:light_blue_concrete": (40, 142, 204),
    "minecraft:orange_concrete": (228, 102, 6),
    "minecraft:magenta_concrete": (172, 52, 162),
    "minecraft:yellow_concrete": (242, 178, 26),
    "minecraft:pink_concrete": (216, 104, 146),
    "minecraft:red_concrete": (148, 36, 36),
    "minecraft:blue_concrete": (48, 50, 148),
    "minecraft:cyan_concrete": (24, 122, 140),
    "minecraft:grass_block": (106, 150, 66),
}
DEFAULT_COLOR = (150, 110, 170)
GRASS = (96, 140, 62)
SKY = (18, 22, 28)
TEAM_RGB = {"aqua": (85, 255, 255), "gold": (255, 170, 0), "light_purple": (255, 85, 255),
            "yellow": (255, 255, 85), "red": (255, 85, 85), "dark_red": (170, 0, 0)}


def render(blocks, entities=(), path=None, width=1600, bounds=None, title=None, margin=6, ss=2):
    """blocks: {(x, y, z): blockname}; entities: dicts mit pos/name/color (wie FakeMinecraft.entities).
    bounds: (x0, y0, z0, x1, y1, z1) fester Ausschnitt (fuer Bildfolgen), sonst aus den Bloecken.
    -> PIL.Image; wird nach path geschrieben, wenn angegeben."""
    from PIL import Image, ImageDraw, ImageFont

    if not blocks and bounds is None:
        img = Image.new("RGB", (width, width // 2), SKY)
        if path:
            img.save(path)
        return img
    keys = np.array(list(blocks.keys()), np.int64).reshape(-1, 3)
    if bounds is None:
        x0, y0, z0 = keys.min(0).tolist()
        x1, y1, z1 = keys.max(0).tolist()
    else:
        x0, y0, z0, x1, y1, z1 = bounds
    x0, z0, x1, z1 = x0 - margin, z0 - margin, x1 + margin, z1 + margin
    nx, ny, nz = x1 - x0 + 1, y1 - y0 + 1, z1 - z0 + 1
    names = sorted(set(blocks.values()))
    idx = {n: i + 1 for i, n in enumerate(names)}
    vol = np.zeros((nx + 1, ny + 1, nz + 1), np.uint8)
    if len(keys):
        ok = ((keys >= (x0, y0, z0)) & (keys <= (x1, y1, z1))).all(1)
        ids = np.array([idx[v] for v in blocks.values()], np.uint8)
        k = keys[ok] - (x0, y0, z0)
        vol[k[:, 0], k[:, 1], k[:, 2]] = ids[ok]
    solid = vol > 0
    W = width * ss
    tw = W / (nx + nz + 2)                 # halbe Rautenbreite je Block
    th = tw * 0.5                          # halbe Rautenhoehe
    hh = tw * 1.0                          # Blockhoehe auf dem Bild
    H = int((nx + nz + 2) * th + (ny + 2) * hh + 3 * th)
    off_x, off_y = (nz + 1) * tw, (ny + 1) * hh + th

    def pt(x, y, z):                       # Blockecke (lokal) -> Bildpunkt
        return off_x + (x - z) * tw, off_y + (x + z) * th - y * hh

    img = Image.new("RGB", (W, H), SKY)
    dr = ImageDraw.Draw(img)
    dr.polygon([pt(0, 0, 0), pt(nx, 0, 0), pt(nx, 0, nz), pt(0, 0, nz)], fill=GRASS)
    pal = [None] + [COLORS.get(n, DEFAULT_COLOR) for n in names]
    shade = lambda c, f: tuple(int(v * f) for v in c)      # noqa: E731
    xs, ys, zs = np.nonzero(solid[:nx, :ny, :nz])
    top = ~solid[xs, ys + 1, zs]
    south = ~solid[xs, ys, zs + 1]
    east = ~solid[xs + 1, ys, zs]
    vis = top | south | east
    xs, ys, zs, top, south, east = xs[vis], ys[vis], zs[vis], top[vis], south[vis], east[vis]
    order = np.lexsort((ys, xs + zs))
    for i in order.tolist():
        x, y, z = int(xs[i]), int(ys[i]), int(zs[i])
        c = pal[vol[x, y, z]]
        if south[i]:
            dr.polygon([pt(x, y, z + 1), pt(x + 1, y, z + 1), pt(x + 1, y + 1, z + 1), pt(x, y + 1, z + 1)],
                       fill=shade(c, 0.84))
        if east[i]:
            dr.polygon([pt(x + 1, y, z), pt(x + 1, y, z + 1), pt(x + 1, y + 1, z + 1), pt(x + 1, y + 1, z)],
                       fill=shade(c, 0.66))
        if top[i]:
            dr.polygon([pt(x, y + 1, z), pt(x + 1, y + 1, z), pt(x + 1, y + 1, z + 1), pt(x, y + 1, z + 1)],
                       fill=c)
    try:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", int(13 * ss))
        font_t = ImageFont.truetype("DejaVuSans-Bold.ttf", int(17 * ss))
    except OSError:
        font = font_t = ImageFont.load_default()
    for e in entities:
        ex, ey, ez = e["pos"][0] - x0, e["pos"][1] - y0, e["pos"][2] - z0
        scale = max(1.0, float(e.get("height", 2.0)))
        col = TEAM_RGB.get(e.get("color"), (255, 255, 255))
        r = 0.45 * max(1.0, scale / 4.0)
        base = [pt(ex - r, ey, ez - r), pt(ex + r, ey, ez - r), pt(ex + r, ey, ez + r), pt(ex - r, ey, ez + r)]
        topq = [pt(ex - r, ey + scale, ez - r), pt(ex + r, ey + scale, ez - r), pt(ex + r, ey + scale, ez + r),
                pt(ex - r, ey + scale, ez + r)]
        dr.polygon([base[3], base[2], topq[2], topq[3]], fill=shade(col, 0.78))
        dr.polygon([base[1], base[2], topq[2], topq[1]], fill=shade(col, 0.6))
        dr.polygon(topq, fill=col)
        if e.get("name"):
            px, py = pt(ex, ey + scale + 1.5, ez)
            tb = dr.textbbox((0, 0), e["name"], font=font)
            w, h = tb[2] - tb[0], tb[3] - tb[1]
            dr.rectangle([px - w / 2 - 5 * ss, py - h - 6 * ss, px + w / 2 + 5 * ss, py + 3 * ss], fill=(0, 0, 0))
            dr.text((px - w / 2, py - h - 4 * ss), e["name"], font=font, fill=col)
    if title:
        dr.text((12 * ss, 10 * ss), title, font=font_t, fill=(235, 235, 235))
    if ss > 1:
        img = img.resize((W // ss, H // ss), Image.LANCZOS)
    if path:
        img.save(path)
    return img


def render_world(world, path=None, **kw):
    """FakeMinecraft -> Bild; Figuren mit Teamfarbe und Groesse."""
    ents = []
    with world.lock:
        teams = {sel: t.get("color") for t in world.teams.values() for sel in t["members"]}
        for e in world.entities:
            color = next((c for sel, c in teams.items() if any(f"tag={t}]" in sel or f"tag={t}," in sel
                                                               for t in e["tags"])), None)
            sc = next(iter(e["attributes"].values()), 1.0)
            ents.append({"pos": list(e["pos"]), "name": e["name"], "color": color, "height": 1.95 * sc})
        blocks = dict(world.blocks)
    return render(blocks, ents, path, **kw)
