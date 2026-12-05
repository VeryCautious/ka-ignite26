"""Erzeugt worlds/office.json, worlds/house.json, worlds/warehouse.json, worlds/capture.json.

Die JSON-Dateien in worlds/ sind die Quelle; dieses Skript reproduziert sie bitgenau:
    python3 tools/gen_worlds.py worlds
"""
import json, sys

DOORS = []

def hwall(y, x1, x2, doors=()):
    out, x = [], x1
    for a, b in sorted(doors):
        if a > x: out.append([x, y, a, y])
        DOORS.append([a, y, b, y])
        x = b
    if x < x2: out.append([x, y, x2, y])
    return out

def vwall(x, y1, y2, doors=()):
    out, y = [], y1
    for a, b in sorted(doors):
        if a > y: out.append([x, y, x, a])
        DOORS.append([x, a, x, b])
        y = b
    if y < y2: out.append([x, y, x, y2])
    return out

def Z(p, z0, z1, name=None):
    d = {"p": p, "z": [z0, z1]}
    if name: d["name"] = name
    return d

TABLE, SOFA, SHELF, CAB = 0.75, 0.9, 2.0, 1.85

def office():
    DOORS.clear()
    W = []
    W += hwall(0, 0, 25); W += vwall(0, 0, 15); W += hwall(15, 0, 22.5); W += vwall(25, 0, 12.5)
    W += [[25, 12.5, 22.5, 15]]
    W += hwall(6, 0, 10, doors=[(2.6, 3.5), (8.6, 9.5)])
    W += hwall(6, 12, 21.5, doors=[(12.6, 13.5), (16.2, 17.1), (20.3, 21.2)])
    W += hwall(8, 0, 13.5, doors=[(1.0, 1.9), (7.9, 8.8), (10.2, 11.1)])
    W += hwall(8, 16.5, 25, doors=[(17.2, 18.1), (19.0, 19.9), (23.5, 24.4)])
    W += hwall(9.5, 13.5, 18.5, doors=[(14.2, 15.1)])
    W += vwall(16.5, 8, 9.5)
    W += vwall(4, 0, 6); W += vwall(10, 0, 6); W += vwall(12, 0, 6); W += vwall(18, 0, 6)
    W += vwall(21.5, 0, 8, doors=[(6.55, 7.45)])
    W += hwall(2.5, 4, 6, doors=[(4.9, 5.8)]); W += vwall(6, 0, 2.5)
    W += vwall(5, 8, 15); W += vwall(9.5, 8, 15); W += vwall(13.5, 8, 15)
    W += vwall(18.5, 8, 15, doors=[(12.0, 12.9)]); W += vwall(21.5, 8, 15)
    boxes = [
        # S1
        Z([1.0, 1.2, 1.6, 0.8], 0, TABLE, "Schreibtisch"), Z([0.3, 4.0, 0.4, 2.0], 0, SHELF, "Regal"),
        # S2 + Abstellraum
        Z([4.35, 1.2, 0.5, 1.8], 0, SHELF, "Regal"), Z([7.5, 1.0, 1.8, 0.8], 0, TABLE, "Schreibtisch"),
        Z([8.0, 3.6, 0.8, 1.6, 15], 0, TABLE, "Schreibtisch"), Z([9.65, 4.8, 0.5, 1.0], 0, CAB, "Aktenschrank"),
        Z([5.25, 4.6, 0.4, 1.6], 0, 1.2 + 0.4, "Sideboard hoch"),
        # Eingangshalle
        Z([11.75, 3.0, 0.3, 1.2], 0.8, 2.0, "Infotafel"),
        # S3 Grossraum: Tischinseln mit Stellwand
        Z([13.9, 1.5, 1.6, 0.8], 0, TABLE, "Tisch"), Z([13.9, 4.3, 1.6, 0.8], 0, TABLE, "Tisch"),
        Z([13.9, 2.9, 1.8, 0.06], 0, 1.5, "Stellwand"), Z([16.6, 1.3, 1.2, 1.6], 0, CAB, "Aktenschrank"),
        Z([15.3, 3.0, 0.4, 0.4], 0, 2.6, "Pfeiler"),
        # S4
        Z([19.0, 0.5, 1.6, 0.7], 0, TABLE, "Tisch"), Z([21.1, 3.2, 0.5, 1.8], 0, SHELF, "Regal"),
        # Kueche
        Z([24.65, 3.5, 0.6, 4.0], 0, 0.9, "Arbeitsplatte"), Z([24.78, 3.5, 0.35, 4.0], 1.5, 2.2, "Oberschrank"),
        Z([23.0, 2.0, 1.4, 0.8], 0, 0.9, "Kuecheninsel"), Z([22.0, 0.45, 0.7, 0.7], 0, CAB, "Kuehlschrank"),
        # Flur
        Z([3.6, 7.75, 1.2, 0.35], 0, CAB, "Schrank"), Z([12.75, 6.25, 0.4, 0.4], 0, 1.3, "Wasserspender"),
        Z([19.4, 7.8, 1.4, 0.35], 0, 0.45, "Bank"),
        # R1, R2
        Z([2.5, 14.7, 3.0, 0.45], 0, SHELF, "Regalwand"), Z([3.9, 11.0, 0.8, 1.6], 0, TABLE, "Tisch"),
        Z([6.2, 12.0, 0.8, 1.6], 0, TABLE, "Tisch"), Z([8.4, 13.9, 1.6, 0.8], 0, TABLE, "Tisch"),
        Z([5.25, 10.6, 0.4, 1.8], 0, SHELF, "Buecherregal"),
        # R3 Besprechung
        Z([11.5, 11.8, 1.2, 3.2], 0, TABLE, "Konferenztisch"), Z([13.2, 13.4, 0.45, 1.6], 0, 0.9, "Sideboard"),
        Z([9.8, 10.2, 0.1, 1.4], 0.3, 2.0, "Whiteboard"),
        # R4, Technik
        Z([15.2, 13.8, 1.8, 0.8, -10], 0, TABLE, "Tisch"), Z([18.2, 10.6, 0.45, 1.2], 0, CAB, "Schrank"),
        Z([16.85, 8.75, 0.5, 1.1], 0, SHELF, "Serverregal"),
        # R5, R6
        Z([20.0, 14.5, 2.0, 0.8], 0, SOFA, "Sofa"), Z([23.1, 10.4, 1.6, 0.8, 30], 0, TABLE, "Tisch"),
        # Unterzuege an der Decke
        Z([12.9, 7.0, 0.3, 2.0], 2.3, 2.6, "Unterzug"), Z([11.5, 11.5, 4.0, 0.3], 2.35, 2.6, "Unterzug"),
    ]
    circles = [Z([1.6, 2.3, 0.25], 0, 1.0, "Stuhl"), Z([10.5, 0.6, 0.3], 0, 1.5, "Pflanze"),
               Z([17.1, 4.4, 0.45], 0, TABLE, "Rundtisch"), Z([23.2, 5.0, 0.5], 0, TABLE, "Rundtisch"),
               Z([0.5, 8.6, 0.25], 0, 1.3, "Pflanze"), Z([20.0, 11.0, 0.4], 0, 0.5, "Couchtisch"),
               Z([7.0, 9.2, 0.2], 0, 1.8, "Garderobe")]
    polygons = [Z([[18.3, 4.0], [20.0, 4.0], [20.0, 5.6], [19.4, 5.6], [19.4, 4.6], [18.3, 4.6]], 0, TABLE, "L-Tisch"),
                Z([[22.0, 13.6], [23.4, 12.2], [23.7, 12.5], [22.3, 13.9]], 0, 1.8, "Regal schraeg")]
    spawns = [[11.0, 1.3, 0], [10.7, 2.6, -20], [2.0, 7.0, -90], [16.0, 7.2, 90], [6.5, 4.0, 180]]
    return {"name": "office", "description": "Buerogeschoss 25 x 15 m: Flur mit Lobby, 11 Raeume, Kueche; Start 0/1 = Eingangshalle",
            "wall_height": 2.6, "sensor_z": 1.2, "wall_thickness": 0.12, "door_height": 2.0,
            "walls": W, "doors": list(DOORS), "boxes": boxes, "circles": circles, "polygons": polygons,
            "spawns": spawns}

def house():
    DOORS.clear()
    W = []
    # Aussenwand 12 x 9 mit Erker oben links (x 1.5..4, bis y 9.8)
    W += hwall(0, 0, 12); W += vwall(0, 0, 9); W += vwall(12, 0, 9)
    W += hwall(9, 0, 1.5); W += [[1.5, 9, 1.5, 9.8], [1.5, 9.8, 4, 9.8], [4, 9.8, 4, 9]]; W += hwall(9, 4, 12)
    W += hwall(4, 0, 4)                                   # Schlafzimmer / Wohnzimmer
    W += vwall(4, 0, 4, doors=[(2.5, 3.35)])              # Schlafzimmer -> Flur
    W += hwall(4, 4, 8, doors=[(5.0, 6.4)])               # Flur -> Wohnzimmer (Durchgang)
    W += vwall(8, 0, 5.5, doors=[(1.0, 1.85), (3.6, 4.45)])   # Bad, Arbeitszimmer
    W += hwall(2.8, 8, 12)
    W += hwall(5.5, 8, 12)
    W += vwall(8, 5.5, 9, doors=[(6.2, 8.0)])             # Wohnzimmer -> Kueche (offen)
    boxes = [
        # Wohnzimmer
        Z([0.25, 6.6, 0.35, 2.2], 0, SHELF, "Buecherregal"), Z([3.0, 4.3, 1.8, 0.4], 0, 0.5, "TV-Board"),
        Z([3.0, 4.25, 1.2, 0.08], 0.5, 1.25, "Fernseher"), Z([3.0, 5.6, 1.0, 0.6], 0, 0.45, "Couchtisch"),
        Z([6.5, 7.6, 1.4, 0.9], 0, TABLE, "Esstisch"), Z([7.6, 4.4, 0.5, 0.6], 0, 1.9, "Vitrine"),
        Z([2.75, 9.55, 2.2, 0.3], 0, 0.7, "Fensterbank"),
        # Kueche
        Z([11.68, 7.25, 0.6, 3.4], 0, 0.9, "Arbeitsplatte"), Z([11.82, 7.25, 0.35, 3.4], 1.45, 2.2, "Oberschrank"),
        Z([11.62, 5.95, 0.7, 0.7], 0, CAB, "Kuehlschrank"), Z([10.0, 7.3, 0.9, 1.8], 0, 0.9, "Kochinsel"),
        Z([10.0, 7.3, 0.6, 0.9], 1.7, 2.5, "Dunstabzug"),
        # Schlafzimmer
        Z([1.4, 1.5, 1.6, 2.1], 0, 0.5, "Bett"), Z([2.0, 3.6, 2.4, 0.6], 0, 2.1, "Kleiderschrank"),
        Z([0.3, 0.35, 0.45, 0.4], 0, 0.5, "Nachttisch"), Z([3.6, 0.5, 0.6, 1.0], 0, TABLE, "Schminktisch"),
        # Flur
        Z([4.3, 1.4, 0.4, 1.4], 0, 1.9, "Garderobe"), Z([7.75, 2.6, 0.35, 1.0], 0, 1.0, "Schuhschrank"),
        # Bad
        Z([10.6, 0.45, 1.7, 0.75], 0, 0.6, "Wanne"), Z([11.7, 2.0, 0.4, 0.6], 0, 0.85, "Waschtisch"),
        Z([11.85, 1.2, 0.25, 0.6], 0, 1.8, "Hochschrank"),
        # Arbeitszimmer
        Z([11.6, 4.1, 0.7, 1.6], 0, TABLE, "Schreibtisch"), Z([9.5, 5.3, 1.8, 0.3], 0, SHELF, "Regal"),
        # Deckenbalken im Wohnzimmer
        Z([4.0, 6.5, 0.25, 5.0], 2.25, 2.5, "Balken"),
    ]
    polygons = [Z([[0.4, 5.0], [2.4, 5.0], [2.4, 5.0], [2.4, 5.8], [1.2, 5.8], [1.2, 7.2], [0.4, 7.2]], 0, SOFA, "Ecksofa")]
    circles = [Z([3.6, 8.5, 0.15], 0, 1.7, "Stehlampe"), Z([7.6, 8.6, 0.25], 0, 1.3, "Pflanze"),
               Z([5.2, 7.6, 0.25], 0, 1.0, "Stuhl"), Z([9.3, 4.6, 0.25], 0, 1.0, "Buerostuhl")]
    lines = [Z([10.0, 1.6, 10.0, 2.8], 0, 2.0, "Duschwand Glas")]
    spawns = [[6.0, 1.0, 0], [5.4, 2.2, 15], [3.0, 6.8, -90], [9.6, 6.0, 90]]
    return {"name": "house", "description": "Wohnung 12 x 9 m: Flur, Wohnzimmer mit Erker, offene Kueche, Schlaf-, Bad, Arbeitszimmer; Start 0/1 = Flur",
            "wall_height": 2.5, "sensor_z": 1.2, "wall_thickness": 0.15, "door_height": 2.0,
            "walls": W, "doors": list(DOORS), "boxes": boxes, "polygons": polygons, "circles": circles,
            "lines": lines, "spawns": spawns}

def warehouse():
    DOORS.clear()
    W = []
    W += hwall(0, 0, 32, doors=[(6, 9.5), (14, 17.5)])
    DOORS.clear()   # Rampentore: offen, kein Sturz in der Halle (Tore oben eingerollt)
    W += [[6, 0, 6, -1.5], [6, -1.5, 9.5, -1.5], [9.5, -1.5, 9.5, 0]]
    W += [[14, 0, 14, -1.5], [14, -1.5, 17.5, -1.5], [17.5, -1.5, 17.5, 0]]
    W += vwall(0, 0, 20); W += hwall(20, 0, 32)
    W += vwall(32, 0, 20, doors=[(8, 9)])
    W += [[32, 8, 33.5, 8], [33.5, 8, 33.5, 9], [33.5, 9, 32, 9]]
    # Buero-Container 0..7 x 14..20, 2.8 m hoch
    W += [w + [0, 2.8] for w in hwall(14, 0, 7, doors=[(5.2, 6.1)])]
    W += [w + [0, 2.8] for w in vwall(7, 14, 20)]
    boxes = []
    import random
    rnd = random.Random(7)
    # Hochregale (Doppelregal 1.1 m tief): Rahmen alle 2.7 m, je Fach und Seite eine Palette mit
    # unterschiedlicher Ladung/Ueberstand, manche Faecher leer (auf Sensorhoehe durchsichtig) ->
    # Regalgaenge sind nicht glatt, die Karten-Engine kann sich laengs orientieren (wie in echt)
    for x, y1, y2 in [(10, 3, 17), (13.5, 3, 12.5), (17, 5, 17), (20.5, 3, 14), (24, 7, 17.5)]:
        nb = max(1, round((y2 - y1) / 2.7))
        bay = (y2 - y1) / nb
        for k in range(nb + 1):
            yk = y1 + k * bay
            for sx in (-0.5, 0.5):
                boxes.append(Z([x + sx, yk, 0.1, 0.1], 0, 4.5, "Regalrahmen"))
        for k in range(nb):
            yc = y1 + (k + 0.5) * bay
            for side in (-1, 1):
                if rnd.random() < 0.18:
                    continue                                  # Fach leer
                depth = rnd.uniform(0.35, 0.5)
                over = rnd.uniform(-0.15, 0.08)               # Ladung steht vor / zurueck
                length = bay - 0.3 - rnd.uniform(0.0, 0.8)
                cx = x + side * (0.55 + over - depth / 2)
                cy = yc + rnd.uniform(-0.2, 0.2)
                boxes.append(Z([round(cx, 3), round(cy, 3), round(depth, 3), round(length, 3)], 0.15,
                               round(rnd.uniform(1.25, 1.6), 2), "Palette im Regal"))
        boxes.append(Z([x, (y1 + y2) / 2, 1.1, y2 - y1], 1.7, 1.8, "Regalboden"))
        boxes.append(Z([x, (y1 + y2) / 2, 1.1, y2 - y1], 3.2, 3.3, "Regalboden"))
    boxes += [Z([28.5, 15.5, 4.0, 1.1], 0, 3.0, "Querregal"), Z([27.8, 4.0, 1.2, 1.2], 0, 1.6, "Palette gestapelt"),
              Z([29.6, 4.6, 1.2, 1.2, 20], 0, 1.4, "Palette gestapelt"), Z([26.5, 11.0, 1.2, 1.2], 0, 0.9, "Palette"),
              Z([3.0, 5.0, 2.4, 1.0], 0, 1.0, "Packtisch"), Z([2.0, 9.5, 1.2, 1.2, 35], 0, 1.5, "Gitterbox"),
              Z([1.5, 16.0, 1.6, 0.7], 0, TABLE, "Tisch"), Z([5.5, 18.8, 1.8, 0.7], 0, 1.9, "Schrank"),
              Z([3.5, 17.0, 7.0, 6.0], 2.75, 2.8, "Containerdach"),
              # Ladezone vor den Rampen: Gitterkaefig, Ladegeraete, Palettenstapel (unregelmaessig)
              Z([20.0, 1.0, 3.2, 1.6], 0, 2.2, "Ladekaefig"), Z([12.2, 1.2, 0.8, 0.8, 12], 0, 1.6, "Palettenstapel"),
              Z([11.6, 0.45, 1.2, 0.5], 0, 1.4, "Palettenstapel"), Z([25.5, 1.4, 0.6, 1.8], 0, 1.8, "Werkbank-Schrank"),
              Z([18.6, 3.2, 1.0, 0.6, -25], 0, 1.3, "Gitterbox"), Z([28.8, 8.3, 2.4, 0.8], 0, 1.7, "Regal kurz"),
              Z([8.2, 15.0, 1.4, 0.7], 0, 1.5, "Gitterbox"),
              Z([16.0, 10.0, 32.0, 0.4], 5.4, 6.0, "Dachbinder"), Z([16.0, 4.0, 32.0, 0.4], 5.4, 6.0, "Dachbinder"),
              Z([16.0, 16.0, 32.0, 0.4], 5.4, 6.0, "Dachbinder")]
    circles = [Z([8.0, 10.0, 0.25], 0, 6.0, "Stuetze"), Z([22.5, 2.6, 0.25], 0, 6.0, "Stuetze"),
               Z([4.2, 7.0, 0.25], 0, 6.0, "Stuetze"), Z([27.0, 13.5, 0.25], 0, 6.0, "Stuetze"),
               Z([30.5, 10.5, 0.25], 0, 6.0, "Stuetze"), Z([15.2, 18.6, 0.3], 0, 1.2 + 0.3, "Tonne"),
               Z([4.6, 2.0, 0.4], 0, 1.0, "Kabeltrommel")]
    lines = [Z([1.0, 14.0, 4.5, 14.0], 1.0, 2.2, "Fensterband")]
    spawns = [[15.7, -0.6, 0], [15.1, 0.9, 20], [4.0, 11.0, -90], [27.0, 8.0, 90], [11.8, 15.0, 180]]
    return {"name": "warehouse", "description": "Lagerhalle 32 x 20 m: Hochregale, Rampen, Buero-Container; Start 0/1 = Rampe 2",
            "wall_height": 6.0, "sensor_z": 1.2, "wall_thickness": 0.2, "door_height": 2.0,
            "walls": W, "doors": list(DOORS), "boxes": boxes, "circles": circles, "lines": lines, "spawns": spawns}

def dump(d, path):
    def r(v):
        if isinstance(v, float): return round(v, 3)
        if isinstance(v, list): return [r(x) for x in v]
        if isinstance(v, dict): return {k: r(x) for k, x in v.items()}
        return v
    s = '{\n'
    keys = list(d)
    for i, k in enumerate(keys):
        v = d[k]
        if isinstance(v, list) and v and isinstance(v[0], (list, dict)):
            s += f'  "{k}": [\n' + ',\n'.join('    ' + json.dumps(r(x), ensure_ascii=False) for x in v) + '\n  ]'
        else:
            s += f'  "{k}": {json.dumps(r(v), ensure_ascii=False)}'
        s += ',\n' if i < len(keys) - 1 else '\n'
    s += '}\n'
    open(path, 'w').write(s)

out = sys.argv[1]
dump(office(), out + '/office.json')
dump(house(), out + '/house.json')
dump(warehouse(), out + '/warehouse.json')
dump({"name": "capture", "description": "Grundriss aus der Aufnahme scan_20261204_222842 (echtes Gebaeude, Waende mit Luecken)",
      "wall_height": 2.5, "floorplan": "captures/scan_20261204_222842_floorplan.json", "floorplan_walls_only": True,
      "spawns": [[0.0, 0.0, 0], [0.3, 1.2, 10], [0.5, 10.0, -90], [8.0, 20.0, 180]]}, out + '/capture.json')
