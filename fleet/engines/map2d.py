"""2D-Engine: gemeinsame Draufsicht-Karte aller Einsatzkraefte (fleetmap.py + floorplan.py).

Einzige Stelle im Server, die fleetmap/floorplan benutzt. Wenn sich dort Namen aendern, wird nur
hier angepasst. Alles ausser MapJob2D.build() darf nur aus EINEM Thread (dem Engine-Worker des
Servers) aufgerufen werden - FleetMap ist nicht thread-sicher.

Benutzte API (bitte stabil halten oder hier nachziehen):
    fleetmap.FleetMap()                     .process(name, t_pts, pts), .reset_agent(name), .agents, .events, .grid
    agent.pose (x, y, theta) oder None, agent.state ("WARTET"/"VERFOLGT"/"UNSICHER")
    grid.occupied_points(), grid.L, grid.res, grid.off, grid.is_free(xy), grid.version
    fleetmap.L_OCC, fleetmap.L_FREE         Schwellen fuer das Freiraum-/Belegt-Raster
    floorplan.extract_walls(points, res=, is_free=) -> .segments, .is_wall, .doors, .wall_length

Scan-Arten:
    scan2d  Scan.xy_filtered() (0,5-12 m, >= 30 Punkte) -> FleetMap.process
    scan3d  nur Umdrehungen mit waagrechter Messebene (fleet.kinematics.is_horizontal am Anfang und
            Ende der Umdrehung); die Punkte werden mit den Gelenkwinkeln je Punkt in den Koerperrahmen
            gedreht (x rechts, y vorne) und wie ein 2D-Scan behandelt, alle anderen ignoriert.

process() gibt True (verarbeitet), False (zu wenig Punkte, zaehlt beim Server als "empty") oder
None (Scan passt nicht, z.B. gekippte 3D-Umdrehung) zurueck.
"""
import copy
import time

import numpy as np

import fleetmap
import floorplan
from fleet import kinematics
from fleet.engines.base import Engine, MapJob
from fleet.pngutil import png_palette

MIN_R, MAX_R = 0.5, 12.0   # m, Entfernungsfilter wie in fleetmap.capture_scans
# scan3d: waagrechte Umdrehungen kommen beim Kippen nur in Schueben (roll180: ~2 je Periode). Dazwischen kann
# sich die Kraft bewegt haben - Odometrie und Einordnung koennen dann falsch einrasten. VERFOLGT wird fuer eine
# scan3d-Kraft deshalb erst gemeldet, wenn SCAN3D_CONFIRM waagrechte Umdrehungen in Folge entweder lueckenlos
# kamen (Abstand <= SCAN3D_MAX_GAP) oder die Kraft ueber die Luecke stillstand (Pose aendert sich um weniger
# als SCAN3D_STILL); sonst UNSICHER (Pose wird weiter gemeldet).
SCAN3D_MAX_GAP = 0.5       # s
SCAN3D_STILL = (0.15, 4.0) # m, Grad
SCAN3D_CONFIRM = 3
# Virtuelle Zeit fuer scan3d-Kraefte: fleetmap zaehlt Zeit ohne guten Abgleich (RECOVER_AFTER 0,5 s, LOST_AFTER
# 3 s) auf der Scan-Uhr. Bei roll180 kommen waagrechte Umdrehungen nur alle 3-6 s - eine einzige schlechte
# Umdrehung nach der Luecke liess eine STEHENDE Kraft schon "verlieren" (Wiederfinde-Suche, leicht verdrehte
# Posen, WARTET). Deshalb sieht fleetmap fuer scan3d eine Uhr, die je waagrechter Umdrehung hoechstens
# SCAN3D_VSTEP weiterlaeuft (Luecken werden herausgenommen); Ereignis-Zeiten werden zurueckgerechnet.
SCAN3D_VSTEP = 0.1         # s
MIN_POINTS = 30            # weniger Punkte -> Umdrehung wird nicht an FleetMap gegeben
RASTER_PALETTE = [(0, 0, 0, 0), (28, 38, 43, 255), (255, 215, 64, 255)]  # unbekannt (transparent), frei, belegt


def _f(v, nd):
    return round(float(v), nd)


def _r2(a):
    return np.round(np.asarray(a, float), 2).tolist()


def horizontal_xy(scan, min_r=MIN_R, max_r=MAX_R, min_points=MIN_POINTS):
    """scan3d mit waagrechter Messebene (vorher mit plane_horizontal() pruefen) -> (t_pts, pts (N,2)
    im Koerperrahmen) wie Scan.xy_filtered(), None bei zu wenig Punkten. Gelenkwinkel werden je Punkt
    beruecksichtigt (Schwenken waehrend der Umdrehung)."""
    j = scan.joints
    d = scan.dist_mm / 1000.0
    keep = (d >= min_r) & (d <= max_r)
    if keep.sum() < min_points:
        return None
    jk = j[keep]
    if np.ptp(jk, axis=0).max() < 1e-6:     # Gelenke stehen still: eine Rotation fuer alle Punkte
        ang = kinematics.horizontal_angles(scan.mount, scan.angle_deg[keep], jk[0, 0], jk[0, 1])
        a = np.radians(ang)
        pts = np.c_[d[keep] * np.sin(a), d[keep] * np.cos(a)]
    else:
        q = kinematics.body_points(scan.mount, scan.angle_deg[keep], d[keep], jk[:, 0], jk[:, 1])
        pts = q[:, :2]
    return scan.t_pts[keep], pts


def plane_horizontal(scan):
    """True, wenn die Messebene am Anfang und am Ende der Umdrehung waagrecht liegt (nur scan3d)."""
    j, m = scan.joints, scan.mount
    return (j is not None and m is not None and len(j) > 0
            and kinematics.is_horizontal(m, j[0, 0], j[0, 1]) and kinematics.is_horizontal(m, j[-1, 0], j[-1, 1]))


class MapJob2D(MapJob):
    """Kopie der Kartendaten, die ausserhalb des Engine-Threads ausgewertet werden darf."""

    def __init__(self, points, grid_copy, version):
        self.points, self.grid, self.version = points, grid_copy, version

    def build_raw(self):
        """Waende + Raster berechnen (dauert ~0,2 s, laeuft im Karten-Thread).
        -> dict mit segments/is_wall/doors/wall_length und raster (uint8: 0 unbekannt, 1 frei, 2 belegt)."""
        g = self.grid
        t0 = time.perf_counter()
        fp = floorplan.extract_walls(self.points, res=g.res, is_free=g.is_free)
        t_walls = time.perf_counter() - t0

        L = g.L
        known = L != 0
        rows, cols = np.flatnonzero(known.any(1)), np.flatnonzero(known.any(0))
        if len(rows) == 0:
            raster, origin = np.zeros((0, 0), np.uint8), (0.0, 0.0)
        else:
            i0, i1 = rows[0], rows[-1] + 1     # Index i <-> x
            j0, j1 = cols[0], cols[-1] + 1     # Index j <-> y
            sub = L[i0:i1, j0:j1]
            r = np.zeros(sub.shape, np.uint8)
            r[sub < fleetmap.L_FREE] = 1
            r[sub > fleetmap.L_OCC] = 2
            raster = r.T[::-1]                 # Zeilen = y absteigend (oben = Norden), Spalten = x
            origin = ((i0 - g.off) * g.res, (j1 - g.off) * g.res)  # Weltkoordinate der oberen linken Ecke
        return {
            "segments": fp.segments, "is_wall": fp.is_wall, "doors": fp.doors,
            "wall_length": fp.wall_length, "raster": raster, "origin": origin, "res": g.res,
            "walls_ms": t_walls * 1000.0,
        }

    def build(self):
        """Kartenprodukte gemaess fleet/engines/base.py (JSON wie bisher /api/map, PNG, Meta)."""
        r = self.build_raw()
        segs = np.asarray(r["segments"], float).reshape(-1, 4)
        is_wall = np.asarray(r["is_wall"], bool).reshape(-1)
        raster = r["raster"]
        png = png_palette(raster, RASTER_PALETTE)
        h, w = raster.shape if raster.size else (0, 0)
        doors = _r2(np.asarray(r["doors"], float).reshape(-1, 4))
        body = {
            "walls": _r2(segs[is_wall]),
            "edges": _r2(segs[~is_wall]),
            "doors": doors,
            "wall_length_m": round(float(r["wall_length"]), 1),
            "points": np.round(np.asarray(self.points, float), 2).ravel().tolist(),
            "raster": {"url": "{base}/map.png?v={version}",
                       "origin": [round(float(r["origin"][0]), 3), round(float(r["origin"][1]), 3)],
                       "res": r["res"], "width": int(w), "height": int(h),
                       "values": {"0": "unbekannt", "1": "frei", "2": "belegt"}},
        }
        meta = {"walls": int(is_wall.sum()), "edges": int((~is_wall).sum()), "doors": len(doors),
                "points": len(self.points), "wall_length_m": body["wall_length_m"],
                "walls_ms": round(r["walls_ms"], 1), "png_kb": round(len(png) / 1024, 1)}
        return {"json": body, "files": {"map.png": (png, "image/png")}, "meta": meta}


class Map2DEngine(Engine):
    name = "2d"
    title = "2D-Lage"
    view = "2d"
    kinds = ("scan2d", "scan3d")

    def __init__(self, **options):
        super().__init__(**options)
        self.fm = fleetmap.FleetMap()
        self._n_events = 0
        self.n_ignored = 0        # scan3d-Umdrehungen mit gekippter Messebene
        self._h3 = {}             # scan3d-Kraefte: {"t", "pose", "streak"} der letzten waagrechten Umdrehung

    def process(self, scan):
        if scan.kind == "scan3d":
            if not plane_horizontal(scan):
                self.n_ignored += 1
                return None
            xy = horizontal_xy(scan)
        else:
            xy = scan.xy_filtered(MIN_R, MAX_R, MIN_POINTS)
        if xy is None:
            return False
        if scan.kind == "scan3d":
            h = self._h3.setdefault(scan.agent, {"t": None, "pose": None, "streak": 0, "off": 0.0, "t_fm": None})
            if h["t_fm"] is not None and scan.t_end - h["t_fm"] > 1.5 * SCAN3D_VSTEP:
                h["off"] += scan.t_end - h["t_fm"] - SCAN3D_VSTEP
            h["t_fm"] = scan.t_end
            n_ev = len(self.fm.events)
            self.fm.process(scan.agent, xy[0] - h["off"], xy[1])
            if h["off"]:
                ev = self.fm.events
                for i in range(n_ev, len(ev)):
                    ev[i] = (ev[i][0] + h["off"], ev[i][1])
            self._confirm3d(scan.agent, scan.t_end)
        else:
            self.fm.process(scan.agent, *xy)
        return True

    def _confirm3d(self, name, t):
        a = self.fm.agents.get(name)
        h = self._h3.setdefault(name, {"t": None, "pose": None, "streak": 0, "off": 0.0, "t_fm": None})
        p = a.pose if a is not None else None
        cont = h["t"] is not None and t - h["t"] <= SCAN3D_MAX_GAP
        still = (h["pose"] is not None and p is not None
                 and np.hypot(p[0] - h["pose"][0], p[1] - h["pose"][1]) < SCAN3D_STILL[0]
                 and abs((p[2] - h["pose"][2] + np.pi) % (2 * np.pi) - np.pi) < np.radians(SCAN3D_STILL[1]))
        if a is not None and a.state == "VERFOLGT" and (cont or still):
            h["streak"] += 1
        else:
            h["streak"] = 0
        h["t"], h["pose"] = t, (None if p is None else tuple(p))

    def process_xy(self, name, t_pts, pts):
        """Direkt mit fertigen Punkten (Koerperrahmen) - fuer fleet_engine.py (alte Schnittstelle)."""
        self.fm.process(name, t_pts, pts)

    def reset_agent(self, name):
        self.fm.reset_agent(name)
        self._h3.pop(name, None)

    def agent_states(self):
        out = {}
        for name, a in self.fm.agents.items():
            p = a.pose
            state = str(a.state)
            h = self._h3.get(name)
            if h is not None and state == "VERFOLGT" and h["streak"] < SCAN3D_CONFIRM:
                state = "UNSICHER"       # scan3d: Pose aus zu wenigen/unzusammenhaengenden waagrechten Umdrehungen
            out[name] = {
                "pose": None if p is None else [_f(p[0], 3), _f(p[1], 3), _f(p[2], 4)],
                "state": state,
            }
        return out

    def new_events(self):
        ev = self.fm.events
        new = ev[self._n_events:]
        self._n_events = len(ev)
        return [(float(t), str(txt)) for t, txt in new]

    def map_version(self):
        return int(self.fm.grid.version)

    def map_copy(self):
        """Schnappschuss der Karte (im Engine-Thread, ~10-20 ms).
        Das Gitter wird flach kopiert, nur das Log-Odds-Feld L tief - mehr braucht is_free() nicht."""
        g = self.fm.grid
        gc = copy.copy(g)
        gc.L = g.L.copy()
        return MapJob2D(np.asarray(g.occupied_points(), float).reshape(-1, 2).copy(), gc, int(g.version))
