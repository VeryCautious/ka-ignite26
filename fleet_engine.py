#!/usr/bin/env python3
"""Duenner Adapter zwischen fleet_server.py und der Karten-Engine (fleetmap.py, floorplan.py).

Nur diese Datei greift auf fleetmap/floorplan zu. Wenn sich dort Namen aendern, wird nur hier
angepasst. Alles ausser umdrehung_zu_scan() und MapCopy.build() darf nur aus EINEM Thread
(dem Engine-Worker des Servers) aufgerufen werden - FleetMap ist nicht thread-sicher.

Benutzte Engine-API (bitte stabil halten oder hier nachziehen):
    fleetmap.FleetMap()                     .process(name, t_pts, pts), .reset_agent(name), .agents, .events, .grid
    agent.pose (x, y, theta) oder None, agent.state ("WARTET"/"VERFOLGT"/"UNSICHER")
    grid.occupied_points(), grid.L, grid.res, grid.off, grid.is_free(xy), grid.version
    fleetmap.L_OCC, fleetmap.L_FREE         Schwellen fuer das Freiraum-/Belegt-Raster
    floorplan.extract_walls(points, res=, is_free=) -> .segments, .is_wall, .doors, .wall_length
    rplidar_odometry.polar_to_xy(angle_deg, dist_m)

Beispiel:
    from fleet_engine import Engine, umdrehung_zu_scan
    eng = Engine()
    scan = umdrehung_zu_scan(winkel_grad, dist_mm, t_ende=123.4, periode=0.09)
    if scan is not None:
        eng.process("A", *scan)
    print(eng.agent_states())
"""
import copy
import time

import numpy as np

import fleetmap
import floorplan
from rplidar_odometry import polar_to_xy

MIN_R, MAX_R = 0.5, 12.0   # m, Entfernungsfilter wie in fleetmap.capture_scans
MIN_POINTS = 30            # weniger Punkte -> Umdrehung wird nicht an die Engine gegeben


def umdrehung_zu_scan(angle_deg, dist_mm, t_end, period):
    """Eine Lidar-Umdrehung (Rohwerte in Messreihenfolge) -> (t_pts, pts) fuer FleetMap.process.

    Zeit je Punkt aus dem Winkel: der C1 dreht gleichmaessig, also t_i = t_end - (Restwinkel / 360) * period.
    Der Winkel wird ueber 360 -> 0 abgewickelt; der letzte Punkt bekommt genau t_end.
    (Gegen die Messnummer-Zeit der Aufnahmen geprueft: median 0,6 ms Abweichung, nur in den ersten
    Umdrehungen nach dem Motorstart bis ~20 ms.)
    Gibt None zurueck, wenn nach dem Entfernungsfilter weniger als MIN_POINTS Punkte bleiben.
    Thread-sicher (reine numpy-Rechnung)."""
    a = np.asarray(angle_deg, float)
    d = np.asarray(dist_mm, float) / 1000.0
    if len(a) < MIN_POINTS or len(a) != len(d):
        return None
    au = a + 360.0 * np.r_[0, np.cumsum(np.diff(a) < -180.0)]
    au = np.maximum.accumulate(au)  # Winkelrauschen darf die Zeit nicht rueckwaerts laufen lassen
    t = t_end - (au[-1] - au) / 360.0 * period
    keep = (d >= MIN_R) & (d <= MAX_R)
    if keep.sum() < MIN_POINTS:
        return None
    return t[keep], polar_to_xy(a[keep], d[keep])


def _f(v, nd):
    return round(float(v), nd)


class MapCopy:
    """Kopie der Kartendaten, die ausserhalb des Engine-Threads ausgewertet werden darf."""

    def __init__(self, points, grid_copy, version):
        self.points, self.grid, self.version = points, grid_copy, version

    def build(self):
        """Waende + Raster berechnen (dauert ~0,2 s, laeuft im Karten-Thread).
        Gibt dict mit segments/is_wall/doors/wall_length und raster (uint8: 0 unbekannt, 1 frei, 2 belegt)."""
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


class Engine:
    def __init__(self):
        self.fm = fleetmap.FleetMap()
        self._n_events = 0

    def process(self, name, t_pts, pts):
        self.fm.process(name, t_pts, pts)

    def reset_agent(self, name):
        """Einsatzkraft in der Engine vergessen (Sender neu gestartet); die Karte bleibt."""
        self.fm.reset_agent(name)

    def agent_states(self):
        """-> {name: {"pose": [x, y, theta] oder None, "state": str}}"""
        out = {}
        for name, a in self.fm.agents.items():
            p = a.pose
            out[name] = {
                "pose": None if p is None else [_f(p[0], 3), _f(p[1], 3), _f(p[2], 4)],
                "state": str(a.state),
            }
        return out

    def new_events(self):
        """Neue Engine-Ereignisse seit dem letzten Aufruf: Liste (t, text)."""
        ev = self.fm.events
        new = ev[self._n_events:]
        self._n_events = len(ev)
        return [(float(t), str(txt)) for t, txt in new]

    def map_version(self):
        return int(self.fm.grid.version)

    def map_copy(self):
        """Schnappschuss der Karte (im Engine-Thread aufrufen, ~10-20 ms).
        Das Gitter wird flach kopiert, nur das Log-Odds-Feld L tief - mehr braucht is_free() nicht."""
        g = self.fm.grid
        gc = copy.copy(g)
        gc.L = g.L.copy()
        return MapCopy(np.asarray(g.occupied_points(), float).copy(), gc, int(g.version))
