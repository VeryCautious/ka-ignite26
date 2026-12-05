#!/usr/bin/env python3
"""Kompatibilitaets-Huelle fuer die alte Engine-Schnittstelle (vor dem modularen Umbau).

Der Server benutzt inzwischen fleet.engines (Registry) und fleet.engines.map2d.Map2DEngine;
diese Datei bleibt nur, damit alte Skripte weiter laufen. Neuen Code bitte direkt gegen
fleet/engines/base.py schreiben (siehe ARCHITECTURE.md).

Beispiel (alte Schnittstelle):
    from fleet_engine import Engine, umdrehung_zu_scan
    eng = Engine()
    scan = umdrehung_zu_scan(winkel_grad, dist_mm, t_end=123.4, period=0.09)
    if scan is not None:
        eng.process("A", *scan)
    print(eng.agent_states())
"""
import numpy as np

from fleet.engines.map2d import MAX_R, MIN_POINTS, MIN_R, Map2DEngine, MapJob2D
from fleet.protocol import point_times
from rplidar_odometry import polar_to_xy

MapCopy = MapJob2D   # alter Name; MapCopy.build_raw() liefert das fruehere build()-dict


def umdrehung_zu_scan(angle_deg, dist_mm, t_end, period):
    """Eine Lidar-Umdrehung (Rohwerte in Messreihenfolge) -> (t_pts, pts) fuer FleetMap.process,
    None bei weniger als MIN_POINTS Punkten nach dem Entfernungsfilter. Gleiche Rechnung wie
    fleet.protocol.Scan.xy_filtered()."""
    a = np.asarray(angle_deg, float)
    d = np.asarray(dist_mm, float) / 1000.0
    if len(a) < MIN_POINTS or len(a) != len(d):
        return None
    t = point_times(a, t_end, period)
    keep = (d >= MIN_R) & (d <= MAX_R)
    if keep.sum() < MIN_POINTS:
        return None
    return t[keep], polar_to_xy(a[keep], d[keep])


class _OldJob:
    def __init__(self, job):
        self.job, self.version, self.points = job, job.version, job.points

    def build(self):
        return self.job.build_raw()


class Engine:
    """Alte Schnittstelle: process(name, t_pts, pts), map_copy().build() -> Rohdaten-dict."""

    def __init__(self):
        self.eng = Map2DEngine()
        self.fm = self.eng.fm

    def process(self, name, t_pts, pts):
        self.eng.process_xy(name, t_pts, pts)

    def reset_agent(self, name):
        self.eng.reset_agent(name)

    def agent_states(self):
        return self.eng.agent_states()

    def new_events(self):
        return self.eng.new_events()

    def map_version(self):
        return self.eng.map_version()

    def map_copy(self):
        return _OldJob(self.eng.map_copy())
