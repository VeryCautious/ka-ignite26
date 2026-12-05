"""Austauschbare Karten-Engines des Servers (fleet_server.py).

Der Server kennt nur die Registry und die Schnittstelle in base.Engine. Er reicht jeden Scan an
alle Engines weiter, deren `kinds` die Art des Scans enthaelt (in der Reihenfolge von --engines).
Die erste Engine ist die Primaer-Engine: ihre Posen erscheinen im Zustand und werden nachrangigen
Engines als scan.pose_hint mitgegeben.

    py -3.13 fleet_server.py --engines 2d,3d      # Standard
    py -3.13 fleet_server.py --engines 2d         # nur 2D (wie bisher)
"""
import importlib

ENGINES = {
    "2d": "fleet.engines.map2d:Map2DEngine",   # gemeinsame 2D-Karte (fleetmap + floorplan)
    "3d": "fleet.engines.map3d:Map3DEngine",   # 3D-Punktwolke / Voxel aus scan3d
    "recon3d": "fleet.engines.recon3d:Recon3DEngine",   # 3D-Modell: eigene Pose (3D-ICP), Freiraum, Struktur
}
DEFAULT_ENGINES = "2d,3d"


def load_engine(name):
    mod, cls = ENGINES[name].split(":")
    return getattr(importlib.import_module(mod), cls)
