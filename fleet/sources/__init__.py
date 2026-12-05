"""Austauschbare Datenquellen des Senders (fleet_client.py).

Eine Quelle liefert Lidar-Umdrehungen (fleet.protocol.Revolution). fleet_client.py kennt nur die
Registry und die Schnittstelle in base.Source - eine neue Quelle = neue Datei + ein Eintrag hier.

Name -> "modul:Klasse" (wird erst bei Benutzung importiert, damit z.B. der Live-Sender ohne numpy laeuft).
Der Name ist zugleich das Unterkommando: py -3.13 fleet_client.py <name> --name A ...
"""
import importlib

SOURCES = {
    "live":   "fleet.sources.live:LiveSource",       # RPLIDAR C1 waagrecht (2D), nur pyserial
    "replay": "fleet.sources.replay:ReplaySource",   # Aufnahme in Echtzeit abspielen (numpy)
    "sim":    "fleet.sources.sim:SimSource",         # simulierte Umgebung, 2D (mit --3d: Halterung simuliert)
    "live3d": "fleet.sources.live3d:Live3DSource",   # RPLIDAR C1 auf Zwei-Motor-Halterung (3D)
    "hand3d": "fleet.sources.hand3d:Hand3DSource",   # RPLIDAR C1 von Hand gekippt, Winkel aus den Scans (3D, numpy)
}


def load_source(name):
    """Name -> Klasse (Unterklasse von base.Source)."""
    mod, cls = SOURCES[name].split(":")
    return getattr(importlib.import_module(mod), cls)
