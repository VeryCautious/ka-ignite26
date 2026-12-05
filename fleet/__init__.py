"""Modulare Bausteine fuer Lidar-Einsatzkarte (Sender, Server, Simulation).

Paketaufbau (Einzelheiten und Vertraege: ARCHITECTURE.md):
    fleet.protocol      Nachrichtenformat Sender -> Server (scan2d / scan3d), Pruefung, Umrechnung
    fleet.kinematics    Lage des Lidars auf einer Zwei-Motor-Halterung -> 3D-Punkte
    fleet.sources       Sender-Seite: austauschbare Datenquellen (live, replay, sim, live3d)
    fleet.engines       Server-Seite: austauschbare Karten-Engines (2d, 3d)
    fleet.sim           Simulierte Umgebung (Welt, Lidar-Modell, Bewegung, Steuerung)
    fleet.comms         Funk (optional): Audio der Sender, Funksprueche, Transkription (COMMS.md)

Neue Module werden nur in der Registry des jeweiligen Pakets eingetragen (SOURCES / ENGINES);
fleet_client.py und fleet_server.py muessen dafuer nicht geaendert werden.
"""
