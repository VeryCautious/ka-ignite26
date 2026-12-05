"""Simulierte Umgebung fuer den Sender (nur numpy).

world.py      Welt aus Wandsegmenten: Raycast, Kollision, Laden aus worlds/ oder *_floorplan.json
lidar.py      C1Model - Messmodell des RPLIDAR C1, an echten Aufnahmen kalibriert
motion.py     Bewegungsmodell einer Einsatzkraft, Autopilot (A*), manuelle Steuerung
keyboard.py   Tastaturabfrage im Terminal (Windows msvcrt, POSIX termios)
simulator.py  eine simulierte Einsatzkraft: Bewegung + Lidar -> Revolution, ohne Uhr steppbar
scan3d.py     3D-Teil (Zwei-Motor-Halterung), eigener Bereich

Benutzt von fleet/sources/sim.py (py -3.13 fleet_client.py sim --name A --world office). Doku: SIM.md
"""
