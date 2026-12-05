"""3D-Rekonstruktion aus einem gekippten/geschwenkten 2D-Lidar (RPLIDAR C1 auf Zwei-Motor-Halterung).

scenario.py   Szenario-Generator: Welt + Bewegung + Sweep + Sim3D + Rauschen -> fleet.protocol.Scan-Folge
              (offline, schneller als Echtzeit, mit Wahrheit; Kalibrierfehler und bewegte Person einstellbar)
truth.py      Wahrheit aus der Sim-Welt: Flaechen (Waende, Deckel, Boden, Decke), Objekte, Tueren, Sichtbarkeit
localize.py   Posenschaetzung beim Kippen: Baseline (2D-Engine), virtueller 2D-Scan, 3D-ICP gegen die Karte
voxels.py     Voxelkarte mit Freiraum-Loeschung (Log-Odds, Streifschuss-Schutz)
model.py      Struktur-Extraktion (Boden/Decke, Waende, Flaechen, Objekte, Durchgaenge) + Export OBJ/PLY/JSON
evaluate.py   Bewertung gegen die Wahrheit (Posenfehler, Punkt-zu-Flaeche, Abdeckung, Objekte, Tueren)
pipeline.py   Szenario -> Posen -> Karte -> Modell -> Bewertung; Experimentmatrix

Engine fuer den Server: fleet/engines/recon3d.py ("recon3d"). Doku: RECON3D.md
"""
