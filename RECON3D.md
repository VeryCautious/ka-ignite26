# 3D-Modell aus einem gekippten 2D-Lidar (fleet/recon3d, Engine `recon3d`)

Ziel: aus den Umdrehungen eines RPLIDAR C1 auf der Zwei-Motor-Halterung (HARDWARE_3D.md) ein echtes
3D-Modell des Raums bauen - Waende, Boden/Decke, Durchgaenge mit Sturzhoehe, Tische, Objekte - und dabei
messen, welches Kippmuster und welches Tempo funktionieren. Alles wurde in der 3D-Simulation gemessen
(Welten `office`/`house` mit Hoehen, C1-Rauschmodell, Gangwackeln), wo die Wahrheit bekannt ist.

## Kurzfassung fuer das Team

1. **Stehen und scannen funktioniert** (stop-and-scan, ohne Zusatzhardware): mit `tilt` +-45 Grad (3-6 s) oder
   `pan_tilt` liegt die eigene 3D-Pose bei 1-2 cm, das Modell bei 1-2 cm Punkt-zu-Flaeche (95 %), Raumhoehe
   +-0,2 cm, Durchgaenge mit Sturzhoehe auf 3-5 cm. `roll180` geht stehend auch (Pose 1-3 cm), sieht die Decke
   vollstaendig, hat aber pro Periode ~1/3 der Zeit keine Laengsinformation (Messebene quer).
2. **Gehen mit einem kippenden 2D-Lidar allein funktioniert nicht verlaesslich** - mit keinem Muster, keiner
   Periode (ICP3D ohne IMU: 0 von 36 Laeufen langsam/gehend unter 30 cm). Der Grund ist Geometrie (siehe unten), nicht
   Rechenzeit. Die heutige 2D-Engine ist beim Kippen im Gehen ebenfalls blind (2-3 m Fehler).
3. **Mit einer IMU (Drehrate + Beschleunigung) geht es**: `pan_tilt` 4 s: 2 cm bei 0,5 m/s, 6 cm bei 0,7 m/s
   im Mittel (Reisetempo 1,0-1,2 m/s), 3/3 Seeds, 0 % falsch-sicher, Modell 2-7 cm (95 %). `tilt` +-45 Grad 3 s:
   5 bzw. 7 cm, gehend aber nur 2/3 Seeds (14 % falsch-sicher). `roll180` bleibt auch mit IMU unbrauchbar im
   Gehen (1-3 m). Eine IMU (z.B. BNO085/BMI088) an der Halterung ist die wichtigste Hardware-Empfehlung; sie
   braucht ein Protokollfeld (heute nicht vorhanden).
4. **Empfehlung Kippmuster:** zwei Servos mit `pan_tilt` (Kippen +-45 Grad / 4 s, Schwenken +-90 Grad / 40 s) -
   im Test das robusteste Muster, stehend wie gehend. Mit nur einem Kippservo: `tilt` +-45 Grad mit **3 s**
   (60 Grad/s, Servo schafft das), nicht 6 s. Nicht `roll180` fuer den Betrieb im Gehen; `roll180` 12 s nur fuer
   ein vollstaendiges Rundum-Bild mit Decke im Stehen (dann ist die 2D-Engine-Pose stehend exakt und die heutige
   Engine `3d` reicht). Gehtempo mit IMU bis ~0,7 m/s im Mittel getestet; ohne IMU: stehen bleiben
   (je Standort mindestens eine Kipp-Periode, besser zwei).
5. **Kalibrierung ist wichtiger als Rauschen:** 1 Grad Fehler im Kipp-Nullpunkt = +2-4 cm Flaechenfehler und
   +2 cm Raumhoehe, 2 Grad = +7-12 cm bzw. +7 cm. 2 cm `lidar_offset`-Fehler = 2 cm. 20 ms falscher
   Servo-Nachlauf = +2-3 cm (Doppelflaechen bei Auf-/Abfahrt). Doppeltes Distanzrauschen ist fast egal.
   -> Kipp-Nullpunkt auf <= 0,5 Grad kalibrieren (Wasserwaage/Boden-Ebene), Nachlauf nach HARDWARE_3D.md.
6. **Ehrlichkeit:** die 2D-Engine meldet scan3d-Kraefte nur noch VERFOLGT, wenn die waagrechten Umdrehungen
   lueckenlos kamen oder die Kraft stillstand (Integrationsfall "4 m Fehler, VERFOLGT" behoben), und eine
   stehende 3D-Kraft verliert ihre Pose nicht mehr in den Luecken zwischen waagrechten Umdrehungen. recon3d
   meldet VERFOLGT nur bei sigma <= 15 cm und ohne IMU nicht waehrend/kurz nach Bewegung; Rest-Falschmeldungen
   beim Gehen ohne IMU 2-10 % der Umdrehungen (siehe Tabelle) - recon3d-Posen ohne IMU im Gehen nicht vertrauen.
7. **Engine `recon3d`** ist eingetragen, aber **nicht Standard** (Begruendung unten).

## Dateien

| Datei | Inhalt |
|---|---|
| `fleet/recon3d/scenario.py` | Szenario-Generator: Welt + Bewegung (stand/slow/walk) + Sweep + Sim3D + C1-Rauschen -> `fleet.protocol.Scan`-Folge wie vom Server (JSON-Rundung, Gelenk-Interpolation), mit Wahrheit; Kalibrierfehler (Gelenk-Bias, Nachlauf, lidar_offset), bewegte Person, simulierte IMU (`synth_imu`) |
| `fleet/recon3d/truth.py` | Wahrheit: Flaechen-Primitive (Wandrechtecke mit z-Bereich, Deckel, Boden, Decke), Objekte und Tueren aus der Welt-JSON, Sichtbarkeit |
| `fleet/recon3d/localize.py` | Posenschaetzer `Baseline2D`, `Virtual2D`, `ICP3D` (Standard) |
| `fleet/recon3d/voxels.py` | Voxelkarte mit Freiraum-Loeschung (Log-Odds int8 in 16^3-Bloecken, Streifschuss-Schutz) |
| `fleet/recon3d/model.py` | Struktur-Extraktion + Export OBJ/PLY/JSON |
| `fleet/recon3d/evaluate.py` | Posenfehler (nach starrer Ausrichtung), Punkt-zu-Flaeche, Wandabdeckung, Raumhoehe, Objekte/Tische, Durchgaenge, Geisterpunkte |
| `fleet/recon3d/pipeline.py` | Offline-Kette Szenario -> 2D-Engine (pose_hint wie im Server) -> Schaetzer -> Karte -> Modell -> Bewertung; Experimentmatrix (parallel) |
| `fleet/recon3d/plots.py` | Grafiken (Draufsicht/Schnitt/3D gegen Wahrheit, Posenfehler-Kurven) |
| `fleet/engines/recon3d.py` | Engine `recon3d` fuer den Server |
| `test_recon3d.py` | Schnelltests (~1 min) und `--full` (Matrix), `--table`, `--figures` |
| Ergebnisse | `captures/recon3d_results.json`, `captures/recon3d_table.md`, `captures/recon3d_*.png`, `captures/recon3d_model.obj` |

```bat
py -3.13 test_recon3d.py            :: Schnelltests
py -3.13 test_recon3d.py --full     :: Experimentmatrix (72 Szenarien, parallel, ~5 min auf 20 Kernen)
py -3.13 fleet_server.py --engines 2d,3d,recon3d
```

## Verfahren

### Posenschaetzung beim Kippen (das Kernproblem)

**a) Baseline (heute):** Die 2D-Engine sieht nur waagrechte Umdrehungen (roll180: 1-4 je halbe Periode). Beim
Gehen liegen dazwischen 3-6 s - fleetmap verliert die Kraft (LOST_AFTER 3 s) oder rastet falsch ein. Im
Integrationstest meldete sie VERFOLGT bei 4 m Fehler.

**b) Virtueller 2D-Scan (`Virtual2D`):** 3D-Punkte im Band 0,3-2,0 m, 0,4 s mit Bewegungsvorhersage gesammelt,
an eine eigene `fleetmap.FleetMap`. Funktioniert stehend mit tilt leidlich (10 cm), sonst nicht: eine steile
Messebene liefert nur zwei Wandstreifen links/rechts (keine Rundumsicht), und die 2D-Freiraumlogik ist fuer
projizierte 3D-Strahlen falsch (ein Strahl, der ueber ein Regal hinweg die Wand trifft, loescht das Regal
in der 2D-Karte). Verworfen.

**c) 3D-Scan-zu-Karte (`ICP3D`, Standard):** siehe Kopf von `fleet/recon3d/localize.py`. Kernpunkte:
- Punkt-zu-Ebene-ICP jeder Umdrehung gegen eine 10-cm-Voxelkarte (Teilkarte 10 m, Normalen per PCA), nur
  senkrechte Flaechen; einzelne waagrechte Streifen gelten als senkrechte Wand (entfernte Waende sieht eine
  Umdrehung nur auf einer Hoehe - ohne das fehlt genau die Laengsinformation).
- Geschaetzt werden Pose UND Geschwindigkeit (6 Parameter): bei 1 m/s verschmiert eine Umdrehung 10 cm; ohne
  Entzerrung ist die Lage laengs der Gehrichtung nicht mehr messbar (Kostenfunktion flach).
- Filter mit ehrlicher Unsicherheit: Richtungen, die eine Umdrehung nicht festlegt, uebernimmt die Vorhersage,
  ihre Unsicherheit waechst. Der Zustand heisst nur dann VERFOLGT, wenn sigma_pos <= 15 cm.
- Torwaechter: erklaerte Punkte, Restfehler, Mahalanobis-Sprung, Geschwindigkeitssprung, Freiraum-Widerspruch,
  Eindeutigkeit entlang der unsichersten Richtung, Wiederfinden erst nach zwei bestaetigenden Umdrehungen.
- Optional IMU (Drehrate + Beschleunigung, simuliert mit Bias/Rauschen) als Steuergroesse der Vorhersage.

**Warum roll180 beim Gehen versagt (Geometrie, kein Programmfehler):** Die Kippachse ist die Querachse. Bei
Kippwinkeln um 90 Grad (60..120 Grad) liegt die Messebene quer zur Gehrichtung: sie trifft Boden, Decke und die
Seitenwaende, aber nichts, was die Lage laengs der Gehrichtung oder den Kurswinkel festlegt. Das ist 1/3 jeder
Periode (P = 6 s: zweimal 1 s, P = 12 s: zweimal 2 s). In dieser Zeit muss die Vorhersage tragen; ohne IMU
schaetzt das Filter Gehtempo und Gangwackeln (Kurs +-2,5 Grad bei ~1 Hz) nicht genau genug, danach rastet es
nicht sicher wieder ein. Mit `tilt` +-45 Grad (oder `pan_tilt`) ist die Messebene nie steiler als 45 Grad: es
gibt in jeder Umdrehung Punkte auf Waenden in Gehrichtung.

### 3D-Modell
- Voxelkarte 5 cm: Trefferschwerpunkte + Log-Odds mit Freiraum (Treffer +0.9, Durchsicht -0.4, wie fleetmap);
  ausgegeben werden Voxel mit Log-Odds > 0.5 und >= 2 Treffern. Streifschuss-Schutz: ein Strahl loescht nur
  bis 1.5 Voxel / sin(Einfallswinkel in der Messebene) vor seinem Treffer (Einfallswinkel aus der Richtung der
  Scanlinie), flacher als ~9 Grad gar nicht. Ohne das radieren flache Strahlen Boden und Waende weg.
- Struktur (`model.extract`): Boden/Decke aus dem z-Histogramm waagrechter Punkte; Waende = senkrechte Punkte im
  Band 0,2-1,9 m ueber Boden (unter den Tuerstuerzen) -> `floorplan.extract_walls` (dieselbe Hough-Wandsuche
  wie die 2D-Karte), Hoehenbereich je Wand aus allen Punkten auf der Wandebene, `full` = Raumwand;
  Durchgaenge = Luecke 0,6-1,6 m zwischen kollinearen Wandstuecken, unten frei (Freiraum-Karte), Sturzhoehe =
  unterster Punkt darueber; waagrechte Flaechen (Hoehenlagen, 2D-Komponenten, konvexe Huelle); Objekte =
  Rest-Komponenten mit gedrehtem Rechteck und Hoehe.
- Export: `model.obj` (Wand-Quads, Stuerze, Boden/Decke als 0,5-m-Raster, Flaechen, Objekt-Quader),
  `model.ply` (Punkte mit Klassenfarbe), JSON `model` (siehe Engine).

## Ergebnisse (Simulation, office, 40 s je Lauf, 3 Seeds/Startpunkte)

Matrix: Bewegung (stehend / langsam 0,4-0,6 m/s / gehend 1,0-1,2 m/s Reisetempo mit Pausen und Drehungen) x
Sweep (roll180 3/6/12 s, tilt +-45 Grad 3/6 s, pan_tilt 4 s) x 3 Seeds; dazu Rauschen x2, Kalibrierfehler,
bewegte Person, Welt `house`. Erste 3 s stehen alle still (Einschalten). Lagefehler nach starrer Ausrichtung
des Kartenrahmens auf die Wahrheit. Volle Daten: `captures/recon3d_results.json`; neu erzeugen mit
`py -3.13 test_recon3d.py --full` (~5 min auf 20 Kernen).

| Bewegung | Sweep | Periode | Tempo | 2D-Engine heute | virt. 2D | ICP3D | ICP3D+IMU | Punkt-Flaeche 95 % (ICP3D / +IMU / Wahrheits-Posen) | Wandabdeckung (ICP3D / +IMU / Wahrheit) | Tische* | Tueren* |
|---|---|---|---|---|---|---|---|---|---|---|---|
| stand | pan_tilt | 4 s | 0.00 m/s | 0 cm (3/3 ok, 61 % V, 0 % falsch) | 12 cm (3/3 ok, 95 % V, 9 % falsch) | 0 cm (3/3 ok, 88 % V, 0 % falsch) | 1 cm (3/3 ok, 93 % V, 0 % falsch) | 1.2 / 1.2 / 1.4 cm | 90 / 90 / 91 % | 0/0 | 2/3 |
| stand | roll180 | 3 s | 0.00 m/s | 999 cm (0/3 ok, 0 % V, 0 % falsch) | 46 cm (1/3 ok, 98 % V, 55 % falsch) | 3 cm (3/3 ok, 35 % V, 0 % falsch) | 8 cm (2/3 ok, 64 % V, 5 % falsch) | 4.0 / 7.7 / 0.8 cm | 57 / 46 / 77 % | 0/0 | 2/3 |
| stand | roll180 | 6 s | 0.00 m/s | 0 cm (3/3 ok, 1 % V, 0 % falsch) | 49 cm (0/3 ok, 70 % V, 37 % falsch) | 3 cm (3/3 ok, 26 % V, 0 % falsch) | 18 cm (2/3 ok, 32 % V, 2 % falsch) | 3.8 / 5.0 / 0.6 cm | 59 / 52 / 74 % | 0/0 | 2/3 |
| stand | roll180 | 12 s | 0.00 m/s | 0 cm (3/3 ok, 50 % V, 0 % falsch) | 56 cm (0/3 ok, 82 % V, 76 % falsch) | 1 cm (2/3 ok, 12 % V, 2 % falsch) | 446 cm (0/3 ok, 7 % V, 7 % falsch) | 3.0 / 109.0 / 0.6 cm | 51 / 1 / 69 % | 0/0 | 2/3 |
| stand | tilt | 3 s | 0.00 m/s | 999 cm (1/3 ok, 0 % V, 0 % falsch) | 10 cm (3/3 ok, 93 % V, 8 % falsch) | 1 cm (3/3 ok, 85 % V, 0 % falsch) | 1 cm (3/3 ok, 94 % V, 0 % falsch) | 2.1 / 1.3 / 1.2 cm | 70 / 72 / 74 % | 0/0 | 2/3 |
| stand | tilt | 6 s | 0.00 m/s | 0 cm (3/3 ok, 74 % V, 0 % falsch) | 7 cm (3/3 ok, 67 % V, 6 % falsch) | 1 cm (3/3 ok, 66 % V, 0 % falsch) | 2 cm (3/3 ok, 87 % V, 0 % falsch) | 4.5 / 2.3 / 1.0 cm | 63 / 72 / 75 % | 0/0 | 2/3 |
| slow | pan_tilt | 4 s | 0.47 m/s | 254 cm (0/3 ok, 0 % V, 0 % falsch) | 71 cm (0/3 ok, 22 % V, 20 % falsch) | 243 cm (0/3 ok, 2 % V, 2 % falsch) | 2 cm (3/3 ok, 87 % V, 0 % falsch) | 75.9 / 2.4 / 1.2 cm | 3 / 58 / 60 % | 7/19 | 15/24 |
| slow | roll180 | 3 s | 0.47 m/s | 999 cm (0/3 ok, 0 % V, 0 % falsch) | 83 cm (0/3 ok, 37 % V, 27 % falsch) | 256 cm (0/3 ok, 3 % V, 3 % falsch) | 335 cm (1/3 ok, 26 % V, 6 % falsch) | 70.6 / 112.1 / 0.8 cm | 1 / 0 / 56 % | 1/19 | 3/24 |
| slow | roll180 | 6 s | 0.47 m/s | 122 cm (0/3 ok, 0 % V, 0 % falsch) | 245 cm (0/3 ok, 56 % V, 54 % falsch) | 258 cm (0/3 ok, 3 % V, 3 % falsch) | 135 cm (0/3 ok, 29 % V, 29 % falsch) | 73.7 / 66.1 / 0.7 cm | 1 / 4 / 55 % | 1/19 | 1/24 |
| slow | roll180 | 12 s | 0.47 m/s | 272 cm (0/3 ok, 0 % V, 0 % falsch) | 87 cm (0/3 ok, 21 % V, 18 % falsch) | 248 cm (0/3 ok, 3 % V, 3 % falsch) | 200 cm (0/3 ok, 6 % V, 6 % falsch) | 69.4 / 80.3 / 0.7 cm | 1 / 1 / 51 % | 0/19 | 0/24 |
| slow | tilt | 3 s | 0.47 m/s | 999 cm (0/3 ok, 0 % V, 0 % falsch) | 74 cm (0/3 ok, 59 % V, 35 % falsch) | 240 cm (0/3 ok, 4 % V, 4 % falsch) | 5 cm (3/3 ok, 89 % V, 0 % falsch) | 74.7 / 5.8 / 1.2 cm | 3 / 52 / 59 % | 7/19 | 15/24 |
| slow | tilt | 6 s | 0.47 m/s | 280 cm (0/3 ok, 0 % V, 0 % falsch) | 127 cm (0/3 ok, 84 % V, 81 % falsch) | 246 cm (0/3 ok, 4 % V, 4 % falsch) | 87 cm (1/3 ok, 52 % V, 24 % falsch) | 74.9 / 58.0 / 0.9 cm | 1 / 4 / 56 % | 3/19 | 6/24 |
| walk | pan_tilt | 4 s | 0.71 m/s | 290 cm (0/3 ok, 0 % V, 0 % falsch) | 109 cm (0/3 ok, 26 % V, 17 % falsch) | 232 cm (0/3 ok, 10 % V, 10 % falsch) | 6 cm (3/3 ok, 92 % V, 0 % falsch) | 86.6 / 7.3 / 1.1 cm | 3 / 51 / 55 % | 5/21 | 14/28 |
| walk | roll180 | 3 s | 0.71 m/s | 999 cm (0/3 ok, 0 % V, 0 % falsch) | 101 cm (0/3 ok, 24 % V, 23 % falsch) | 265 cm (0/3 ok, 3 % V, 3 % falsch) | 241 cm (0/3 ok, 19 % V, 19 % falsch) | 72.9 / 89.2 / 0.8 cm | 0 / 2 / 52 % | 1/21 | 0/28 |
| walk | roll180 | 6 s | 0.71 m/s | 223 cm (0/3 ok, 0 % V, 0 % falsch) | 80 cm (0/3 ok, 16 % V, 13 % falsch) | 281 cm (0/3 ok, 3 % V, 3 % falsch) | 237 cm (0/3 ok, 19 % V, 19 % falsch) | 85.0 / 88.8 / 0.7 cm | 1 / 4 / 51 % | 0/21 | 0/28 |
| walk | roll180 | 12 s | 0.71 m/s | 263 cm (0/3 ok, 0 % V, 0 % falsch) | 249 cm (0/3 ok, 29 % V, 29 % falsch) | 245 cm (0/3 ok, 3 % V, 3 % falsch) | 293 cm (0/3 ok, 5 % V, 5 % falsch) | 72.9 / 85.9 / 0.7 cm | 1 / 1 / 49 % | 0/21 | 0/28 |
| walk | tilt | 3 s | 0.71 m/s | 999 cm (0/3 ok, 0 % V, 0 % falsch) | 144 cm (0/3 ok, 24 % V, 23 % falsch) | 237 cm (0/3 ok, 6 % V, 6 % falsch) | 7 cm (2/3 ok, 74 % V, 14 % falsch) | 88.1 / 8.3 / 1.2 cm | 3 / 42 / 55 % | 5/21 | 9/28 |
| walk | tilt | 6 s | 0.71 m/s | 293 cm (0/3 ok, 0 % V, 0 % falsch) | 252 cm (0/3 ok, 29 % V, 29 % falsch) | 268 cm (0/3 ok, 2 % V, 2 % falsch) | 24 cm (2/3 ok, 66 % V, 13 % falsch) | 75.8 / 13.1 / 1.0 cm | 1 / 26 / 51 % | 4/21 | 7/28 |

Posenspalten: Median des mittleren Lagefehlers ueber 3 Seeds (999 = keine Pose), ok = Mittel < 30 cm, V = Anteil Umdrehungen als VERFOLGT gemeldet, falsch = VERFOLGT mit > 30 cm Fehler. * gefunden/sichtbar, Modell aus ICP3D (stehend) bzw. ICP3D+IMU (gehend), Summe ueber Seeds.

Sonderfaelle (Seed 2, office; Modell aus ICP3D ohne IMU, Pose: Mittel cm):

| Szenario | ICP3D Pose | ICP3D+IMU Pose | Punkt-Flaeche Mittel/95 % (ICP3D) | Punkt-Flaeche 95 % (Wahrheits-Posen) | Raumhoehe | Geisterpunkte |
|---|---|---|---|---|---|---|
| office-stand-roll1806s-n2 | 27 | 6 | 2.5/15.3 cm | 1.2 cm | 0.0 cm | - |
| office-walk-roll1806s-n2 | 240 | 567 | 24.5/81.6 cm | 1.1 cm | 0.0 cm | - |
| office-stand-roll1806s-n1-jb1 | 7 | 5 | 1.7/4.6 cm | 3.7 cm | 2.3 cm | - |
| office-stand-roll1806s-n1-jb2 | 7 | 3 | 2.6/7.6 cm | 7.5 cm | 6.9 cm | - |
| office-stand-roll1806s-n1-off2cm | 16 | 4 | 2.4/9.2 cm | 2.0 cm | 0.1 cm | - |
| office-stand-roll1806s-n1-lag20ms | 6 | 986 | 2.3/5.6 cm | 3.6 cm | 2.0 cm | - |
| office-stand-roll1806s-n1-person | 11 | 7 | 1.9/7.5 cm | 0.6 cm | 0.0 cm | 47 |
| house-walk-roll1806s-n1 | 263 | 27 | 34.5/111.9 cm | 0.8 cm | 0.0 cm | - |
| house-slow-roll1806s-n1 | 260 | 6 | 18.9/76.4 cm | 0.8 cm | 0.0 cm | - |
| office-stand-tilt6s-n2 | 1 | 2 | 1.8/5.7 cm | 1.6 cm | 0.0 cm | - |
| office-walk-tilt6s-n2 | 285 | 6 | 37.3/88.5 cm | 1.3 cm | -0.1 cm | - |
| office-stand-tilt6s-n1-jb1 | 1 | 0 | 2.4/6.4 cm | 5.8 cm | 1.7 cm | - |
| office-stand-tilt6s-n1-jb2 | 1 | 0 | 3.4/11.5 cm | 11.6 cm | 6.4 cm | - |
| office-stand-tilt6s-n1-off2cm | 0 | 1 | 2.1/5.9 cm | 2.0 cm | 2.0 cm | - |
| office-stand-tilt6s-n1-lag20ms | 1 | 1 | 2.1/5.3 cm | 3.0 cm | 4.3 cm | - |
| office-stand-tilt6s-n1-person | 1 | 1 | 1.7/5.6 cm | 0.6 cm | 0.0 cm | 19 |
| house-walk-tilt6s-n1 | 205 | 4 | 38.1/103.0 cm | 0.9 cm | -0.1 cm | - |
| house-slow-tilt6s-n1 | 262 | 8 | 44.2/100.2 cm | 0.9 cm | -0.1 cm | - |


Lesehilfe und Befunde:
- **2D-Engine heute**: stehend exakt (0 cm), wenn sie genug waagrechte Umdrehungen bekommt - bei roll180/tilt
  3 s praktisch nie (eine Umdrehung ueberstreicht 12 Grad, nur Umdrehungen mit Anfang UND Ende innerhalb +-3 Grad
  zaehlen) -> keine Pose ("999"). Beim Gehen 1-3 m daneben; dank der map2d-Aenderung aber nie mehr als VERFOLGT.
- **Virtueller 2D-Scan**: stehend 7-12 cm mit tilt/pan_tilt, sonst unbrauchbar und oft falsch-sicher.
- **ICP3D**: stehend die beste Pose (0-3 cm) mit allen Mustern; beim Gehen ohne IMU verloren (ehrlich meist
  UNSICHER/VERLOREN). Mit IMU: tilt/pan_tilt gut (2-7 cm), tilt 6 s schlechter als 3 s (laengere Phasen bei
  +-45 Grad mit wenig Laengsinformation), roll180 nicht.
- **Modell** (Wahrheits-Posen = obere Grenze): 0,6-1,4 cm (95 %); mit geschaetzten Posen stehend 1-5 cm, gehend
  mit IMU 2-13 cm. Wandabdeckung = Anteil der von der Trajektorie sichtbaren Wandflaeche mit Punkten in 10 cm:
  stehend 60-90 %, gehend 40 s ~50 %. Tische (Platten 0,75 m) werden gefunden, wenn ihre Platte aus mehreren
  Richtungen getroffen wurde (Hoehe auf 0,1-1 cm), sonst als Objekt. Tueren: gefunden mit Sturzhoehe 2,0 m +-5 cm.
- **Freiraum-Loeschung**: bewegte Person vor dem Stativ - Geisterpunkte 154 -> 33 (Wahrheits-Posen,
  `test_carving`), ohne erkennbaren Verlust an Wand-/Bodenpunkten (Punkt-Flaeche 95 % 0,63 -> 0,56 cm).
- **Kalibrierfehler** (Sonderfaelle, Spalte "Wahrheits-Posen"): Gelenk-Bias 1/2 Grad -> 3,7/7,5 cm (roll180) bzw.
  5,8/11,6 cm (tilt) 95 % und Raumhoehe +2/+7 cm; lidar_offset 2 cm -> 2 cm; Nachlauf 20 ms -> 3-4 cm. Die
  ICP3D-Posen schlucken einen Teil davon (die Pose verschiebt sich so, dass die Karte konsistenter wird).
- **IMU-Grenze**: stehend mit roll180 12 s versagt die IMU-Variante (446 cm): 2 s lange Phasen ohne
  Laengsinformation + Beschleunigungs-Bias ohne Stillstandserkennung. Fuer echte Hardware: Zero-Velocity-Update
  (Stillstand aus der IMU-Varianz) einbauen, bevor man der IMU-Variante stehend traut.


## Engine `recon3d` (Server)

- `fleet/engines/recon3d.py`, Registry-Eintrag `recon3d` in `fleet/engines/__init__.py`, view `3d`, kinds `scan3d`.
  Erbt von `Map3DEngine` (Voxelspeicher, Punktwolken-Format), ersetzt Pose (ICP3D), Entzerrung, Freiraum-Loeschung
  und baut in `MapJob.build()` (Karten-Thread, `map_period` 3 s) das Modell.
- JSON `GET /api/map?engine=recon3d`: das 3D-Format aus ARCHITECTURE.md (`voxel, count, bounds, points{url,
  format, count}, agents`) - das Dashboard zeigt die Punktwolke ohne Aenderung - plus
  `"model": {"floor_z", "ceiling_z", "walls": [{p0, p1, z0, z1, length, full}], "surfaces": [{center, z, area,
  size, angle, polygon}], "objects": [{center, size, angle, z0, z1, corners, points}], "openings": [{center, p0,
  p1, width, lintel}]}` (Waende z absolut, Flaechen/Objekte/Stuerze relativ zum Boden) und
  `"files": {"obj": ".../model.obj", "ply": ".../model.ply"}` (`GET /api/recon3d/model.obj`).
- Rechenzeit (WSL, Python 3.12): process() im Mittel 18 ms je Umdrehung (95 % 39 ms, Spitzen bei Teilkarten-Neubau und Wiederfinde-Suche), Windows/Python 3.13 gleich; `build()` 25-200 ms je nach Kartengroesse (Modell-Extraktion), alle 3 s. Zum Vergleich `3d`: 0,4 ms. Im laufenden Server (2d,3d,recon3d, eine Sim-Kraft) 20-45 ms je Scan bei voll ausgelasteter CPU.
- `agent_states()`: `pose`, `state` (VERFOLGT/UNSICHER/VERLOREN/WARTET), `sigma_m`, `pose_src: "icp3d"`.
- **Nicht Standard** (`DEFAULT_ENGINES` bleibt `2d,3d`): ohne IMU ist die eigene Pose beim Gehen nicht verlaesslich
  (siehe Tabelle) und die Engine braucht ~10x so viel Rechenzeit wie `3d`. Stehend (stop-and-scan) ist sie besser
  als `3d` (gleiche Pose, aber Freiraum-Loeschung + Modell). Empfehlung: zum Testen `--engines 2d,3d,recon3d`.

**Posen-Zusammenfuehrung im Server** (`fleet_server.py`, `_publish`): je Kraft gewinnt der Eintrag der
Primaer-Engine (`2d`), nachrangige Engines nur fuer Kraefte, die die Primaer-Engine gar nicht kennt. Da die 2D-Engine
jede scan3d-Kraft kennt, sobald eine waagrechte Umdrehung kam, erscheint die recon3d-Pose nie in der Lage. Noetig
waere eine kleine Regel in `_publish`: fuer `kind == "scan3d"` die Pose/den Zustand einer nachrangigen Engine
nehmen, wenn diese VERFOLGT meldet und die Primaer-Engine nicht (Feld `pose_src` mitgeben); die Sim-Ausrichtung
(`_align_add`) sollte dann dieselbe zusammengefuehrte Pose benutzen. Bewusst **nicht** umgesetzt: (1) recon3d ist
ohne IMU beim Gehen nicht verlaesslich genug, um die Lage zu uebersteuern, (2) parallel aendert ein anderer Agent
`fleet_server.py`.

## Aenderungen an fremden Dateien

- `fleet/engines/map2d.py` (rueckwaertskompatibel, auf Bitte des Koordinators): fuer **scan3d**-Kraefte meldet die
  2D-Engine VERFOLGT erst, wenn 3 waagrechte Umdrehungen in Folge lueckenlos kamen (Abstand <= 0,5 s) oder die
  Kraft ueber die Luecke stillstand (< 15 cm, < 4 Grad); sonst UNSICHER (Pose wird weiter gemeldet). scan2d
  unveraendert. Integrationsfall (office, Spawn 0, Seed 7, gehend, roll180): vorher VERFOLGT bei 4 m Fehler,
  jetzt 0 % VERFOLGT beim Gehen; stehend weiterhin VERFOLGT. `fleet_test.py` 27/27, `test_3d.py --fast` 8/8.
- `fleet/engines/map2d.py`, zweite Aenderung (Integrationsfall 2: stehendes 3D-Geraet verlor nach ~70 s seine Pose,
  Wiederfinde-Suche mit Drehspruengen): fleetmap zaehlt "Zeit ohne guten Abgleich" (RECOVER_AFTER 0,5 s,
  LOST_AFTER 3 s) auf der Scan-Uhr; bei roll180 liegen zwischen waagrechten Umdrehungen 3-6 s, eine einzige
  schlechte Umdrehung nach der Luecke reichte. Jetzt bekommt fleetmap fuer scan3d-Kraefte eine virtuelle Uhr, die
  je waagrechter Umdrehung hoechstens 0,1 s weiterlaeuft (Ereignis-Zeiten werden zurueckgerechnet). Testfall
  `test_stationary_two` (Stativ office 15.75/12.0/180 Grad + 5 s spaeter Trupp-1 gehend, 90 s): Lage <= 1,3 cm,
  nie verloren. Der genaue Ablauf aus dem Server liess sich offline nicht nachstellen (zeitabhaengig); der Test
  deckt den Mechanismus ab.
- `fleet/engines/__init__.py`: eine Zeile `recon3d` in `ENGINES`.
- Dashboard: `model.ceiling_z` liefert nur `recon3d` (die Engine `3d` unveraendert).

## Grenzen / offene Punkte

- **Gehen ohne IMU funktioniert nicht verlaesslich**, mit keinem Muster; das Verfahren meldet es aber meist
  ehrlich (UNSICHER/VERLOREN). Mit IMU ist tilt/pan_tilt gut, roll180 bleibt fragil.
- IMU ist nur simuliert (mittlere Drehrate/Beschleunigung je Umdrehung aus der Wahrheit + Bias + Rauschen) und
  nicht im Protokoll. Fuer echte Hardware: Feld `imu` je Scan (z.B. `[gyro_z, ax, ay]` gemittelt) und
  Schwerkraft-Kompensation; Stillstandserkennung (Zero-Velocity-Update) waere der naechste Schritt.
- Die Simulation kennt kein Nicken/Rollen des Traegers (nur Gieren + seitliches Wackeln). Ein handgehaltener oder
  am Helm getragener Sensor nickt; dann braucht es 6 Freiheitsgrade (oder IMU-Neigung) - noch nicht umgesetzt.
- Kein Schleifenschluss: Drift ueber lange Wege bleibt. Wiederfinden nach VERLOREN nur in der Naehe der
  vorhergesagten Lage (kein globales Einordnen wie fleetmap.register).
- Objekterkennung ist grob (Komponenten im 10-cm-Raster); Tische werden nur gefunden, wenn ihre Platte aus
  mehreren Richtungen getroffen wurde. Die Ergebnisse haengen stark davon ab, was in 40 s gesehen wurde.
- Die Ergebnisse ohne IMU streuen stark zwischen Seeds/Plattformen (einzelne Fehl-Einrastungen entscheiden).
  Schwellen in `test_recon3d.py` sind deshalb nur fuer die robusten Faelle (stehend, gehend mit IMU) gesetzt.
- `Virtual2D` ist nur Vergleich; `use_hint="fuse"` (2D-Posen als Messung in ICP3D) ist experimentell und nicht gemessen.
