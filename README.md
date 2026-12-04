# RPLIDAR C1 – Live-Anzeige, Aufnahme, Odometrie und Karte

Python-Werkzeuge für den **Slamtec RPLIDAR C1** (2D-Lidar, 360°, ca. 5000 Messungen/s, 10 Hz).
Sie sprechen das serielle Protokoll direkt über `pyserial` an, ein SDK ist nicht nötig.

| Skript | Zweck |
|---|---|
| `rplidar_c1.py` | Treiber, Geräteinfo und Live-Anzeige mit Bewegungserkennung; spielt auch Aufnahmen ab |
| `rplidar_capture.py` | speichert **jede** Messung (auch ohne Echo) als CSV, damit Algorithmen später offline getestet werden können |
| `rplidar_odometry.py` | schätzt aus einer Aufnahme den Laufpfad des Lidars (Scan-zu-Karte-ICP) |
| `rplidar_mapview.py` | spielt eine Aufnahme im festen Raum ab: die Karte entsteht, der Pfad wird mitgezeichnet |
| `fleetmap.py` | gemeinsame Karte für mehrere Einsatzkräfte, robust gegen Hinknien, Kippen und Verdecken |
| `fleet_sim.py` | testet `fleetmap.py`, indem mehrere Aufnahmen gleichzeitig als Einsatzkräfte abgespielt werden |

![Karte mit Pfad](captures/scan_20261204_211110_map.png)

## Einrichtung

### Pakete

Ubuntu / Debian:

```bash
sudo apt install python3-serial python3-numpy python3-matplotlib python3-scipy python3-pil
```

oder mit pip: `pip install -r requirements.txt`

Für den Zugriff auf den seriellen Port muss der eigene Benutzer in der Gruppe `dialout` sein (danach neu anmelden):

```bash
sudo usermod -aG dialout $USER
```

### Unter WSL2 (Windows)

WSL sieht USB-Geräte nicht von selbst. Mit [usbipd-win](https://github.com/dorssel/usbipd-win) lässt sich der Lidar durchreichen. Der USB-UART-Chip ist ein CP2102N (`10c4:ea60`), den Treiber `cp210x` bringt der WSL-Kernel schon mit.

```powershell
winget install usbipd
usbipd list                              # BUSID des "CP2102N USB to UART Bridge Controller" ablesen
usbipd bind --busid <BUSID>              # einmalig, als Administrator
usbipd attach --wsl --busid <BUSID>      # nach jedem Neustart / Neu-Einstecken
```

Danach ist der Lidar in WSL als `/dev/ttyUSB0` verfügbar. Fenster öffnen sich über WSLg.

## Benutzung

```bash
python3 rplidar_c1.py info                    # Geräteinfo, Health, Drehfrequenz, Abstände
python3 rplidar_c1.py --max 6000              # Live-Anzeige, Reichweite 6 m
python3 rplidar_capture.py --note "Flur" --duration 60    # Aufnahme nach captures/
python3 rplidar_c1.py --replay                # neueste Aufnahme in der Live-Anzeige abspielen
python3 rplidar_odometry.py                   # Pfad der neuesten Aufnahme berechnen (+ CSV, PNG)
python3 rplidar_mapview.py                    # Karte + Pfad als Animation (Leertaste = Pause, r = neu)
python3 rplidar_mapview.py captures/scan_X.csv --save     # dasselbe als GIF + Endbild
```

Alle Skripte haben `--help`.

## Live-Anzeige und Karte

Die Anzeige trägt die Messungen in eine Karte aus 5-cm-Zellen ein:

- Punkte, die nicht mehr getroffen werden, **verblassen in 5 s auf 20 %**, verschwinden aber nie durch Zeitablauf.
- Gelöscht wird ein Punkt **nur**, wenn spätere Strahlen in seiner Richtung ein Echo deutlich **dahinter** liefern (3 Umdrehungen in Folge). Verdeckung (Echo davor) oder fehlendes Echo lassen ihn stehen.
- **Grün:** stationär (neue und alte Messungen bestätigen sich; oder lange belegt und gerade nur verdeckt)
- **Blau:** Bewegung / neu (ganz neu oder kurz belegte Spur)
- **Rot:** verschwunden (ein lange belegter Ort wurde nachweislich durchschaut)

`rplidar_c1.py` geht von einem stillstehenden Lidar aus. Für bewegte Aufnahmen setzt `rplidar_mapview.py` die mit `rplidar_odometry.py` geschätzten Posen ein.

## Odometrie

`rplidar_odometry.py` schätzt je Umdrehung die Pose (x, y, Drehung):

1. Nahbereich unter 0,5 m verwerfen (Körper der Person, die den Lidar trägt), Bewegungsverzerrung innerhalb der Umdrehung korrigieren (Deskew mit der zuletzt geschätzten Geschwindigkeit), auf 5 cm ausdünnen
2. ICP Punkt-zu-Linie gegen eine lokale Karte aus den letzten 30 Schlüssel-Scans, Startwert aus konstanter Geschwindigkeit, Huber-Gewichte gegen Ausreißer (z. B. Menschen)
3. nach 25 cm oder 10° Bewegung wird der Scan Schlüssel-Scan

Ergebnisse der beiden Beispielaufnahmen:

| Aufnahme | Szenario | Ergebnis |
|---|---|---|
| `scan_20261204_210651` | Lidar steht auf dem Tisch, eine Person läuft herum | Pfad bleibt innerhalb von 2 cm um den Start (Gegenprobe) |
| `scan_20261204_211110` | Lidar wird durch den Raum getragen | 19,3 m in 23 s, 96–99 % der Punkte zugeordnet, Restfehler ca. 1,7 cm |

![Odometrie](captures/scan_20261204_211110_odometry.png)

Einschränkungen: Es gibt keinen Schleifenschluss, Drift über längere Wege wird also nicht korrigiert. Es wird nur in der Ebene geschätzt; Kippen oder Höhenänderung des Lidars sind nicht vorgesehen.

### Rundgang durch ein Gebäude

`scan_20261204_222842`: 5 Minuten durch ein Erdgeschoss, Start und Ende an derselben markierten Stelle.
179 m Weg, Start und Ende liegen in der Schätzung 2,1 m auseinander (ca. 1,2 % Drift, ohne Schleifenschluss).
Gegen Ende wurde der Lidar auf den Boden gelegt; die tiefere Messebene ist ein Teil dieser Abweichung.

![Rundgang](captures/scan_20261204_222842_odometry.png)

## Gemeinsame Karte für mehrere Einsatzkräfte

`fleetmap.py` baut aus den Scans mehrerer Lidars eine gemeinsame 2D-Karte:

- **Pro Einsatzkraft** läuft eine lokale Odometrie (kurzfristig genau). Zusätzlich wird jeder Scan gegen die gemeinsame Karte ausgerichtet und korrigiert die Drift.
- **Einordnung neuer Kräfte** ohne bekannten Startpunkt: Grob-zu-fein-Suche der lokalen Teilkarte in der gemeinsamen Karte (Wahrscheinlichkeitsfeld über Richtung × Verschiebung, dann ICP). Akzeptiert wird nur ein eindeutiger Treffer.
- **Wahrscheinlichkeitskarte (Log-Odds):** Eine Wand braucht mindestens 2 Treffer, eine bestätigte Wand wird erst nach etwa 6 Durchsichten gelöscht.
- **Torwächter:** Nur Scans, die gut zur Karte passen, nicht unplausibel springen und denen 3 gute Scans vorausgingen, werden eingetragen. Schlechte Scans (Hinknien, Kippen, Verdecken) laufen nur mit Vorhersage weiter.
- **Wiederfinden:** Nach 0,5 s ohne passenden Scan Suche im Umkreis der letzten sicheren Position, nach 3 s komplette Neu-Einordnung.
- **Andere Einsatzkräfte** werden aus den Scans ausmaskiert.

`fleet_sim.py` spielt drei Einsatzkräfte gleichzeitig ab (A: Laufaufnahme mit simuliertem Hinknien bei 5–7 s, B: zweite Hälfte derselben Aufnahme, 7 m entfernt gestartet, C: Aufnahme vom Tisch) und vergleicht mit und ohne Schutzmechanismen:

| | mit Schutz | ohne Schutz |
|---|---|---|
| Karte nach dem Hinknien (gegen Lauf ohne Hinknien) | ca. 10–20 Geister-/verlorene Wand-Zellen von ca. 3100 | ca. 1300 Geister- und 750 verlorene Wand-Zellen |
| A nach dem Hinknien | 0,1 s danach wiedergefunden, danach ca. 2 cm Fehler | Pfad läuft mehrere Meter weg |
| B (7 m entfernt eingestiegen) | ca. 2 cm Fehler gegen Referenz | ebenso |

![Gemeinsame Karte](captures/fleet_sim.png)

Rechenzeit: ca. 25–40 ms pro Scan auf einem Laptop. Bisher läuft alles in einem Prozess, ohne Netzwerk.

## Datenformat der Aufnahmen

`captures/scan_YYYYMMDD_HHMMSS.csv`, eine Zeile pro Messung:

| Spalte | Bedeutung |
|---|---|
| `t` | Unix-Zeit in s, Ankunftszeit am Rechner (siehe Hinweis zur Zeit unten) |
| `rev` | Umdrehungsnummer (0 = angebrochene Umdrehung vor dem ersten Startsignal) |
| `angle_deg` | Winkel 0–360°, 0 = Vorderseite des Lidars, im Uhrzeigersinn |
| `dist_mm` | Distanz in mm, **0 = kein Echo** |
| `quality` | Signalqualität 0–63 |
| `start` | 1 = erste Messung einer neuen Umdrehung (der C1 setzt sie bei ca. 356–359°) |

Dazu gibt es eine `.json` mit Metadaten (Gerät, Firmware, Start/Ende, Notiz, Zähler).
Die Seriennummer des Geräts wurde in den veröffentlichten Dateien entfernt.
Große Aufnahmen liegen gepackt als `.csv.gz` vor; alle Skripte lesen beide Formate.

**Hinweis zur Zeit:** Unter WSL läuft die Uhr ungenau (gemessen: monotone Uhr 3,4 % zu langsam gegenüber Windows) und wird ruckartig nachgestellt, teils um mehrere Sekunden. Messungen gehen dabei nicht verloren (der Winkel läuft über jede scheinbare Pause nahtlos weiter). `load_capture` berechnet die Zeit deshalb standardmäßig aus der laufenden Messnummer neu, da der Lidar in gleichmäßigem Takt misst; die Originalzeiten bleiben als `t_raw` erhalten (`load_capture(path, retime=False)` für die Rohwerte).

Laden in Python:

```python
from rplidar_capture import load_capture, iter_revolutions
data = load_capture("captures/scan_20261204_211110.csv")    # dict mit numpy-Arrays je Spalte
for rev, t, angle, dist, quality in iter_revolutions(data):  # with_no_echo=True: inkl. dist == 0
    ...
```

Abgeleitete Dateien je Aufnahme: `_trajectory.csv` (geschätzter Pfad), `_odometry.png`, `_map.png`, `_map.gif`.
