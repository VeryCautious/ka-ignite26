# RPLIDAR C1 – gemeinsame Live-Karte für mehrere Einsatzkräfte

Python-Werkzeuge für den **Slamtec RPLIDAR C1** (2D-Lidar, 360°, ca. 5000 Messungen/s, 10 Hz).
Mehrere Laptops mit je einem Lidar schicken ihre Scans an einen Server. Der baut daraus eine
gemeinsame Karte, verfolgt jede Einsatzkraft darin und zeigt alles live im Browser.
Das serielle Protokoll wird direkt über `pyserial` angesprochen, ein SDK ist nicht nötig.

![Dashboard](captures/dashboard_sim.png)

## Schnellstart: mit eigenem Lidar live verbinden

Auf dem Laptop mit dem Lidar (Windows):

1. **Treiber** für den USB-Chip des Lidars installieren: „CP210x Universal Windows Driver" von Silicon Labs
   (entpacken, Rechtsklick auf `silabser.inf` → Installieren). Der Lidar erscheint danach als COM-Port.
2. **Python 3** und `pyserial` installieren: `pip install pyserial`. Mehr braucht der Sender nicht.
3. Dieses Repo holen (`git clone` oder als ZIP). Für den Sender reichen `fleet_client.py`, `rplidar_c1.py` und der Ordner `fleet/`.
4. Ins **selbe Netz** wie der Server gehen (am besten ein Handy- oder Windows-Hotspot, Veranstaltungs-WLANs
   trennen die Geräte oft voneinander).
5. Sender starten, mit eigenem Namen und der Adresse des Servers:

   ```powershell
   python fleet_client.py live --name Bob --server http://<server-ip>:8765
   ```

   Der COM-Port wird automatisch gefunden (`--list-ports` zeigt die Kandidaten, `--port COM5` gibt ihn vor).
   Die Statuszeile zeigt gesendete Umdrehungen und, sobald eingeordnet, die eigene Position in der Karte.

Auf dem Server-Laptop (`pip install pyserial numpy scipy`):

```powershell
python fleet_server.py          # lauscht auf Port 8765; Firewall-Abfrage für private Netze erlauben
```

Dashboard: `http://<server-ip>:8765/` im Browser. Die Server-IP zeigt `ipconfig`.
Unter Linux und macOS geht dasselbe mit `python3`; dort heißt der Port `/dev/ttyUSB0` bzw. `/dev/tty.usbserial-…`.

Ohne Lidar ausprobieren (Aufnahmen aus `captures/` als Einsatzkräfte abspielen):

```powershell
python fleet_client.py replay captures\scan_20261204_211110.csv --name Alice
python fleet_client.py replay captures\scan_20261204_211110.csv --name Bob --start 11.5
```

Ohne Lidar und ohne Aufnahme: simulierte Einsatzkräfte in einem simulierten Gebäude (siehe [SIM.md](SIM.md)):

```powershell
python fleet_client.py sim --name S1 --world office                    # läuft selbst (Autopilot)
python fleet_client.py sim --name S2 --world office --control manual   # mit W/A/S/D steuern
python fleet_client.py sim --name S3 --world office --3d --control manual   # simulierte Kipp-Halterung
```

Mit Kipp-Halterung (`--3d`) die Kraft vorerst stehen lassen: Im Gehen verliert die Lokalisierung beim
ständigen Kippen noch ihre Position. Daran wird gearbeitet.

Protokoll, Zustandsformat, Netzwerk-Hinweise und Dashboard-Bedienung stehen in [SERVER.md](SERVER.md).

## Module

Sender und Server sind aus austauschbaren Modulen aufgebaut: eine neue Datenquelle oder Karten-Engine ist
eine neue Datei plus ein Eintrag in der Registry, `fleet_client.py` und `fleet_server.py` bleiben unverändert.
Aufbau, Schnittstellen und Koordinaten: [ARCHITECTURE.md](ARCHITECTURE.md).

| Bereich | Aufruf | Doku |
|---|---|---|
| Quellen des Senders | `fleet_client.py live` (Lidar), `replay` (Aufnahme), `sim` (Simulation), `live3d` (Lidar auf Zwei-Motor-Halterung) | [ARCHITECTURE.md](ARCHITECTURE.md) |
| Karten-Engines des Servers | `fleet_server.py --engines 2d,3d` (Standard) | [SERVER.md](SERVER.md) |
| Simulation | Welten `office`, `house`, `warehouse`, `capture`; Lidar-Modell an echten C1-Aufnahmen kalibriert | [SIM.md](SIM.md) |
| 3D | Lidar auf Zwei-Motor-Halterung (Schwenken/Kippen), Voxel-Punktwolke, Arduino-Vorlage, Motorprotokoll | [HARDWARE_3D.md](HARDWARE_3D.md) |
| Lidar von Hand kippen | `fleet_client.py hand3d` – Kippwinkel aus den Scans selbst geschätzt (am besten mit festem Drehpunkt) | [HAND3D.md](HAND3D.md) |
| 3D-Modell | Engine `recon3d` (`--engines 2d,3d,recon3d`): 3D-Lokalisierung, Freiraum, Flächen/Türen, OBJ/PLY-Export; Empfehlungen zur Halterung | [RECON3D.md](RECON3D.md) |
| Funk | `--mic` am Sender (Sprechtaste F oder `--vox`), Funksprüche im Dashboard, Offline-Transkription (empfohlen `--transcriber whisper`) | [COMMS.md](COMMS.md) |
| Raspberry Pi als Sender | `sudo bash tools/pi_setup.sh` richtet Pakete, Repo und Python-Umgebung ein | `tools/pi_setup.sh` |
| Minecraft | `mc_bridge.py live/replay/sim` baut die Karte live als Blöcke in eine Minecraft-Welt (RCON): Wände, Boden, Durchgänge, Figuren der Einsatzkräfte | [MINECRAFT.md](MINECRAFT.md) |

Das Dashboard schaltet zwischen **2D-Lage** und **3D-Raum** um (in 3D mit der 2D-Lage halbtransparent darunter),
kennzeichnet simulierte Kräfte unübersehbar und zeigt in der Simulation auf Wunsch die wahre Position.

![3D-Raum](captures/demo_3d.png)

Stand der Tests: Server, Sender und Dashboard sind mit abgespielten Aufnahmen geprüft (`fleet_test.py`,
27 Prüfungen), dazu `test_sim.py`, `test_3d.py` und `test_comms.py` ohne Hardware, und mit einem echten, stillstehenden Lidar unter Windows (101 Umdrehungen in 12 s, keine
verloren). Ein Lauf mit mehreren echten Lidars auf mehreren Laptops steht noch aus.

## Übersicht

| Skript | Zweck |
|---|---|
| `rplidar_c1.py` | Treiber, Geräteinfo und Live-Anzeige mit Bewegungserkennung; spielt auch Aufnahmen ab |
| `rplidar_capture.py` | speichert **jede** Messung (auch ohne Echo) als CSV, damit Algorithmen später offline getestet werden können |
| `rplidar_odometry.py` | schätzt aus einer Aufnahme den Laufpfad des Lidars (Scan-zu-Karte-ICP) |
| `rplidar_mapview.py` | spielt eine Aufnahme im festen Raum ab: die Karte entsteht, der Pfad wird mitgezeichnet |
| `fleetmap.py` | gemeinsame Karte für mehrere Einsatzkräfte, robust gegen Hinknien, Kippen und Verdecken |
| `floorplan.py` | erkennt Wände, kurze Kanten und Durchgänge in der Karte; Grundriss als PNG, SVG und JSON |
| `fleet_sim.py` | testet `fleetmap.py`, indem mehrere Aufnahmen gleichzeitig als Einsatzkräfte abgespielt werden |
| `fleet_server.py` | Server: nimmt Scans per HTTP an, führt die gemeinsame Karte, liefert Zustand und Karte |
| `fleet_client.py` | Sender je Laptop: live vom Lidar oder Wiedergabe einer Aufnahme |
| `dashboard.html` | Live-Dashboard im Browser (wird vom Server ausgeliefert) |
| `fleet/` | austauschbare Module: Quellen, Engines, Protokoll, Kinematik, Simulation, Funk (siehe [ARCHITECTURE.md](ARCHITECTURE.md)) |
| `fleet_engine.py`, `fleet_test.py` | Kompatibilitäts-Hülle (alte Engine-Schnittstelle); Ende-zu-Ende-Test des Servers |
| `test_sim.py`, `test_3d.py`, `test_comms.py`, `test_hand3d.py`, `test_recon3d.py` | Tests für Simulation, 3D-Modul, Funk, Handkippen und 3D-Rekonstruktion (ohne Hardware) |
| `dashboard_mock.py` | Entwicklungsserver mit Beispieldaten für das Dashboard |
| `mc_bridge.py`, `fleet/minecraft/`, `test_minecraft.py` | Minecraft-Brücke: Karte live als Blöcke in einer Minecraft-Welt, Test ohne Minecraft (siehe [MINECRAFT.md](MINECRAFT.md)) |
| `worlds/`, `tools/gen_worlds.py` | simulierte Gebäude (JSON) und ihr Generator |
| `tools/pi_setup.sh` | Raspberry Pi als Sender einrichten (Lidar + Mikrofon) |
| `firmware/mount3d/` | Arduino-Vorlage für die Zwei-Motor-Halterung (ungetestet) |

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

### Unter Windows

Den CP210x-Treiber von Silicon Labs installieren (siehe Schnellstart), dann erscheint der Lidar als COM-Port.
Alle Skripte finden den Port selbst; `--port COM5` gibt ihn vor. Sind mehrere Python-Versionen installiert,
die mit numpy und scipy über den Launcher wählen, z. B. `py -3.13 rplidar_c1.py info`.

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
python3 floorplan.py captures/scan_X.csv --align --snap   # Grundriss mit Wänden (PNG, SVG, JSON)
python3 fleet_sim.py                          # Simulation mit drei Einsatzkräften
python3 fleet_test.py                         # Ende-zu-Ende-Test des Servers (ca. 40 s)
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
- **Einordnung neuer Kräfte** ohne bekannten Startpunkt: Die lokale Teilkarte wird in der gemeinsamen Karte gesucht. Je Drehwinkel bewertet eine FFT-Korrelation mit dem Wahrscheinlichkeitsfeld der Karte alle Verschiebungen auf einmal, die besten Kandidaten verfeinert ICP. Akzeptiert wird nur ein eindeutiger Treffer. Auf der Gebäudekarte dauert das ca. 0,2 s.
- **Wahrscheinlichkeitskarte (Log-Odds):** Eine Wand braucht mindestens 2 Treffer, eine bestätigte Wand wird erst nach etwa 6 Durchsichten gelöscht. Jede Zelle merkt sich die mittlere Lage ihrer Treffer, Wände liegen dadurch als dünne Linien vor statt als 5-cm-Treppen.
- **Odometrie als schwache Vorgabe:** Beim Ausrichten zählt die Vorhersage als schwache Messung. Wo die Karte nichts festlegt (längs eines glatten Flurs), gleitet die Position dadurch nicht.
- **Torwächter:** Nur Scans, die gut zur Karte passen, nicht unplausibel springen und denen 3 gute Scans vorausgingen, werden eingetragen. Bewertet wird, was die Karte erklären kann: Punkte in unbekanntem Gebiet zählen neutral (Erkunden neuer Räume), Punkte in als frei beobachtetem Raum sprechen gegen den Scan (Hinknien, Kippen). Gemessen: Hinknien höchstens 0,41, Erkunden mindestens 0,65, Schwelle 0,5.
- **Lücken im Datenstrom:** Fallen Scans aus (Netz, Auslastung), wachsen Fangbereich und Tore mit der Länge der Lücke. Im Test mit 3 s Ausfall alle 5 s bleiben beide Einsatzkräfte verfolgt (ca. 2 cm mittlerer Fehler).
- **Wiederfinden:** Nach 0,5 s ohne passenden Scan Suche im Umkreis der letzten sicheren Position, nach 3 s komplette Neu-Einordnung.
- **Andere Einsatzkräfte** werden aus den Scans ausmaskiert.

`fleet_sim.py` spielt drei Einsatzkräfte gleichzeitig ab (A: Laufaufnahme mit simuliertem Hinknien bei 5–7 s, B: zweite Hälfte derselben Aufnahme, 7 m entfernt gestartet, C: Aufnahme vom Tisch) und vergleicht mit und ohne Schutzmechanismen:

| | mit Schutz | ohne Schutz |
|---|---|---|
| Karte nach dem Hinknien (gegen Lauf ohne Hinknien) | 3 Geister- und 11 verlorene Wand-Zellen von 2985 | ca. 1400 Geister- und 670 verlorene Wand-Zellen |
| A nach dem Hinknien | 0,1 s danach wiedergefunden, mittlerer Fehler 1,6 cm | Pfad läuft mehrere Meter weg |
| B (7 m entfernt eingestiegen) | nach 0,8 s eingeordnet, mittlerer Fehler 1,8 cm | ebenso |

![Gemeinsame Karte](captures/fleet_sim.png)

Rechenzeit: ca. 17 ms pro Scan auf einem Laptop, in einem Rechenstrang. Bei zwei Einsatzkräften sind das
ca. 25 % Auslastung. Die Karte ist auf 100 × 100 m um den Startpunkt der ersten Einsatzkraft begrenzt.

## Grundriss: Wände erkennen

`floorplan.py` sucht in der Karte gerade Linienstücke (Hough-Abstimmung, geführt von der lokalen
Ausrichtung der Punkte), fügt Stücke auf derselben Geraden zusammen und trennt so Wände von Einrichtung:

- **Wand:** gerades Stück ab 1,2 m
- **Kurze Kante:** Wandstummel, Pfeiler, Schrankseiten
- **Durchgang:** Lücke zwischen zwei Wandstücken auf derselben Geraden, die als frei beobachtet wurde
- **Einrichtung / Sonstiges:** alles Übrige

„Wand" heißt dabei nur „langes gerades Stück": Ein 2 m langer Schrank lässt sich so nicht von einer Wand
unterscheiden. Die Wände werden in `rplidar_c1.py`, `rplidar_mapview.py`, `fleet_sim.py` und im Dashboard
eingezeichnet. `--align` dreht den Grundriss an die Hauptachsen des Gebäudes, `--snap` richtet Wände exakt daran aus.

Gebäude-Rundgang: 45 Wände mit 121 m Länge, alle an den zwei Hauptachsen ausgerichtet, ein Durchgang.

![Grundriss](captures/scan_20261204_222842_floorplan.png)

Wirkung der Kartenverbesserungen auf demselben Rundgang (vorher = Zellmitten, ohne Vorgabe, altes Tor):

| | vorher | nachher |
|---|---|---|
| Wandschärfe (Streuung der Kartenpunkte um ihre Wandlinie) | 2,9 cm | 2,0 cm |
| früh erkannte Wände, die am Ende am selben Ort liegen | 91 % | 98 % |
| Verschiebung dieser Wände (95 %) | 3,9 cm | 2,1 cm |
| Positionssprünge über 25 cm | 2 | 0 |

Der Abstand zwischen Start und Ende des Rundgangs bleibt bei ca. 0,9 m; einen Schleifenschluss gibt es nicht.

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
