# Simulation

Arbeiten ohne Lidar: Der Sender (`fleet_client.py`) bekommt mit der Quelle `sim` eine simulierte
Einsatzkraft, die durch eine simulierte Welt laeuft und Lidar-Umdrehungen liefert, die zum echten
RPLIDAR C1 passen. Der Server merkt davon nur `"source": "sim", "sim": true, "world": ...` und die
wahre Pose je Scan (`truth`) - die Karten-Engine arbeitet wie mit echten Daten.

```
py -3.13 fleet_server.py
py -3.13 fleet_client.py sim --name A                          # Buero, Autopilot
py -3.13 fleet_client.py sim --name B --spawn 1                # zweite Kraft, gleicher Eingang
py -3.13 fleet_client.py sim --name C --world house --control manual
py -3.13 fleet_client.py sim --name D --world warehouse --spawn 12,3.5,90 --seed 7
py -3.13 fleet_client.py sim --name E --3d                     # Lidar auf simulierter Zwei-Motor-Halterung
```

| Option | Bedeutung |
|---|---|
| `--world NAME/PFAD` | Welt aus `worlds/` (`office`, `house`, `warehouse`, `capture`) oder Pfad, auch `captures/*_floorplan.json` |
| `--control auto\|manual` | Autopilot oder Tastatur (Standard `auto`; Tab schaltet jederzeit um) |
| `--spawn I` / `--spawn x,y,theta` | Startpose: Index in den Starts der Welt oder Koordinaten (m, Grad; 0 = Blick nach +y) |
| `--seed N` | reproduzierbarer Lauf (Weg des Autopiloten, Rauschen) |
| `--speed F` | Zeitraffer (Standard 1). Nur fuer Tests: der Server setzt die Uhr der Sitzung einmal fest |
| `--duration S` | nach S Sekunden Simulationszeit beenden |
| `--noise-scale F`, `--drop-scale F` | Distanzrauschen / Anteil ohne Echo skalieren (0 = ideal) |
| `--body-deg G` | Sektor hinter dem Lidar, den der eigene Koerper verdeckt (Standard 65, 0 = aus) |
| `--3d` (+ `--sweep`, `--tilt-min`, ...) | `kind = scan3d`, Messgeometrie aus `fleet/sim/scan3d.py` |

**Starts 0 und 1 jeder Welt liegen am selben Eingang.** Eine neue Kraft wird von der Karten-Engine nur
eingeordnet, wenn ihr Umfeld schon kartiert ist - wie im Einsatz: der zweite Trupp kommt durch dieselbe
Tuer. Startet eine Kraft in unkartiertem Gebiet, wartet sie, bis jemand die Gegend kartiert hat
(Achtung, siehe Grenzen: in flurartigen Bereichen kann sie dabei auch falsch eingeordnet werden).

## Modi und Tasten

**AUTO** - der Autopilot laeuft selbststaendig: Belegungsraster aus der Welt (0,1 m, Abstand zu
Hindernissen), zufaellige erreichbare Ziele, bevorzugt Bereiche, die er noch nicht gesehen hat
(damit die Karte waechst), A*-Pfad mit Kosten nahe an Waenden (laeuft in Flur- und Tuermitte),
Abkuerzen per Sichtlinie, Verfolgung mit Vorausschaupunkt, langsamer in Engstellen und Kurven.
Am Ziel: kurze Pause, manchmal Umsehen (Drehen nach links/rechts). Tempo 1,0-1,4 m/s.

**MANUELL** - Steuerung im Terminal, ohne Enter, ohne Echo:

| Taste | Wirkung |
|---|---|
| `W` / `S` (Pfeil hoch/runter) | vorwaerts / rueckwaerts |
| `A` / `D` (Pfeil links/rechts) | drehen, je Druck 15 Grad; halten = weiterdrehen |
| `Q` / `E` | seitwaerts links / rechts |
| Leertaste | sofort stehen |
| Grossbuchstabe (Shift) | 1,6x schneller bzw. groesserer Drehschritt |
| `+` / `-` | Grundtempo 0,4 ... 2,0 m/s (Standard 1,2) |
| Tab | Autopilot <-> manuell (eine Bewegungstaste im Autopilot uebernimmt die Steuerung) |
| `H` | Hilfe |
| `X` (oder Strg+C) | Beenden |

Steuerkonzept: Ein Terminal meldet nur Tastendruecke (beim Halten wiederholt, nach ~0,3-0,5 s
Anfangsverzoegerung), kein Loslassen. Deshalb gilt **Taste = Sollwert mit Haltezeit**: `W` setzt die
Sollgeschwindigkeit und haelt sie 0,6 s; die Tastenwiederholung beim Gedrueckthalten frischt das laufend
auf (die Anfangsverzoegerung wird ueberbrueckt, kein Stottern). Nach dem Loslassen klingt der Sollwert ab
und die Kraft rollt mit begrenzter Verzoegerung aus. Drehen ist schrittweise (Zielwinkel), damit ein
einzelner Druck genau dosiert ist; beim Halten laeuft der Zielwinkel hoechstens 25 Grad voraus, die
Drehung stoppt also kurz nach dem Loslassen. Waende bremsen, man gleitet an ihnen entlang.

Die Tastaturabfrage gibt nichts aus; die Statuszeile des Senders (`\r`, einmal je Sekunde) zeigt
Modus, wahre Position und kurze Meldungen. Windows: `msvcrt` (Konsole, auch Windows Terminal).
Linux/macOS/WSL: `termios` cbreak-Modus, der Terminalzustand wird beim Beenden wiederhergestellt
(auch nach Strg+C). Ohne Terminal (stdin umgeleitet) laeuft nur der Autopilot.

## Was simuliert wird

Je Umdrehung (`fleet/sim/simulator.py`): Winkel nach C1-Modell -> Zeit je Punkt (genau so, wie der
Server sie aus dem Winkel rechnet) -> wahre Sensorpose je Punkt aus der Bewegungshistorie (interpoliert,
also echte Bewegungsverzerrung, die der Server ueber die Zeit je Punkt korrigiert) -> Raycast auf
Sensorhoehe (1,2 m) + andere Kraefte als Kreise r = 0,25 m -> Messmodell -> Punkte ohne Echo weg ->
`Revolution(..., truth = wahre Pose bei t_end)`.

Messmodell `C1Model` (`fleet/sim/lidar.py`), kalibriert an `captures/scan_20261204_211110.csv`
(Laufaufnahme) und `scan_20261204_210651.csv` (Tisch):

| Groesse | echt | Modell |
|---|---|---|
| Punkte je Umdrehung | 505 +- 22 (Kern 500-520) | 5100 Messungen/s x Umlauf, ~505 |
| Umlauf | 99 ms (253 U. in 25,07 s), ~1 % Schwankung | 99 ms, AR(1) Std 1,5 ms; 1 % Umdrehungen mit Uebertragungsluecke |
| Winkelschritt / Start | Median 0,703 Grad, 1/64-Grad-Raster; erste Messung bei 355,9-359,4 Grad | gleich, Schritt-Streuung 0,02 Grad |
| ohne Echo | 18-21 %, gehaeuft (Folgen Mittel 1,6-2,3) | 19-21 %: Grundrate, Ferne > 7 m, flacher Einfall < 17 Grad, Reflektivitaet je Wand, korreliert entlang der Messreihenfolge |
| Distanzrauschen | 1-3 mm (bis 5 m), ~12 mm bei 12-16 m, seltene Ausreisser | 2 mm + 0,6 mm/m, 1,5 % Ausreisser (25 mm), Mischpixel an Kanten, 0,25-mm-Raster |
| Reichweite | Echo bis 15 m | 0,05-12 m (Datenblatt) |
| Koerper der Person | 19 % der Punkte 0,22-0,45 m in ~75-Grad-Sektor | Sektor hinter dem Lidar, `--body-deg` |

Bewegung (`fleet/sim/motion.py`): Fussgaenger, Beschleunigung 1,2 m/s², Bremsen 2,5 m/s², Drehrate
hoechstens 120 Grad/s, Kreis r = 0,25 m gegen Hindernisse unter 1,9 m Hoehe (Tische ja, Tuerstuerze
nein). Der Sensor wackelt beim Gehen: Oberkoerper-Gieren +-2,5 Grad mit der Schrittfrequenz, 2 cm
seitlich, dazu Zittern der Hand; `truth` ist die Pose des Sensors (mit Wackeln).

## Welten

| Name | Inhalt |
|---|---|
| `office` | Buerogeschoss 25 x 15 m: langer Flur mit Lobby-Nische, Eingangshalle, 11 Raeume mit 0,9-m-Tueren, Kueche, abgeschraegte Ecke; Tische 0,75 m, Schraenke/Regale 1,8-2,0 m, Stellwand 1,5 m, Unterzuege, Tuerstuerze 2,0 m |
| `house` | Wohnung 12 x 9 m: Flur, Wohnzimmer mit Erker und Ecksofa, offene Kueche (Oberschraenke, Dunstabzug), Schlaf-, Bad (Glas-Duschwand), Arbeitszimmer, Deckenbalken |
| `warehouse` | Lagerhalle 32 x 20 m, 6 m hoch: Hochregale mit Rahmen und unterschiedlich beladenen/leeren Faechern, Rampen-Nischen, Ladezone, Buero-Container, Stuetzen, Dachbinder |
| `capture` | Waende aus der echten Aufnahme `scan_20261204_222842` (Grundriss mit Luecken, schwierig: viel offene Flaeche) |

Die Welten sind bewusst unsymmetrisch (unterschiedliche Raumbreiten, Tuerlagen, Moebel), sonst kann
sich die Karten-Engine nicht eindeutig einordnen. Ein Regalgang aus glatten Waenden reicht der Engine
nicht zur Laengsorientierung - deshalb haben die Regale Faecher mit unterschiedlicher Beladung.

### Eigene Welt anlegen

`worlds/<name>.json`, Laengen in m, Winkel in Grad (vollstaendige Beschreibung im Kopf von
`fleet/sim/world.py`):

```jsonc
{
  "name": "keller",
  "wall_height": 2.4,          // Decke; Boden z = 0
  "sensor_z": 1.2,             // Hoehe des waagrechten Lidars (Standard 1.2)
  "wall_thickness": 0.15,      // Waende als Quader (0 = Linien)
  "walls": [[0,0, 10,0], [10,0, 10,6], [10,6, 0,6], [0,6, 0,0],
            [4,0, 4,2.1], [4,3.0, 4,6]],          // Tuerluecke 2.1..3.0 bei x=4
  "doors": [[4,2.1, 4,3.0]],   // Tuersturz ueber der Luecke (door_height .. wall_height)
  "door_height": 2.0,
  "boxes":    [[2, 5.5, 1.6, 0.6], {"p": [7, 3, 1.2, 0.8, 30], "z": [0, 0.75], "name": "Tisch"}],
  "polygons": [{"p": [[8,5], [9.5,5], [9.5,5.8]], "z": [0, 1.8]}],
  "circles":  [[6, 1, 0.2]],   // Saeule (raumhoch)
  "lines":    [{"p": [1,3, 3,3], "z": [0, 2.0]}],  // duenne Kante, z.B. Glas
  "spawns":   [[1, 1, 0], [1.5, 1.2, 10]]          // x, y, theta (0 = Blick nach +y, + = links)
}
```

- Element ohne `"z"` = raumhoch. Was nicht bis zur Decke reicht, bekommt eine Deckflaeche
  (`World.tops`, fuer 3D); haengende Teile (z0 > 0) auch eine Unterseite.
- Der waagrechte Lidar sieht nur, was die Sensorhoehe schneidet: ein Tisch (0..0,75 m) ist fuer ihn
  unsichtbar, blockiert aber das Gehen. Fuer die 2D-Einordnung braucht eine Welt genug hohe Struktur.
- `"floorplan": "captures/..._floorplan.json"` uebernimmt Waende einer Aufnahme; eine solche Datei
  kann auch direkt als `--world` geladen werden.
- Pruefen: `python3 -c "from fleet.sim.world import load_world; print(load_world('keller'))"` und
  `python3 test_sim.py --only fleetmap --world keller`.

## Tests

```
python3 test_sim.py            # ~40 s: Raycast, Welten, C1-Statistik, Autopilot, Tasten, Quelle, Karten-Test office
python3 test_sim.py --all      # Karten-Test auch in house und warehouse
py -3.13 test_sim.py
```

Der Karten-Test fuettert simulierte Scans zweier Kraefte (A ab 0 s, B ab 12 s am selben Eingang, 60 s)
direkt in `fleetmap.FleetMap` und misst den Posenfehler gegen die Wahrheit nach starrer Ausrichtung
(Kabsch auf A). Grafik: `captures/sim_test.png`.

## Grenzen

- Jeder Client simuliert nur sich selbst. Andere Kraefte erscheinen im eigenen Scan nur ueber
  `others_truth` der Server-Antwort (Kreise r = 0,25 m, 1 s gueltig, nur im 2D-Modus) und blockieren
  dort auch das Gehen. Ohne Server-Unterstuetzung sieht man die anderen nicht.
- Die Welt ist 2D mit Hoehenbereichen (senkrecht extrudierte Segmente + waagrechte Deckel), keine
  Treppen/Ebenen, kein Boden-/Deckenkontakt im 2D-Modus (gekippter Lidar: nur mit `--3d`).
- Kein Hinknien/Kippen, keine Glas-Durchsicht, keine Spiegelungen, keine bewegten Gegenstaende.
- `--speed` ungleich 1 nur fuer Tests: die Senderuhr laeuft dann schneller als die des Servers.
- Die Karten-Engine kann eine Kraft, die in **unkartiertem** Gebiet startet, falsch einordnen, wenn ihre
  Teilkarte flurartig ist (beobachtet: B im Buero-Flur, 15 m daneben und 90 Grad verdreht, mit 79 %
  Uebereinstimmung als "eindeutig" akzeptiert) - unbekanntes Gebiet zaehlt bei der Bewertung neutral.
- Beobachtet in Sim-Laeufen (Buero, 12 Seeds): 10/12 erfuellen Median < 15 cm fuer beide Kraefte
  (typisch 2-4 cm). Seed 5: A betritt einen unbekannten Raum, der bekannte Flur liegt hinter ihr im
  Koerperschatten -> zu wenig Punkte auf bekannten Waenden -> UNSICHER -> die Umkreissuche ordnet 3,6 m
  falsch ein (ohne Koerperschatten `--body-deg 0` laeuft derselbe Seed sauber, 2 cm). Seed 9: B mit
  ~17 cm festem Versatz nach der Einordnung. Beides sind Befunde fuer die Karten-Engine, nicht fuer die Sim.
