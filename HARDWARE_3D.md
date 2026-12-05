# 3D-Modul: RPLIDAR C1 auf einer Zwei-Motor-Halterung

Ein 2D-Lidar wird von zwei Motoren geschwenkt und gekippt. Aus den Messungen und den Gelenkwinkeln
entsteht eine 3D-Punktwolke. Das 2D-Modul laeuft unveraendert weiter: der Server reicht `scan3d`-Umdrehungen
an beide Engines (`--engines 2d,3d`). Die 2D-Engine benutzt nur die Umdrehungen, bei denen die Messebene
waagrecht liegt.

| Datei | Inhalt |
|---|---|
| `fleet/motors.py` | Sweep-Muster, `MotorDriver`, `SimMotors`, `SerialMotors`, Zeilenprotokoll, Uhrabgleich |
| `firmware/mount3d/mount3d.ino` | Arduino-Firmware fuer zwei Hobby-Servos (**ungetestete Vorlage**) |
| `fleet/sources/live3d.py` | Quelle `live3d`: C1 + Motoren, Gelenkwinkel je Umdrehung (ohne numpy) |
| `fleet/engines/map3d.py` | Engine `3d`: Voxel-Punktwolke im Kartenrahmen |
| `fleet/sim/scan3d.py` | 3D-Teil der Simulation (`Sim3D`, Raycast gegen die extrudierte 2D-Welt) |
| `test_3d.py` | Tests ohne Hardware und ohne Server |

## Halterung und Koordinaten

Das Modell steht in `fleet/kinematics.py` (`two_axis`). Alle Winkel sind in Grad, alle Laengen in Metern.

```
p_koerper = R1(j1) * R2(j2) * (p_lidar + lidar_offset) + (0, 0, height)
p_welt    = Rz(theta) * p_koerper + (x, y, 0)
```

- Lidar: x rechts, y vorne, Messebene z = 0, Winkel 0 = vorne, im Uhrzeigersinn.
- Standard-Achsen `["z", "x"]`:
  - Gelenk 1 = **Schwenken** (pan) um die Hochachse, positiv = nach links.
  - Gelenk 2 = **Kippen** (tilt) um die Querachse x, positiv = "Nase hoch".
  - `j2 = 0` heisst: Messebene waagrecht.
- Kippen allein ueber 0..180 Grad deckt schon die ganze Kugel ab, weil die Kippachse immer in der
  Messebene liegt. Ein einziger Kippmotor reicht also fuer ein vollstaendiges Raumbild.
- `lidar_offset` ist das optische Zentrum relativ zum Schnittpunkt der Drehachsen, gemessen im Rahmen
  nach beiden Gelenken. `height` ist die Hoehe dieses Drehpunkts ueber dem Boden.
- Der Sender schickt die Halterung im Kopf jeder Nachricht mit (`mount`). Je Umdrehung schickt er
  `joints0` und `joints1`, die Stellung am Anfang und am Ende. Der Server interpoliert dazwischen
  linear (`Scan.joints`).

## Motorwahl (Empfehlung)

1. **Prototyp: ein Kippservo** mit Sweep `roll180`. Am besten ein 270-Grad-Servo (z. B. DS3225-270),
   dann bleibt Reserve ueber 0..180 hinaus. Ein normaler 180-Grad-Servo geht auch, wenn er die
   500..2500 µs wirklich ausfaehrt. Der C1 wiegt rund 110 g, ein MG996R reicht also.
2. **Zwei Servos** (Schwenken + Kippen) fuer die Muster `tilt` und `pan_tilt`, zum Beispiel wenn nur ein
   Ausschnitt dichter abgetastet werden soll.
3. **Spaeter fuer genaue Stellungen:** Servos mit Positionsrueckmeldung (Feetech STS3215, Dynamixel) oder
   Schrittmotoren mit TMC2209, AccelStepper und Endschalter. Nur mit Schleifring fuer das USB-Kabel des
   Lidars ist auch endloses Drehen moeglich (`spin`, Winkel werden nicht gefaltet).

Die Firmware-Vorlage ist fuer **Hobby-Servos** geschrieben, weil das am einfachsten ist. Hobby-Servos
melden ihre Stellung nicht zurueck. Die Firmware faehrt deshalb selbst eine Bahn mit Grenzen fuer
Geschwindigkeit und Beschleunigung. Diese Grenzen (`VMAX`/`AMAX`) liegen deutlich unter dem, was der
Servo kann. Gemeldet wird die befohlene Stellung. Dass der Servo etwa `LAG_MS` hinterherlaeuft, gleicht
der Host aus.

**Verkabelung.** Arduino Uno oder Nano. Servo Schwenken an Pin 9, Servo Kippen an Pin 10. Die Servos
bekommen ein **eigenes** 5-6-V-Netzteil (>= 2 A), dessen Masse mit dem Arduino verbunden wird. Der
Arduino haengt per USB am selben Laptop wie der Lidar.

**Mechanik.**
- Das optische Zentrum des C1 moeglichst auf die Kippachse legen. Dann ist `lidar_offset` klein und
  Fehler beim Messen fallen kaum ins Gewicht.
- Das USB-Kabel mit Zugentlastung und Schlaufe fuehren.
- Nur ein Kippservo: in der Firmware `J_MIN[0] = J_MAX[0] = 0` setzen.

## Zeilenprotokoll (Host ↔ Controller)

Die vollstaendige Beschreibung steht im Kopf von `fleet/motors.py`. Grundlagen:

- 115200 Baud, ASCII-Zeilen mit `\n`, hoechstens 63 Zeichen.
- Optionale Pruefsumme `*HH`: XOR aller Bytes vor dem `*`, wie bei NMEA. Der Host sendet immer mit
  Pruefsumme, die Firmware antwortet immer mit Pruefsumme. Ohne Pruefsumme geht es auch, etwa fuer den
  Handbetrieb im seriellen Monitor.

| Host → Controller | Antwort / Wirkung |
|---|---|
| `V?` | `V mount3d 1 servo <lag_ms> <j1min> <j1max> <j2min> <j2max> <v1> <v2> <a1> <a2>` |
| `R <hz>` | `OK R` - Positionsstrom an (Standard 100 Hz) / `R 0` aus |
| `M <j1> <j2>` | `OK M` - Ziel anfahren und halten (Muster `fixed`) |
| `S TILT <pan> <tmin> <tmax> <period>` | `OK S` - Kipp-Dreieck (`tilt`, `roll180` = `S TILT 0 0 180 12`) |
| `S RASTER <pmin> <pmax> <tmin> <tmax> <tperiod> <pperiod>` | `OK S` - Raster (`pan_tilt`) |
| `S SPIN <pan> <period>` | nur Schrittmotor, Servos antworten `ERR S ...` |
| `X` / `H` | `OK X` sofort halten / `OK H` Nullstellung 0/0 |
| `P?` | eine Positionszeile |

Unaufgefordert sendet der Controller zwei Arten von Zeilen:

- `P <t_ms> <j1> <j2> <I|M|S>`: Positionsstrom. `t_ms` ist `millis()`, der Zustand ist I = haelt,
  M = faehrt, S = Sweep.
- `# <text>`: Meldungen, etwa `# mount3d bereit` nach dem Reset oder `# geklemmt`.

Fehler kommen als `ERR <befehlsbuchstabe> <text>`. Ziele ausserhalb der Grenzen werden geklemmt.

**Zeitabgleich.** Der Host versieht jede `P`-Zeile mit ihrer Ankunftszeit (`time.monotonic()`). Den
Uhrversatz schaetzt er als kleinste beobachtete Differenz zwischen Ankunft und `t_ms` im 2-s-Fenster:
USB kann nur verzoegern, nie verfruehen. Der 32-Bit-Ueberlauf von `millis()` wird abgewickelt, ein Neustart
des Controllers wird erkannt.

Lidar-Umdrehungen liegen ueber `RevClock` auf derselben monotonen Uhr. Damit gilt:

- `joints0` = Stellung bei `t_end − Umlaufdauer − lidar_latency`
- `joints1` = Stellung bei `t_end − lidar_latency`

Eine Umdrehung wird erst verschickt, wenn der Motorverlauf ihr Ende abdeckt. Gewartet wird hoechstens
0,3 s. Sind keine frischen Motordaten da, wird die Umdrehung verworfen, statt mit falschen Winkeln
gesendet zu werden.

## Sweep-Muster

Alle Muster sind stueckweise linear. Damit stimmt die lineare Interpolation des Servers innerhalb einer
Umdrehung. Knicke gibt es nur an den Umkehrpunkten, dort betraegt die Abweichung hoechstens etwa
v * 0,1 s / 2.

| Muster | Bewegung | Standard | Kippgeschwindigkeit | Ganze Kugel |
|---|---|---|---|---|
| `roll180` | Kippen 0→180→0, pan fest | `--sweep-period 12` | 30 Grad/s, 3 Grad je Umdrehung | alle 6 s |
| `tilt` | Kippen `tilt_min..tilt_max`, pan fest | −45..45, 6 s | 30 Grad/s | nein (Band ±45 Grad) |
| `pan_tilt` | Kippen schnell (4 s), Schwenken langsam (40 s) | ±45 / ±90 | 45 Grad/s | nein |
| `fixed` | feste Stellung `--pan --tilt` | 0/0 | - | wie 2D |
| `spin` | Kippen endlos, 360 Grad je `--sweep-period` | 6 s | 60 Grad/s | alle 3 s |

Aufloesung bei `roll180` mit 12 s:

- Zwischen zwei Messebenen liegen 3 Grad, das sind rund 26 cm in 5 m Entfernung. Nahe der Kippachse
  (links/rechts) wird es dichter.
- Innerhalb einer Messebene liegen 0,7 Grad zwischen den Punkten, rund 6 cm in 5 m.
- Ein laengeres `--sweep-period` ergibt ein dichteres Bild, braucht aber laenger.

`SimMotors` (Simulation, `--motors sim`) und die Firmware benutzen denselben Regler (`axis_step`):

- Vorsteuerung der Geschwindigkeit plus Bremskurve `sqrt(2 a e + (a/KP)²) − a/KP`.
- An den Umkehrpunkten dient der Musterbereich als Anschlag.

## Kalibrierung

1. **Servo-Pulse** (`US0`, `US_PER_DEG` in der Firmware):
   - Im seriellen Monitor (115200 Baud, Zeilenende LF) `M 0 0`, `M 0 90` und `M 0 180` senden.
   - Die Stellung jeweils mit Winkelmesser oder Handy-Neigungsmesser nachmessen.
   - Werte anpassen. Ist die Drehrichtung falsch, `US_PER_DEG` negativ setzen.
2. **Nullstellung und Vorzeichen:**
   - `M 0 0`: Die Messebene muss waagrecht liegen (Wasserwaage auf dem C1), Lidar-vorne = Koerper-vorne.
   - `M 0 30`: Die Lidar-Vorderseite muss nach **oben** zeigen.
   - `M 30 0` (bei zwei Servos): Der Lidar muss nach **links** schwenken.
   - Kontrolle im Betrieb: Mit `--sweep fixed` (0/0) muss die 2D-Engine normal verfolgen.
3. **`lidar_offset`**: Abstand optisches Zentrum ↔ Achsschnittpunkt bei Nullstellung messen (x rechts,
   y vorne, z oben). Uebergabe mit `--lidar-offset 0,0.02,0.045`. `--mount-height` ist die Hoehe der
   Kippachse ueber dem Boden.
4. **Nachlauf (`--motor-lag`, Standard aus der Firmware 40 ms) und `--lidar-latency`:**
   - Vor einer ebenen Wand oder ueber ebenem Boden stillstehen und mit `roll180` scannen.
   - Erscheint die Flaeche doppelt, also versetzt zwischen Auf- und Abwaertsfahrt, den Nachlauf so lange
     aendern, bis beide Lagen zusammenfallen.
   - Ein Fehler von 10 ms entspricht bei 30 Grad/s nur 0,3 Grad, das sind 2,6 cm in 5 m.

## Aufruf

```bat
:: Server (Standard: Engines 2d,3d)
py -3.13 fleet_server.py

:: Sender mit Hardware: Lidar automatisch (CP210x), Controller an COM7
py -3.13 fleet_client.py live3d --name A --motors COM7 --sweep roll180 --mount-height 1.2 --server http://192.168.0.10:8765
py -3.13 fleet_client.py live3d --name A --port COM5 --motors COM7 --sweep tilt --tilt-min -30 --tilt-max 60 --sweep-period 8
py -3.13 fleet_client.py live3d --list-ports

:: ohne Hardware (Aufnahme statt Lidar, simulierte Motoren; Geometrie ist dann Unsinn, der Datenweg echt)
py -3.13 fleet_client.py live3d --name T --fake captures\scan_20261204_210651.csv --motors sim --duration 20

:: Tests
py -3.13 test_3d.py          (bzw. python3 test_3d.py unter WSL; --fast ohne Echtzeit-Tests)
```

Abhaengigkeiten auf der Sender-Seite:

- `live3d` mit Hardware braucht nur die Standardbibliothek und pyserial, kein numpy.
- `--fake` braucht numpy (fuer `rplidar_c1.ReplaySource`).
- Server, Engine und Simulation brauchen numpy.

Ergebnis abrufen:

- `GET /api/map?engine=3d` liefert die Metadaten.
- `GET /api/3d/points.bin` liefert Float32-LE-Tripel x y z in Metern im Kartenrahmen, z = Hoehe ueber dem
  Boden.

## Grenzen (bewusst vereinfacht)

**Pose kommt aus der 2D-Engine** (`scan.pose_hint`).
- Die 2D-Engine ordnet nur Umdrehungen mit waagrechter Messebene ein. Bei `roll180` sind das nur die
  Umdrehungen um 0 bzw. 180 Grad, also etwa zwei je Periode.
- Fuer saubere 3D-Bilder deshalb **stehen bleiben und scannen** (stop-and-scan).
- Alternativ dauerhaft waagrecht scannen (`fixed`), dann aber ohne 3D.
- Ohne `pose_hint` nimmt die Engine die letzte bekannte Pose, sonst (0, 0, 0). Den Zustand zeigt
  `agent_states()["state"]`: `3D`, `3D-POSE-ALT` oder `3D-OHNE-POSE`.

**Weitere Grenzen:**
- **Bewegungsverzerrung wird ignoriert.** Eine Pose gilt fuer die ganze Umdrehung (0,1 s). Bei 1 m/s
  ergibt das bis 10 cm Versatz.
- **Keine Freiraum-Loeschung.** Personen und Tueren, die sich bewegen, hinterlassen Spuren in der Wolke.
  Ausgegeben werden nur Voxel mit mindestens 2 Treffern. Die Karte bleibt bei `reset_agent` erhalten.
- **Servo-Stellungen sind geschaetzt** (befohlene Bahn plus konstanter Nachlauf). Bei Last oder schwacher
  Versorgung weicht der Servo davon ab. Abhilfe sind Feedback-Servos oder Schrittmotoren, das Protokoll
  bleibt gleich.
- **Eigene Abschattung:** Punkte im Zylinder r = 0,3 m um die eigene Hochachse unterhalb des Drehpunkts
  werden verworfen (Traeger, Stativ). Option `self_radius` der Engine.
- **Voxelkarte:** 5 cm, hoechstens 4 Mio. Voxel, ausgegeben werden hoechstens 300 000 Punkte. Optionen
  `voxel`, `min_hits`, `max_points`, `max_voxels`.

**Erweiterbarkeit der Engine:**
- `Map3DEngine.pose_for()` (eigene Posenschaetzung), `body_points()`, `add_points()` und der Haken
  `on_points()` lassen sich in Unterklassen ueberschreiben.
- `voxel_arrays(min_hits)` liefert Schwerpunkte und Trefferzahlen, zum Beispiel fuer eine
  Flaechen-/Mesh-Rekonstruktion.
