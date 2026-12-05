# Handkippen: 3D-Bild mit dem echten C1 ohne Motor

Der RPLIDAR C1 liegt auf einem Brett, das mit einem Scharnier an der Tischkante befestigt ist. Man
kippt das Brett **von Hand** langsam zwischen 0 und 180 Grad hin und her. Es gibt keinen Motor und
keinen Zusatzsensor: Der Sender schaetzt den Kippwinkel jeder Umdrehung **aus den Scandaten selbst**
und schickt ganz normale `scan3d`-Umdrehungen an den Server. Server, Engines und Dashboard bleiben
unveraendert.

| Datei | Inhalt |
|---|---|
| `fleet/handtilt/estimator.py` | Schaetzer `HandTiltEstimator` (nur numpy, ohne Hardware testbar) |
| `fleet/handtilt/sim.py` | simulierte Hand (`HandMotion`) und Lidar am Scharnier (`HandSim`) |
| `fleet/sources/hand3d.py` | Quelle `hand3d`: echter C1, `--fake` Aufnahme oder `--sim` |
| `test_hand3d.py` | Tests gegen die Sim-Wahrheit, Echtdaten, Empfindlichkeit, Server |

`hand3d` braucht **numpy** (die Quelle `live` nicht): `py -3.13 -m pip install numpy pyserial`.

**Zwei Ablaeufe:**

- **A: Brett mit Scharnier, waagrechter Start.** Das ist der Standard (`--start horizontal`) und der
  zuverlaessige Weg. Er ist unten beschrieben.
- **B: freihaendig mit senkrechtem Start** (`--start vertical`, experimentell). Beschrieben ist er im
  Abschnitt *Ablauf B*.

**Ohne festen Drehpunkt reicht reines Freihandhalten nicht zuverlaessig**, siehe *Erster Echtversuch*.
Der Winkel kommt nur aus den Abstaenden waagrechter Flaechen. Jede Hoehenaenderung der Hand sieht deshalb
aus wie ein anderer Winkel.

## Bauanleitung

```
          Seitenansicht bei 0 Grad (Brett liegt auf dem Tisch)

     Raum                     | Tisch
                  Scharnier   |
     <- hinten     o==========[C1]=============   Brett    -> vorne (Lidar-Nase, 0 Grad)
                  ^           |________________________________ Tischplatte
                  Tischkante  |
                              |
```

1. **Brett:** Sperrholz oder Multiplex, etwa 30 x 15 cm, 10 bis 15 mm dick. Es muss steif sein, damit es sich
   beim Kippen nicht verwindet.
2. **Scharnier:** ein moeglichst spielfreies Scharnier, zum Beispiel ein Stueck Klavierband oder zwei
   Moebelscharniere. Es kommt an die schmale Seite des Bretts und wird an die Tischkante geschraubt oder mit
   Schraubzwingen festgeklemmt. Bei 0 Grad liegt das Brett flach auf dem Tisch. Bei 180 Grad haengt es
   kopfueber vor der Tischkante im Raum. Weiter als bis 180 Grad wird nicht gekippt.
3. **Lidar ausrichten:**
   - Die **0-Grad-Richtung (Nase) des C1 zeigt zur Tischmitte**, also weg von der Kante. Das Scharnier liegt
     hinter dem Lidar. Nur so hebt "Nase hoch" das freie Ende des Bretts an. Beim umgekehrten Einbau wuerde
     das Brett in den Tisch kippen.
   - So prueft man die 0-Grad-Richtung: einen Gegenstand direkt vor die vermutete Nase stellen und
     `py -3.13 rplidar_c1.py info` aufrufen. Unter "Abstand nach vorne" muss dann sein Abstand stehen.
   - Die Kippachse muss **parallel zur Lidar-x-Achse** liegen, also quer zur Nase. Den C1 deshalb gerade zur
     Brettkante ausrichten und mit dem Winkel nachpruefen. Ein schief eingebauter Lidar verschmiert die
     Punktwolke.
   - Das optische Zentrum (Mitte des Drehkopfs) gehoert moeglichst nahe an die Scharnierlinie. Den C1 also
     dicht an die Brettkante setzen.
4. **Achsversatz messen:** `--lidar-offset x,y,z` ist die Lage des optischen Zentrums relativ zur
   Scharnierachse bei waagrechtem Brett, in Metern.
   - x: nach rechts, normalerweise 0.
   - y: nach vorne, also Abstand von der Scharnierlinie zur Mitte des Drehkopfs, zum Beispiel 0.03.
   - z: nach oben, also Brettdicke plus Hoehe der Messebene ueber dem Brett, beim C1 etwa 2,5 bis 3 cm.
     Zusammen zum Beispiel 0.045.
   - Beispiel: `--lidar-offset 0,0.03,0.045`.
   - Den Versatz **unbedingt messen und angeben** (auf etwa 5 mm). In der Simulation steigt der
     95-%-Winkelfehler sonst von 0,7 auf rund 6 Grad, wenn 4 cm Versatz fehlen.
5. **Kabel:** Das USB-Kabel nach hinten oder zur Seite fuehren, mit einer Schlaufe zum Laptop.
   - Es darf beim Kippen weder spannen noch in die Messebene haengen.
   - Den Laptop **nicht vor den Lidar** auf den Tisch stellen. Sonst steht er im Raummodell und verdeckt die
     Sicht. Besser neben den Tisch oder tiefer stellen.
6. **Hoehe messen:** mit dem Massband vom Boden bis zur Mitte des Scharnierstifts messen und als
   `--mount-height` angeben. Das sollte auf etwa 2 cm genau sein.
   - Ist der Wert zu gross, korrigiert der Schaetzer ihn zuverlaessig (getestet bis +5 cm).
   - Ist er zu klein, merkt er es nur bis etwa -3 cm. Im Zweifel also lieber etwas zu hoch messen.

## Ablauf

1. Server starten (wie immer):

   ```
   py -3.13 fleet_server.py --engines 2d,3d
   ```

2. Sender am Laptop mit dem C1 starten:

   ```
   py -3.13 fleet_client.py hand3d --name H --mount-height 0.78 --lidar-offset 0,0.03,0.045 --server http://192.168.0.10:8765
   ```

   - `--port COM5`, falls der Port nicht eindeutig ist (`py -3.13 fleet_client.py hand3d --list-ports`).
   - `--ceiling 2.60`, falls die Deckenhoehe bekannt ist. Sonst wird sie geschaetzt.
   - `--fix-height`, wenn `--mount-height` sicher auf etwa 5 mm stimmt. Dann wird nicht nachkorrigiert.
   - `--table`, wenn das Scharnier genau wie oben an der Tischkante sitzt und die Lidar-Nase zur Tischmitte
     zeigt. Dann kommen Tischplatte und Tischvorderkante mit ins Modell. Bei jedem anderen Aufbau stoert
     das: Beim ersten Echtversuch kippte die Schaetzung damit auf 180 Grad. Deshalb ist es nicht Standard.

3. **Startphase:**
   - Die ersten 2 s laeuft der Motor des C1 hoch (`--warmup`).
   - Danach das Brett **2,5 s waagrecht und still liegen lassen** (`--start-time`). Die Statuszeile zeigt
     `Startphase: still halten 1.3s`.
   - Bewegt sich etwas, beginnt die Startphase neu. Personen, die durch den Raum laufen, stoeren nicht.
   - Aus diesen Umdrehungen entsteht der Grundriss auf Sensorhoehe. Ueber sie ordnet die 2D-Engine die Kraft
     auch auf der Karte ein (Zustand VERFOLGT).
4. **Kippen:**
   - Langsam 0 → 180 → 0 Grad hin und her, insgesamt etwa 30 bis 60 s.
   - Eine Halbbewegung sollte mindestens 2 bis 3 s dauern, das sind hoechstens etwa 90 Grad/s. Kurze Pausen
     und ungleichmaessiges Tempo sind kein Problem.
   - Die **erste Bewegung ueber 90 Grad dient der Eichung:** Dort misst der Schaetzer die Drehpunkthoehe und die
     Decke. Erst danach sendet er Umdrehungen.
5. Am Ende Strg+C druecken. Der Lidar steht beim Handkippen still, deshalb bleibt die Pose aus der Startphase
   fuer die ganze 3D-Wolke gueltig.

### Statuszeile

```
H: gesendet 229, ... | VERFOLGT (...) | 114.3G  -45G/s Q98 erfasst 0-175 Decke 2.60
```

| Teil | Bedeutung |
|---|---|
| `114.3G -45G/s` | geschaetzter Kippwinkel und Kipptempo |
| `LANGSAMER KIPPEN` | Das Tempo liegt ueber 100 Grad/s. Bis etwa 150 Grad/s geht es noch, wird aber ungenauer. |
| `Q98` | Anteil der Punkte, die zum Raummodell passen (in %) |
| `unsicher:...` | Diese Umdrehung wurde **nicht** gesendet. Gruende siehe unten. |
| `wartet(90G)` | Um 90 Grad sehen phi und 180 - phi fast gleich aus. Der Sender haelt diese Umdrehungen kurz zurueck und schickt sie, sobald die Seite klar ist. |
| `erfasst 0-95,120-180` | Winkelbereiche, die schon gesendet wurden. Luecken einfach noch einmal ueberstreichen. |
| `Decke? >90G kippen` / `Hoehe?` | Die Eichung fehlt noch: einmal deutlich ueber 90 Grad kippen. |
| `Decke 2.60`, `Hoehe 0.80 (angeg. 0.78)` | geschaetzte Deckenhoehe bzw. korrigierte Drehpunkthoehe |
| `SIM Fehler med 0.2 max 1.8G` | nur bei `--sim`: Fehler gegen die Wahrheit |

Gruende fuer `unsicher:...`:

| Grund | Bedeutung |
|---|---|
| `mehrdeutig` | Ein zweiter Winkel passt fast genauso gut. Das ist bei 0 und 180 Grad normal: Dort sieht man nur Waende. Die Startphase deckt diese Lage aber schon ab. |
| `Modell` | Zu wenige Punkte passen zum Raummodell, z.B. weil die Hand vor dem Lidar ist. |
| `Sprung?` | Ein anderer Winkel passt deutlich besser. Die Verfolgung prueft das und springt dann dorthin. |

## Aufnahme fuer die Offline-Auswertung

Waehrend des Kippens nimmt man statt des Senders roh auf. Die Abfolge ist dieselbe: 2 s Hochlauf, 2,5 s
still, dann kippen.

```
py -3.13 rplidar_capture.py --duration 60 --note "Handkippen Buero, Hoehe 0.78, Versatz 0,0.03,0.045"
```

Danach laesst sich die Aufnahme beliebig oft auswerten:

```
py -3.13 fleet_client.py hand3d --name H --fake captures/scan_JJJJMMTT_hhmmss.csv --mount-height 0.78 --lidar-offset 0,0.03,0.045
```

`--fake` spielt die Aufnahme in Echtzeit ab, an den laufenden Server. Ohne Server und schneller geht es direkt
in Python:

```python
from fleet.handtilt.estimator import capture_revolutions, run_offline
est, res = run_offline(capture_revolutions("captures/scan_....csv"), mount_height=0.78, lidar_offset=(0, 0.03, 0.045))
print(est.status_text()); print([(round(r["phi"], 1), r["send"]) for r in res if r["phase"] == "kippen"][:50])
```

## Ablauf B: freihaendig, senkrechter Start (experimentell)

**Idee:** Man haelt den Lidar zuerst mit der Messebene senkrecht.
- In der Startphase sieht man Boden und Decke als zwei parallele Geraden. Daraus folgen direkt:
  - die Lage der Kippachse, parallel zu den Geraden. Der Nutzer muss also nicht wissen, wo beim C1
    0 Grad liegt.
  - die Bodenseite
  - die Haltehoehe h (Abstand zum Boden)
  - die Raumhoehe H (h plus Abstand zur Decke)
- Danach verfolgt der Schaetzer phi ueber Boden und Decke, stetig vom bekannten Startwinkel -90 Grad aus.
  Sind beide zu sehen, fuehrt er h mit, denn freihaendig aendert sich die Hoehe.
- Um die Waagrechte sind Boden und Decke ausser Sicht. Diese Umdrehungen werden zeitlich zwischen den
  sicheren Nachbarn interpoliert, wenn die Luecke kuerzer als 6 s ist. Sonst werden sie verworfen.

**So geht's:**
1. Ueber **freiem Fussboden** stehen, also nicht ueber einem Tisch oder Bett. Der Lidar sollte etwa in
   **Hueft- bis Bauchhoehe (~1 m)** sein, deutlich unter der halben Raumhoehe. Dann ist der Boden klar die
   naehere Linie.
2. Den Lidar so halten, dass die Messebene **senkrecht** steht und eine Seite des Drehkopfs genau nach unten
   zeigt. Welche Seite, ist egal; im Zweifel `--down front|back`. **5 s ganz still halten.** Die
   Statuszeile meldet `Start: Boden 1.02 m bei Lidar-Winkel 182, Decke 2.55 m`.
3. Dann **langsam** (10 bis 15 s) bis waagrecht kippen, gerne weiter bis senkrecht nach oben, und wieder
   zurueck. Das am besten 2 bis 3 Mal. Die Hoehe moeglichst halten: Ellbogen am Koerper, nicht in die Knie
   gehen. Am Ende kurz still.
4. Insgesamt **60 s aufnehmen**. Die erste Aufnahme endete nach 20 s mitten in der ersten Kippbewegung.

**Befehle auf dem Raspberry Pi** (im Projektordner, numpy und pyserial installiert):

```
# 1) Rohaufnahme (immer zuerst - laesst sich spaeter beliebig oft neu auswerten)
python3 rplidar_capture.py --duration 60 --note "Handkippen senkrecht, Huefthoehe, freier Boden"

# 2) live an den Server (Laptop 192.168.137.1)
python3 fleet_client.py hand3d --name H --start vertical --start-time 4 --server http://192.168.137.1:8765

# 3) Aufnahme nachtraeglich an den Server schicken (Echtzeit)
python3 fleet_client.py hand3d --name H --start vertical --start-time 4 --fake captures/scan_JJJJMMTT_hhmmss.csv --server http://192.168.137.1:8765
```

Der Server laeuft auf dem Laptop wie gewohnt:

```
py -3.13 fleet_server.py --engines 2d,3d
```

Weitere Optionen:
- `--mount-height 1.0`: grobe Haltehoehe. Damit waehlt der Schaetzer die Bodenlinie auch dann richtig,
  wenn Boden und Decke fast gleich weit weg sind.
- `--axis-deg`: dreht die Winkel vorab, falls man die Achse selbst festlegen will.

**Was (noch) nicht gut geht:** Zahlen aus `test_hand3d.py`, Teil (f), siehe unten.
- Die Startphase findet Achse, Bodenseite, h und H in der Simulation zuverlaessig.
- Die Verfolgung danach ist in leeren Raeumen gut (Median 0,1 bis 0,4 Grad).
- In moeblierten Raeumen gibt es dagegen Abschnitte mit voellig falschen Winkeln: Tisch-, Bett- und
  Sofaflaechen werden fuer den Boden gehalten.
- Hoehenaenderungen der Hand von wenigen Zentimetern verschlimmern das.
- Fuer verlaessliche 3D-Bilder bleibt Ablauf A (fester Drehpunkt) die Empfehlung.

## Erster Echtversuch (captures/hand/scan_20261205_122053.csv)

Rahmen: freihaendig, etwa 20 bis 30 cm ueber einer Tischplatte, waagrechter Start, 20 s.

**Was in den Daten steckt** (`test_hand3d.py`, Teil c2, Grafik `captures/hand3d_real.png`):
- Die Startphase ist sauber (Raum bis 7 m).
- Die Kippachse liegt richtig (Lidar-x), und die 0-Grad-Seite ging hoch.
- Ab etwa 3,5 s erscheinen zwei waagrechte Flaechen als Linien parallel zur Achse:
  - hinten nah die **Tischplatte**, Abstand 0,7 → 0,27 m
  - vorne fern die **Decke**, Abstand 11 → 2,75 m
- Ihr Abstandsverhaeltnis bleibt ab 9 s konstant bei 10,5 ± 0,4. Es sind also wirklich zwei waagrechte
  Ebenen.
- Gekippt wurde **einmal langsam hoch** bis zum Ende der Aufnahme. Das Zurueckkippen fehlt, weil die
  Aufnahme nach 20 s endete.

**Ergebnis:**

| Einstellung | gesendet | erklaert | phi bei 10 / 14 / 17 s |
|---|---|---|---|
| Standard (h 0,78 m: Boden statt Tisch) | 0/151 | 0,34 | – |
| h 0,15 m fest | 87/151 | 0,58 | 16 / 33 / verloren |
| h 0,20 m fest | 72/151 | 0,59 | 19 / 39 / 59 Grad |
| h 0,25 m fest | 73/151 | 0,57 | 24 / 53 / 60 Grad |
| h 0,30 m fest | 52/151 | 0,55 | 30 / 68 / verloren |

**Warum das nicht reicht:**
- Mit der Tischplatte als "Boden" entsteht ein glatter, plausibler Verlauf.
- Seine **Skala haengt aber an der unbekannten Hoehe ueber dem Tisch**: Es gilt sin(phi) = Abstand Tisch /
  Linienabstand. Bei 15 cm endet die Aufnahme bei etwa 35 Grad, bei 25 cm bei etwa 60 Grad.
- Die Daten selbst unterscheiden das kaum, der erklaerte Anteil liegt ueberall bei 0,55 bis 0,59.
- Ohne Scharnier wandert ausserdem die Hoehe der Hand mit.

**Fuer den naechsten Versuch** ist ein fester Drehpunkt am besten (Ablauf A). Sonst Ablauf B:
- ueber freiem Boden
- in Hueft- bis Bauchhoehe
- senkrechter Start
- Hoehe halten
- 60 s Aufnahme

## Simulation

```
py -3.13 fleet_client.py hand3d --name H --sim office --duration 60                 # Welt aus worlds/
py -3.13 fleet_client.py hand3d --name H --sim house --seed 4 --sim-speed 150        # zu schnell kippen
py -3.13 fleet_client.py hand3d --name H --sim office --sim-height 0.83              # Hoehe 5 cm falsch angegeben
```

Die simulierte Hand ist bewusst ungleichmaessig:
- Grundtempo 20 bis 90 Grad/s, Schwankung ±30 %, weiche Anfahrt und Bremsung
- Pausen an den Enden und zwischendurch
- Umkehr an zufaelligen Stellen (meist nahe 0 bzw. 150 bis 181 Grad)
- Zittern ±0,5 Grad mit 4 bis 9 Hz
- Wackeln ±1 Grad um die beiden anderen Achsen

Tisch und kippende Person sind als Hindernisse eingebaut. Die wahren Gelenkwinkel bekommt der Schaetzer
**nicht**. Sie dienen nur dem Vergleich in der Statuszeile und in `test_hand3d.py`.

## Verfahren (kurz)

1. **Raummodell:**
   - Die Startphase liefert den Querschnitt auf Sensorhoehe. Daraus wird ein abgeschnittenes Distanzfeld mit
     1-cm-Raster.
   - Modell = diese Waende senkrecht extrudiert + Boden (z = 0) + Decke (z = H).
2. **Kosten je Umdrehung:** Jeder Punkt hat einen Restfehler `r = min(|z|, |z - H|, Abstand zur Wand)`.
   Die Kosten sind das Mittel von `r² / (r² + s²)` (Geman-McClure).
3. **Suche:**
   - Grobsuche ueber 0 bis 182 Grad mit dem vorhergesagten Tempo, zum Vergleich auch mit gespiegeltem Tempo
     und Stillstand.
   - Ausgewaehlt wird im Fenster um die Vorhersage aus den letzten Umdrehungen.
   - Danach ein feines Gitter (phi, omega) und eine robuste Gauss-Newton-Anpassung von phi, omega und zwei
     kleinen Wackelwinkeln um die anderen Achsen.
   - Das Wackeln um die Hochachse wird als Gelenk 1 (pan) mitgeschickt. Das Wackeln um die Querachse laesst
     sich mit der Halterung `["z","x"]` nicht darstellen.
4. **Gelenke:** joints0/joints1 = `phi ∓ omega·T/2`. Der Server interpoliert linear.
5. **Qualitaet:**
   - Gemessen werden: Anteil erklaerter Punkte, Eindeutigkeit (Abstand zum zweitbesten Minimum ausserhalb
     ±8 Grad) und die Unsicherheit von phi aus der Gauss-Newton-Normalengleichung.
   - Unsichere Umdrehungen werden nicht gesendet.
   - Ist ein anderes Minimum zweimal in Folge deutlich besser, und zwar dort, wo seine eigene Bewegung es
     hinfuehrt, springt die Verfolgung um.
6. **Um 90 Grad (±12):**
   - Hier ist nur `|phi - 90|` beobachtbar. Die Umdrehungen werden zurueckgehalten.
   - Ein Durchgang zeigt sich als spitzes "V" bis nahe 90, eine Umkehr als flaches Minimum.
   - Die Zahl der Durchgaenge muss zur Ein- und Austrittsseite passen, sonst wird verworfen.
   - Naeher als 5 Grad an 90 wird nie gesendet.
7. **Hoehen:**
   - Nahe 90 Grad haengt die Hoehe der Boden- und Deckenpunkte kaum vom Winkel ab. Dort werden die
     Drehpunkthoehe h (Boden muss bei z = 0 liegen) und die Decke H gelernt.
   - h wird intern mit +3 cm begonnen und nach unten korrigiert. Ist h zu klein, laesst sich der Fehler
     grundsaetzlich nicht erkennen (der Winkel gleicht ihn aus).
   - Die korrigierte Hoehe geht ueber das `mount`-Feld der folgenden Nachrichten an den Server.

## Grenzen und erwartete Genauigkeit

Zahlen aus `test_hand3d.py`: Simulation mit C1-Messmodell, Zittern und Wackeln, Tisch und Person. Die
vollstaendige Tabelle steht im Testlauf.

**Ablauf A** (Scharnier, waagrechter Start, Zittern ±0,5 Grad, Wackeln ±1 Grad um beide Nebenachsen):

| Fall | gesendet | Winkelfehler Median / 95 % / max (Grad) |
|---|---|---|
| 12 Stellen in `office`/`house`, zusammen 3360 Umdrehungen | 51-86 % | 0,22 / 1,4 / 15 (99 %: 3,4) |
| beste Stelle / schlechteste Stelle | | 0,10 / 0,70 bzw. 0,56 / 7,5 |
| ohne Zittern/Wackeln (Bestwert) | 79 % | 0,11 / 0,44 / 0,9 |
| Hoehe +5 cm / -5 cm falsch angegeben (wird korrigiert) | 79 % | 0,22 / 0,6 bzw. 0,22 / 0,75 |
| Achsversatz 4 cm **nicht** angegeben | 80 % | 0,92 / 6,5 / 10 |
| Achsversatz angegeben | 79 % | 0,23 / 0,73 / 2,0 |
| zu schnell (100-150 Grad/s) | 65-68 % | 0,25 / 0,8 / 15 |
| Halle 24 x 18 m, Decke 6 m | 69 % | 0,19 / 1,4 / 3,6 |
| Halle, Decke 14 m (ausser Reichweite) | 39 % | 0,10 / 2,3 / 2,9 (nur 0-70 Grad) |
| Flur 1,8 m breit (laengs/quer) | 0 % | - (zu symmetrisch: nichts gesendet) |
| Decke bekannt (`--ceiling`) | 79 % | 0,17 / 0,55 / 1,8 |

Fehler ueber 20 Grad (Spiegel-Verwechslung phi/180-phi): keine. Punktwolke Ende-zu-Ende (Map3DEngine, 5-cm-
Voxel): Abstand zur wahren Flaeche Median 0,4 cm, 90 % 1,3 cm, 99 % 2,7 cm (mit den wahren Winkeln 0,5 / 1,7 /
4,3 cm - der Schaetzer gleicht sogar einen Teil des Wackelns aus). Rechenzeit ~15 ms je Umdrehung.

**Ablauf B** (senkrechter Freihand-Start, Bediener hinter dem Lidar, 0-Grad-Richtung zufaellig): Startphase
(Achse, h, H) in 14 von 16 Laeufen richtig (falsch nur mit Hoehenwandern waehrend des Starts); Winkelfehler
Median meist 0,1-0,3 Grad, aber 95 % in 11 von 16 Laeufen ueber 30 Grad (gut nur in 3 Laeufen: 95 % < 1 Grad) (Moebelflaechen als Boden,
Hoehenwandern) - **experimentell**.

- **0 und 180 Grad:** Bei waagrechter Messebene sieht man Boden und Decke nicht. Der Winkel haengt dann nur
  quadratisch an den Waenden, deshalb werden diese Umdrehungen meist nicht gesendet. Die Startphase deckt die
  waagrechte Lage ab.
- **Um 90 Grad:**
  - Bei ±5 Grad wird nichts gesendet.
  - Haelt die Hand dicht neben 90 Grad an und kehrt dort um, kann die Seite falsch zugeordnet werden. In
    seltenen Faellen entstehen so Fehler bis etwa 10 Grad.
- **Symmetrische Raeume:** In Fluren quer zur Kippachse entscheidet nur die Vorhersage zwischen phi und
  180 - phi. Die Punktwolke ist dort fuer beide Loesungen fast gleich.
- **Wackeln in den anderen Achsen:**
  - Das Wackeln um die Querachse wird geschaetzt, aber nicht gesendet.
  - Ein Scharnier mit Spiel kostet deshalb direkt Genauigkeit in der Wolke: 1 Grad bei 3 m sind rund 5 cm.
- **Raummodell:** Es kommt nur aus dem Querschnitt auf Sensorhoehe.
  - Was dort steht (Stuhllehnen, Laptop), ist im Modell bis zur Decke verlaengert.
  - Was nur darueber oder darunter steht, ist nicht im Modell. Beides kostet nur erklaerte Punkte, keine
    falschen Winkel.
  - Moebel wie die in `office`/`house` sind abgedeckt.
- **Zu schnelles Kippen:** Bis 150 Grad/s funktioniert es noch, wird aber seltener sicher.
- **Flure:** Sehr schmale, symmetrische Flure liefern nichts. Die Spiegel-Loesungen sind dort gleich gut, und
  es wird bewusst nichts gesendet.
- **Echte Hardware:**
  - Die waagrechten Echtaufnahmen ergeben ~0 Grad und keine erfundene Kippung.
  - Die erste echte Kipp-Aufnahme (freihaendig, ueber einem Tisch) laesst sich nur mit geratener Hoehe
    auswerten, siehe *Erster Echtversuch*.
