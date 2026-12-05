# Minecraft-Brücke: die Lidar-Karte live als Minecraft-Welt

`mc_bridge.py` baut die Karte des Fleet-Servers laufend als Blöcke in eine Minecraft-Welt (Java Edition).
Wer mit dem Lidar durch ein Gebäude geht, sieht es in Minecraft entstehen: Wände wachsen raumhoch aus dem
Boden, abgesuchter Boden wird gepflastert, jede Einsatzkraft läuft als leuchtende Figur mit Namensschild
durch die Karte und zieht eine farbige Spur.

```
Lidar -> fleet_client.py -> fleet_server.py --HTTP--> mc_bridge.py --RCON--> Minecraft-Server
```

![Bildschirmfoto aus Minecraft](captures/minecraft_screenshot.png)

Bildschirmfoto aus Minecraft 26.3: der Erdgeschoss-Rundgang `captures/scan_20261204_222842.csv`, live über RCON
gebaut. Weiß = Wände, braun = Hindernisse, blau = zurückgelegter Weg, unten rechts die Figur der Einsatzkraft.

![Vorschau](captures/minecraft_vorschau.png)

Das zweite Bild ist eine eigene Schrägansicht der gesetzten Blöcke (`--fake --preview`, dieselbe Aufnahme ohne
Minecraft), kein Bildschirmfoto. Zeitraffer davon: `captures/minecraft_zeitraffer.gif`.

## Schnellstart

1. **Minecraft-Server vorbereiten** (Java Edition, vanilla genügt). In `server.properties`:

   ```properties
   enable-rcon=true
   rcon.port=25575
   rcon.password=<passwort>
   level-type=minecraft\:flat        # flache Welt: der Bau steht auf Höhe -60 (Standard von --origin)
   pause-when-empty-seconds=-1       # sonst lädt der Server ohne Spieler keine Chunks
   ```

   Server neu starten. Ab Minecraft 26 ist die Whitelist eingeschaltet (`white-list=true`): Spieler mit
   `whitelist add <name>` freigeben.

2. **Prüfen, ob der Server alle Befehle annimmt** (setzt einen Block am Ursprung und entfernt ihn wieder):

   ```powershell
   py -3.13 mc_bridge.py selftest --rcon <server-ip>:25575 --password <passwort>
   ```

3. **Starten** - alles in einem (Fleet-Server, Sender und Brücke):

   ```powershell
   # Laptop mit Lidar: live
   py -3.13 mc_bridge.py live --name Alice --rcon <server-ip> --password <passwort> --day

   # ohne Lidar: Aufnahme abspielen (Erdgeschoss-Rundgang, 5 min, hier 4-fach)
   py -3.13 mc_bridge.py replay captures\scan_20261204_222842.csv --names Alice --speed 4 --rcon <server-ip> --password <passwort> --day

   # ohne Lidar und ohne Aufnahme: simulierte Einsatzkräfte
   py -3.13 mc_bridge.py sim --world office --agents 2 --rcon <server-ip> --password <passwort> --day
   ```

   In Minecraft beitreten und über den Bau fliegen (Kreativmodus) oder `/tp @s 0 -40 12` (braucht Operator-Rechte).
   Das Dashboard im Browser läuft daneben weiter (`http://<laptop-ip>:8765/`), weitere Sender können sich wie
   in [SERVER.md](SERVER.md) dazuschalten.

An einen schon laufenden Fleet-Server hängen:

```powershell
py -3.13 mc_bridge.py run --server http://127.0.0.1:8765 --rcon <server-ip> --password <passwort>
```

Aufräumen: `py -3.13 mc_bridge.py clear --rcon ... --password ...` nimmt den Bau wieder heraus.
Das Passwort geht auch über die Umgebungsvariable `MC_RCON_PASSWORD` oder `--password-file`.

Ohne Minecraft ausprobieren (eingebauter Nachbau des RCON-Servers, Schrägbild als PNG, Zeitraffer als GIF):

```powershell
py -3.13 mc_bridge.py replay captures\scan_20261204_211110.csv --fake --preview vorschau.png --gif zeitraffer.gif
```

## Was gebaut wird

| Karte | in Minecraft | Block (änderbar mit `--blocks`) |
|---|---|---|
| abgesuchter, freier Boden | Bodenschicht | `floor` = smooth_stone |
| Wand oder kurze gerade Kante (aus `floorplan`) | raumhoch (`--wall-height`, 2,5 m) | `wall` = white_concrete |
| belegt, aber keine Strecke (Möbel, Personen) | halbhoch (`--obstacle-height`, 1 m) | `obstacle` = spruce_planks |
| Durchgang | farbige Schwelle, frei bis 2 m, Sturz darüber | `door` = lime_concrete, `lintel` = dark_oak_planks |
| Weg einer Einsatzkraft | Boden in ihrer Farbe | `trail0`..`trail5` |
| 3D-Punkte (Engine `3d`, Kipp-Halterung/Handkippen) | ein Block je getroffener Zelle, nach Höhe gefärbt | `vox0`..`vox7` |
| Einsatzkraft | Figur (`--marker`, Standard Dorfbewohner) mit Namen, leuchtendem Umriss in Teamfarbe, auf 1,75 m skaliert, dreht sich mit | |
| Kartenwerte | Bossbar: abgesuchte Fläche, Wandlänge, Durchgänge, wer online ist | |
| Ereignisse und Funksprüche (Transkript) | Chat | |

Maßstab: `--scale` Blöcke je Meter. Standard 4 (ein Block = 25 cm) zeigt Türen und Möbel; die Spielfigur ist
dann klein gegenüber dem Gebäude. Mit `/attribute @s minecraft:scale base set 4` wird sie maßstäblich.
`--scale 2` ergibt ein Haus in gewohnter Minecraft-Größe, `--scale 10` ist fein (viele Blöcke).

`--mode auto` (Standard) zieht die 2D-Karte hoch und setzt 3D-Punkte dazu; `2d` ignoriert 3D, `3d` baut nur Boden
und 3D-Punkte. Mit 3D-Daten entsteht auch die Decke - `--max-height 2.2` schneidet sie für den Blick von oben ab.

## Wie es funktioniert

- **Koordinaten:** Karte x = Osten = Minecraft +x, Karte y = Norden = Minecraft -z (nichts gespiegelt),
  Höhe = y. `--origin X Y Z` legt den Kartenursprung, Y ist die Bodenschicht des Baus.
- **Ausrichtung** (`--align auto`): sobald 6 m Wand erkannt sind, wird der Bau einmal an der Hauptrichtung der
  Wände ausgerichtet - die Wände laufen dann gerade im Blockraster statt als Treppe.
- **Nur Unterschiede:** die Brücke hält ein Soll- und ein Ist-Volumen. Je Schritt (5 Hz) fasst sie alle
  geänderten Zellen zu wenigen Quadern zusammen und schickt je Quader einen `fill`-Befehl, nah an den
  Einsatzkräften zuerst. Eine gerade Wand ist ein Befehl.
- **Ruhige Wände:** die Wand-Erkennung läuft je Kartenversion neu und wackelt um Zentimeter. WO gebaut wird,
  bestimmt deshalb das (stabile) Belegungsraster, die erkannte Strecke nur, DASS dort eine Wand steht; eine
  gebaute Wandzelle bleibt, solange das Raster dort belegt ist.
- **Chunks:** der Baubereich wird per `forceload` geladen (und beim Beenden wieder freigegeben).
- **Aufräumen:** der bebaute Quader steht in `.mc_bridge_state.json`. Ein Neustart entfernt den alten Bau
  zuerst (der Kartenrahmen ist nach jedem Neustart des Fleet-Servers ein anderer); `--keep` lässt ihn stehen.
  Der Bau steht AUF dem Boden: in einer flachen Welt wird nichts Vorhandenes zerstört. In einer normalen
  Welt mit Gelände räumt `--carve` den Bereich frei - das zerstört, was dort steht.

Module: `fleet/minecraft/` (`rcon.py`, `blocks.py`, `builder.py`, `bridge.py`, `fakeserver.py`, `preview.py`).

## Stand der Prüfung

- **Echter Server:** Minecraft 26.3 (vanilla, flache Welt, lokal). `selftest` bestanden; Aufnahme
  `scan_20261204_211110.csv` gebaut und zurückgelesen: 400 von 400 Stichproben-Blöcken und 200 von 200
  Luft-Zellen stimmen, eine Figur, Bossbar sichtbar. RCON brauchte dabei 0,2-0,4 ms je Befehl.
  Danach der ganze Erdgeschoss-Rundgang (5 min, Tempo 2) mit einem Spieler online: 70 271 Blöcke in 8 455
  `fill`-Befehlen, kein Befehl abgelehnt, 591 m² (Bildschirmfoto oben). Gesetzt wurde dabei gut dreimal so viel,
  wie am Ende steht (~22 500 Blöcke): Wände werden unterwegs noch öfter umgebaut, als nötig wäre.
- **Ohne Minecraft:** `python3 test_minecraft.py` (58 Prüfungen, ~20 s) gegen den Nachbau in
  `fleet/minecraft/fakeserver.py`: RCON, Quader-Differenz, Bau aus einem künstlichen Raum, Brücke gegen einen
  Fleet-Server-Ersatz, Ende-zu-Ende mit abgespielter Aufnahme.
- **Nicht geprüft:** ältere Minecraft-Versionen, Paper/Spigot/Fabric, ein Server im Netz (nur lokal), Bedrock
  (hat kein RCON - geht nicht), `live` mit echtem Lidar, Funk-Transkripte im Chat, der 3D-Weg am echten Server
  (nur im Nachbau mit simulierter Kipp-Halterung).

## Erfahrungen mit dem echten Server

- **Nur eine RCON-Verbindung.** Der Server sammelt Antworten in einem gemeinsamen Puffer: mit mehreren
  gleichzeitigen Verbindungen kamen sie vertauscht, doppelt oder leer an. Die Brücke wertet Antworten aus
  ("not loaded" = später noch einmal) und arbeitet deshalb mit einer Verbindung.
- **Kein Pipelining.** Der Server liest ein Paket je Lesevorgang; ein zweiter Befehl im selben Paket schließt
  die Verbindung.
- **Figuren erst in geladene Chunks holen** (`execute if loaded`): sonst entsteht die Figur, ist aber für
  `tp`/`team`/`attribute` unauffindbar und wird doppelt geholt.
- **Bewegte Dinge hinterlassen Spuren:** Personen erscheinen als Hindernis und verschwinden wieder, sobald
  die Karte die Stelle als frei erkennt.
- RCON überträgt das Passwort unverschlüsselt: nur im eigenen Netz benutzen, Port nicht ins Internet öffnen.
