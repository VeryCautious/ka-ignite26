# Fleet-Karten-Server

Mehrere Laptops mit je einem RPLIDAR C1 speisen gemeinsame Karten (2D: `fleetmap.py`, 3D: Voxel).
Quellen (Sender) und Karten-Engines (Server) sind austauschbar - Aufbau, Registry und alle
Vertraege stehen in **`ARCHITECTURE.md`**; hier nur Betrieb und Schnittstelle.

| Datei | Aufgabe |
|---|---|
| `fleet_server.py` | HTTP-Server: nimmt Scans an, ein Worker-Thread fuettert die Engines, liefert Zustand + Karten |
| `fleet/engines/map2d.py` | 2D-Engine: einzige Stelle, die `fleetmap` / `floorplan` benutzt (PNG: `fleet/pngutil.py`) |
| `fleet_client.py` | Sender: Unterkommando = Quelle aus `fleet/sources/` (`live`, `replay`, `sim`, `live3d`) |
| `fleet/sources/live.py`, `replay.py` | Lidar live (mit `RevClock`) bzw. Aufnahme in Echtzeit abspielen |
| `fleet_engine.py` | nur noch Kompatibilitaets-Huelle der alten Engine-Schnittstelle |
| `fleet_test.py` | Ende-zu-Ende-Test mit Aufnahmen (A + B wie in `fleet_sim.py`) plus Schnittstellen-Erweiterungen |
| `fleet/comms/` | Funk (optional): Mikrofon der Sender -> Funksprueche, Live-Mithoeren, Transkription - siehe **`COMMS.md`** |

Zielplattform: **Windows mit Python 3.13** (`C:\Python313\python.exe`, aufrufen mit `py -3.13`;
`python` im PATH kann eine andere Version ohne numpy sein). Laeuft unveraendert auch unter
Linux/WSL (`python3`).

Abhaengigkeiten:
- Server: numpy, scipy, pyserial (wird ueber `rplidar_odometry` -> `rplidar_capture` importiert), Standardbibliothek.
- Sender live: **nur pyserial** + Standardbibliothek; neben `fleet_client.py` muessen `rplidar_c1.py`
  und der Ordner `fleet/` liegen. Frischer Laptop: `py -3.13 -m pip install pyserial`, dann
  `fleet_client.py`, `rplidar_c1.py` und `fleet/` kopieren. Der Sender importiert nur die gewaehlte
  Quelle; `live` laeuft ohne numpy.
- Sender `replay` / `--fake` / `sim`: zusaetzlich numpy (`rplidar_capture.py` daneben).
- Kein websockets/aiohttp: HTTP + JSON + Server-Sent Events gehen mit der Standardbibliothek auf
  beiden Seiten und direkt aus dem Browser (`fetch`, `EventSource`).

## Starten (Windows, PowerShell im Projektordner)

`py -3.13` waehlt auf dem Entwicklungsrechner das Python mit numpy und scipy. Wo nur ein Python
installiert ist, genuegt `python` (Linux/macOS: `python3`). Der Server braucht `pyserial`, `numpy`
und `scipy`, der Sender im Live-Betrieb nur `pyserial`.

```powershell
# Server (alle Schnittstellen, Port 8765, Engines 2d,3d)
py -3.13 fleet_server.py
py -3.13 fleet_server.py --engines 2d          # nur die 2D-Karte (wie vor dem Umbau)
py -3.13 fleet_server.py --port 9000 --max-queue 10 --map-period 1.0

# Sender live (je Laptop ein eindeutiger Name); COM-Port wird gesucht (CP210x), sonst --port
py -3.13 fleet_client.py live --list-ports
py -3.13 fleet_client.py live --name A --server http://192.168.137.1:8765
py -3.13 fleet_client.py live --name B --port COM5 --server http://192.168.137.1:8765

# Aufnahme in Echtzeit abspielen
py -3.13 fleet_client.py replay captures\scan_20261204_211110.csv --name A
py -3.13 fleet_client.py replay captures\scan_20261204_211110.csv --name B --start 11.5 --speed 1

# Live-Weg ohne Lidar (ReplaySource statt serieller Schnittstelle)
py -3.13 fleet_client.py live --name C --fake captures\scan_20261204_210651.csv --duration 8

# Simulation / 3D-Halterung: Optionen der Quelle zeigen (SIM.md, HARDWARE_3D.md)
py -3.13 fleet_client.py sim -h
py -3.13 fleet_client.py live3d -h

# Test (startet Server + Sender selbst auf einem freien Port 127.0.0.1, ca. 45 s)
py -3.13 fleet_test.py
py -3.13 fleet_test.py --engines 2d
```

Gemeinsame Sender-Optionen fuer alle Quellen: `--name` (Pflicht), `--server`, `--queue`, `--quiet`.
`--engines`: erste = Primaer-Engine (ihre Posen erscheinen im Zustand und gehen als `pose_hint` an die
anderen). Eine Engine, deren Modul fehlt oder beim Import scheitert, wird mit Warnung uebersprungen.
Fehlt das Modul einer Quelle, bricht nur dieses Unterkommando mit klarer Meldung ab.

Aus WSL heraus geht dasselbe mit `/mnt/c/Python313/python.exe fleet_test.py`.

## Dashboard im Browser

`http://<server-ip>:8765/` zeigt die Karte live: Waende, Durchgaenge, Hindernisse und abgesuchten
Raum, darauf jede Einsatzkraft mit Namensschild, Blickrichtung und zurueckgelegter Spur. Rechts
stehen je Einsatzkraft Status (Verfolgt / Unsicher / Sucht Position / Kein Signal), Position,
Alter des letzten Signals, Verzoegerung und verworfene Scans, darunter die Ereignisse und Serverwerte.

- Bedienung: Ziehen verschiebt, Mausrad zoomt, "Ganze Karte zeigen" passt wieder ein. Ein Klick auf
  eine Einsatzkraft in der Liste laesst die Karte ihr folgen (nochmal klicken beendet das).
- Die Seite ist `dashboard.html` neben `fleet_server.py`, ohne externe Dateien (laeuft ohne Internet).
  Sie wird bei jedem Aufruf frisch gelesen - Aenderungen wirken ohne Server-Neustart.
- Daten kommen ueber `/api/stream`. Mit `?poll=1` in der Adresse fragt die Seite stattdessen zweimal
  pro Sekunde `/api/state` ab (falls ein Netz den Datenstrom nicht durchlaesst).
- Die Spur einer Einsatzkraft sammelt der Browser selbst; sie beginnt mit dem Oeffnen der Seite.
- Nur die ersten drei Einsatzkraefte bekommen eine eigene Farbe (mehr lassen sich nicht sicher
  unterscheiden), weitere sind hellgrau. Der Name steht immer am Symbol.

## Netzwerk (Windows)

- **Firewall:** beim ersten Start mit `--host 0.0.0.0` (Standard) fragt die Windows-Firewall, ob
  Python eingehende Verbindungen annehmen darf. Fuer **private Netzwerke** erlauben. Ist das
  WLAN/der Hotspot als "oeffentlich" eingestuft, entweder das Netzwerkprofil auf "Privat" stellen
  oder auch oeffentliche Netze erlauben. Wurde die Frage einmal weggeklickt: Windows-Sicherheit ->
  Firewall -> "App durch die Firewall zulassen" -> python.exe (3.13) haken.
- **Server-IP:** `ipconfig` auf dem Server-Laptop, "IPv4-Adresse" des WLAN-Adapters (bzw. des
  Hotspot-Adapters, beim Windows-Hotspot meist `192.168.137.1`). Sender bekommen
  `--server http://<diese-IP>:8765`. Test: im Browser eines anderen Laptops
  `http://<IP>:8765/api/state` oeffnen.
- **Ein gemeinsames Netz:** alle Laptops in denselben Hotspot/Router. Veranstaltungs- und Gaeste-WLANs
  isolieren die Geraete oft voneinander (Client-Isolation) - dann kommt kein Sender beim Server an,
  obwohl alle "im Internet" sind. Ein Handy-Hotspot oder der Windows-Hotspot des Server-Laptops
  (Einstellungen -> Mobiler Hotspot) ist die sichere Wahl.
- **127.0.0.1 statt localhost:** der Server lauscht nur auf IPv4. Unter Windows versucht `localhost`
  zuerst IPv6 (`::1`) - mit Python-`urllib` gemessen 2 s Verzoegerung je Verbindung. Lokal immer
  `http://127.0.0.1:8765` benutzen (Standard des Senders).
- Unter Windows bindet der Server exklusiv (`SO_EXCLUSIVEADDRUSE`): ein zweiter Server auf
  demselben Port bricht mit einer Fehlermeldung ab, statt still mitzuhoeren.

## Aufgabenteilung Sender / Server

Der **Sender** schickt Rohwerte: Winkel (Grad) und Distanz (mm) aller Punkte mit Echo, in
Messreihenfolge, dazu Ende-Zeit und Dauer der Umdrehung auf seiner eigenen Uhr.

Der **Server** (`fleet.protocol.Scan`, 2D-Engine: `Scan.xy_filtered`) rechnet nach x/y um (`polar_to_xy`), filtert
0,5-12 m und vergibt die Zeit je Punkt aus dem Winkel: `t_i = t_ende - (Restwinkel / 360) * periode`.
Gruende:
- Konventionen (Winkelrichtung, Entfernungsfilter, Mindestpunktzahl) gibt es nur an einer Stelle,
  auf allen Laptops laeuft derselbe dumme Sender; ein geaenderter Filter braucht kein Neuverteilen.
- Der Treiber `RPLidarC1` wirft Punkte ohne Echo weg, die Messnummer innerhalb der Umdrehung ist
  live also nicht bekannt. Der C1 dreht aber gleichmaessig, der Winkel ist ein gleichwertiger
  Zeitgeber (gegen die Messnummer-Zeit der Aufnahme: median 0,6 ms, nur waehrend des Motor-Hochlaufs bis ~20 ms).

Die **Zeitachse je Umdrehung** baut der Sender, weil nur er die Umdrehungsnummern sieht. Die
seriellen Daten kommen gebuendelt an, unter WSL springt zudem die Systemuhr (in der Tisch-Aufnahme
1,7 s; die Aufnahmen stammen aus WSL). Live benutzt der Sender die monotone Uhr des Treibers.
`RevClock` in `fleet/sources/live.py` rechnet darum `Zeit = vorige Zeit + Umdrehungen x Umlaufdauer`
(Umlaufdauer = Ausgleichsgerade ueber die letzten 600 Umdrehungen) und zieht nur sanft an die
untere Huelle der Ankunftszeiten. Die ersten 2 s nach dem Start (Motor-Hochlauf) werden verworfen
(`--warmup`). Beim Abspielen werden die neu berechneten Zeiten von `load_capture` geschickt.

**Unsynchronisierte Uhren:** der Server haengt jede Sitzung (Sender-Start) einmal an seine Uhr:
`offset = Empfangszeit - t` der ersten Nachricht, danach `t_server = t + offset`. Abstaende zwischen
Umdrehungen kommen damit exakt von der Senderuhr (auch bei `--speed 2`), alle Einsatzkraefte liegen
auf einer gemeinsamen Zeitachse (Genauigkeit = Netzlaufzeit der ersten Nachricht).
Neue Sitzung desselben Namens: neuer offset, aber nie hinter die bisherige Zeit zurueck.

## Schnittstelle

Alles HTTP/1.1 mit Keep-Alive, JSON, CORS offen (`Access-Control-Allow-Origin: *`), damit eine
spaetere Browser-Oberflaeche von anderswo zugreifen kann.

### `POST /api/scan`

Kopf und Scans wie unten; dazu (alle optional, alte Sender bleiben gueltig, Einzelheiten
`fleet/protocol.py`): `kind` (`scan2d` Standard / `scan3d`), `source`, `sim`, `world`, `mount` im Kopf,
`joints0`/`joints1` (Pflicht bei `scan3d`, sonst 400) und `truth` je Scan. Die 2D-Engine nutzt von
`scan3d` nur Umdrehungen mit waagrechter Messebene.

```json
{
  "agent": "A",                 // 1-32 Zeichen aus A-Z a-z 0-9 _ - .
  "session": "3f9a1c0b22de",    // zufaellig je Senderstart
  "scans": [                    // normal 1, nach Netzproblemen bis zu 5
    {
      "seq": 1234,              // Umdrehungsnummer des Senders (nur zur Anzeige/Auswertung)
      "t": 1796415081.532,      // s, Ende der Umdrehung (= Zeit des letzten Punktes), Senderuhr, beliebige Epoche, streng steigend
      "period": 0.0914,         // s, Dauer einer Umdrehung (optional, sonst 0,1)
      "sent": 1796415081.540,   // Unix-Zeit beim Absenden (optional, nur fuer Latenzmessung bei gleichen Uhren)
      "angle": [357.9, 358.6, 0.2, ...],   // Grad, 0 = vorne, im Uhrzeigersinn, Messreihenfolge
      "dist":  [2310.5, 2308.0, 2299.8, ...] // mm, nur Punkte mit Echo
    }
  ]
}
```

Antworten:
- `200 {"ok": true, "accepted": 1, "queue": 0, "dropped": 3, "state": "VERFOLGT", "pose": [x, y, theta]}`
  (Pose/Zustand = letzter veroeffentlichter Stand, damit der Sender-Laptop seine Lage anzeigen kann)
- simulierte Sender bekommen zusaetzlich `"others_truth": [["B", x, y], ...]` (wahre Positionen der
  anderen Sim-Kraefte derselben Welt, die in den letzten 3 s gesendet haben, Sim-Weltrahmen)
- `400` ungueltiges JSON / Feld, `409` Name wird gerade von einer anderen Sitzung benutzt
  (die alte Sitzung muss 1 s still sein, bevor eine neue den Namen bekommt), `413` zu gross.

Scans mit nicht steigender Zeit werden gezaehlt (`rejected`) und verworfen; Umdrehungen mit
weniger als 30 Punkten nach dem Filter zaehlen als `empty`.

### `GET /api/state` (`?since=<ereignis-id>` liefert nur neuere Ereignisse, sonst die letzten 30)

```json
{
  "server_time": 1796423908.075, "uptime_s": 8.2, "version": 66,
  "agents": [{
    "name": "A", "state": "VERFOLGT",            // WARTET / VERFOLGT / UNSICHER (aus der Engine)
    "pose": {"x": 0.815, "y": -3.474, "theta": 0.3023, "theta_deg": 17.3},   // Kartenrahmen, m / rad; null solange nicht eingeordnet
    "seq": 66, "t": 1796423907.974,              // letzte verarbeitete Umdrehung, Engine-Zeit (Serveruhr)
    "last_seen": 1796423907.97, "age_s": 0.1, "online": true,   // online = Scan juenger als 3 s
    "received": 66, "processed": 66, "dropped": 0, "rejected": 0, "empty": 0, "queue": 0,
    "period_ms": 91.4,
    "latency_ms": {"server_median": 17.1, "server_p95": 30.8, "server_max": 483.5,
                   "e2e_median": 17.5, "e2e_p95": 31.9, "e2e_max": 484.0, "lag_median": 15.4}
  }],
  "events": [{"id": 2, "t": 1796423902.181, "src": "engine", "text": "A: legt die Karte an"}],
  "map": {"version": 7, "walls": 6, "edges": 18, "doors": 0, "points": 1284, "wall_length_m": 15.1,
          "updated": 1796423907.528, "walls_ms": 47.0, "build_ms": 52.6, "copy_ms": 17.9,
          "json_kb": 14.9, "png_kb": 2.1},
  "stats": {"received": 436, "processed": 410, "dropped": 26, "rejected": 0, "errors": 0, "last_error": null,
            "queue_depth": 0, "max_queue": 10,
            "ms_per_scan": {"median": 15.4, "p95": 30.0, "max": 1062.4, "mean": 21.8, "max_total": 1062.4},
            "worker_load": 0.256, "map_build_ms": 26.6}
}
```

Neu (Format siehe `ARCHITECTURE.md`): `engines` (je Engine Name, Titel, Ansicht, Scan-Arten,
`primary`, Karten-Meta `map`, Zaehler `stats`), `sim` (`active`, `worlds`, `aligned`, `align_rms_m`,
je Welt `align`), je Einsatzkraft `kind`, `source`, `sim`, `world`, `joints`, `truth`, `truth_error_m`.
`map` ist die Meta der Engine `2d`. `stats.errors` = Summe der Engine-Fehler.

Sim-Ausrichtung: je Welt starre 2D-Transformation (Kabsch ohne Skalierung) Sim-Welt -> Kartenrahmen
aus den letzten 2000 Paaren (Pose der Primaer-Engine, `truth`) im Zustand VERFOLGT, ~1x/s neu,
`aligned` ab 20 Paaren. Liegen die wahren Positionen enger als 0,5 m beieinander, kommt die Drehung
aus der mittleren Richtungsdifferenz. `truth` steht dann im Kartenrahmen, `truth_error_m` = Abstand.

Latenzen (letzte 600 Scans je Kraft): `server_*` = Empfang bis verarbeitet (immer gueltig),
`e2e_*` = `sent` bis verarbeitet (nur bei synchronen Uhren, z.B. Sender auf dem Server-Rechner),
`lag_median` = Ende der Umdrehung (auf Serveruhr abgebildet) bis verarbeitet - waechst er, laeuft
die Engine hinterher. Zeitstempel (`t`, `last_seen`, Ereignisse) sind Unix-Sekunden der Serveruhr.

### `GET /api/map` (`?engine=2d` Standard, `?points=0` ohne Hindernispunkte)

Hoechstens alle `--map-period` s neu (nur wenn sich die Karte geaendert hat). `version` zaehlt der
Server je Engine, dazu `"engine": "2d"`. `?engine=3d`: Punktwolke, Format in `ARCHITECTURE.md`.
Unbekannte/nicht laufende Engine -> 404. Dateien einer Engine: `GET /api/<engine>/<datei>`.

```json
{
  "version": 27, "engine_version": 412, "t": 1796423930.1,
  "walls": [[x1, y1, x2, y2], ...],      // m, Wandsegmente >= 1,2 m (floorplan.extract_walls)
  "edges": [[x1, y1, x2, y2], ...],      // kurze gerade Kanten
  "doors": [[x1, y1, x2, y2], ...],      // erkannte Durchgaenge
  "wall_length_m": 29.2,
  "points": [x0, y0, x1, y1, ...],       // belegte Zellen (Hindernisse), flach, m auf 1 cm gerundet
  "raster": {"url": "/api/2d/map.png?v=27", "origin": [-6.45, 7.3], "res": 0.05, "width": 512, "height": 422,
             "values": {"0": "unbekannt", "1": "frei", "2": "belegt"}}
}
```

### `GET /api/map.png` (= `/api/2d/map.png`)

Paletten-PNG (1 Byte je Zelle, 5 cm): Index 0 unbekannt (transparent), 1 frei (dunkel), 2 belegt
(gelb). Pixel (Spalte c, Zeile r) = Zelle mit `x = origin[0] + (c + 0,5) * res`,
`y = origin[1] - (r + 0,5) * res` - Norden (+y) oben, direkt mit `drawImage` zeichenbar.
Gebaeude-Aufnahme (5 min): 691 x 975 Zellen, 21 kB PNG; JSON mit Punkten 115 kB.

### Funk: `/api/comms/*`

`POST /api/comms/audio` (rohes PCM 16 kHz mono 16 bit), `GET /api/comms` (Liste), `GET /api/comms/<id>.wav`,
`GET /api/comms/live?since=<n>` (Live-Mithoeren), Feld `comms` in `/api/state`, SSE `event: comms`.
Server-Optionen `--transcriber none|fake|vosk|whisper|windows`, `--comms-dir`, `--comms-keep-days`,
`--no-comms-save`; Sender-Optionen `--mic`, `--ptt`/`--vox`, `--mic-file` fuer alle Quellen.
Einzelheiten, Tasten, Installation und Datenschutz: **`COMMS.md`**.

### `GET /api/stream?hz=5` (Server-Sent Events)

`event: state` mit demselben Inhalt wie `/api/state` (bei Aenderung, hoechstens `hz` mal/s,
sonst 1/s als Lebenszeichen), `event: map` mit `map`-Metadaten, sobald eine neue Kartenversion
fertig ist, je Engine mit Feld `"engine"` (dann `/api/map?engine=...` neu holen). Im Browser: `new EventSource(url)`.

## Aufbau und Echtzeit

- HTTP-Threads (`ThreadingHTTPServer`) pruefen und legen Scans in eine Warteschlange je
  Einsatzkraft. Ist sie voller als `--max-queue` (Standard 10, ~1 s), wird der **aelteste** Scan
  verworfen und als `dropped` gezaehlt - die Verzoegerung bleibt auf ~1 s begrenzt.
  Stand nach der Beschleunigung der Einordnung (FFT-Grobsuche in `fleetmap.register`): eine Einordnung
  dauert ~0,1-0,2 s statt 1-8 s. Im Windows-Test (4 Laeufe) seither 0 verworfene Scans, groesste
  Warteschlangentiefe 3, laengster Engine-Aufruf ~130 ms. Vorher verlor der Test 33-50 Scans je Lauf
  und kippte in 1 von 4 Laeufen (306 von 436 verworfen): Verluste -> Odometrie reisst ab ->
  Wiederfinde-Suche -> weitere Verluste. Die Grenze 10 bleibt als Reserve.
- Startet ein Sender neu (neue Sitzung unter gleichem Namen), verwirft der Server dessen alte Scans und
  setzt die Einsatzkraft in allen Engines zurueck (`reset_agent`): sie ordnet sich neu in die Karte ein.
- **Ein** Worker-Thread nimmt jeweils den Scan mit der aeltesten Zeit ueber alle Kraefte (zeitlich
  verzahnt), baut daraus einen `fleet.protocol.Scan`, ruft alle Engines mit passender Scan-Art auf
  (Reihenfolge von `--engines`) und veroeffentlicht danach einen neuen, nie mehr veraenderten
  Zustands-Schnappschuss. Leser tauschen nur Referenzen und blockieren den Worker nicht.
- Hoechstens 1x/s je Engine kopiert der Worker die Karte (2D: `occupied_points()` + Kopie von `grid.L`,
  10-30 ms); Waende (`extract_walls`, 0,05-0,35 s), Raster, PNG und JSON baut ein eigener Karten-Thread
  (Engines nacheinander).
- Engine-Ausnahmen werden je Engine gezaehlt (`engines[].stats`, Summe in `stats.errors`, `last_error`),
  der Server laeuft weiter.
- Der Sender hat ebenfalls eine begrenzte Warteschlange (`--queue 5`), sendet bei Rueckstau bis zu
  5 Umdrehungen in einer Anfrage und verbindet sich nach Netzfehlern selbst neu.
