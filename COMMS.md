# Funk: Sprechfunk über die Einsatzkarte

Einsatzkräfte können **optional** den Ton ihres Mikrofons an den Server schicken. Der Server setzt
daraus Funksprüche zusammen, speichert sie, verteilt sie live an das Dashboard und lässt sie auf Wunsch
**offline** in Text umwandeln. Das Dashboard zeigt, wer gerade spricht, listet alle Funksprüche mit
Uhrzeit, Dauer und Transkript und spielt sie ab.

Ohne die Funk-Optionen verhält sich der Sender genau wie vorher, der Server bietet die Funk-Schnittstelle
aber immer an.

```
 Sender (fleet_client.py ... --mic)                Server (fleet_server.py)                      Browser
 ┌────────────────────────────────┐  POST /api/comms/audio  ┌──────────────────────────────┐   dashboard.html
 │ Mikrofon (sounddevice) / WAV   │  250 ms PCM je Stück    │ CommsHub (fleet/comms/hub.py)│   ├ "spricht" an Kraft + Karte
 │  -> PTT (Taste F) / VOX        │ ──────────────────────▶ │  Funkspruch zusammensetzen   │   ├ Reiter "Funk": Liste,
 │  -> Transmitter (Stücke)       │  eigener Thread,        │  -> comms/<datum>/*.wav      │   │  Abspielen, Transkript
 │  -> ChunkSender (HTTP-Thread)  │  begrenzte Schlange     │  -> Ereignisprotokoll        │   └ "Funk mithören" (WebAudio)
 └────────────────────────────────┘                         │  -> Transkription (Thread) ──┼─▶ /api/comms, /api/comms/live,
                                                            │     fleet/comms/transcribers │   SSE "comms", state.comms
                                                            └──────────────────────────────┘
```

| Datei | Aufgabe |
|---|---|
| `fleet/comms/audio.py` | Format 16 kHz mono 16 bit PCM, WAV lesen/schreiben/umwandeln, Pegel, Umtastung (ohne `audioop`) |
| `fleet/comms/client.py` | Sender: Optionen, Mikrofon/WAV, PTT/VOX, Stückelung, HTTP-Thread |
| `fleet/comms/keys.py` | **ein** Tastatur-Leser je Prozess für Sprechtaste und Sim-Steuerung |
| `fleet/comms/hub.py` | Server: Annahme, Zusammensetzen, Speichern, Live-Puffer, API, Transkriptions-Thread |
| `fleet/comms/transcribers/` | austauschbare Spracherkennung, Registry `TRANSCRIBERS` + Schnittstelle `base.Transcriber` |
| `test_comms.py` | Test ohne Mikrofon (~30 s) |

## Schnellstart

```powershell
# Server wie immer; Funk ist eingebaut. Mit Transkription (siehe unten):
py -3.13 fleet_server.py
py -3.13 fleet_server.py --transcriber whisper

# Sender mit Mikrofon (Sprechtaste F), auf jedem Laptop
py -3.13 fleet_client.py live --name A --mic --server http://192.168.137.1:8765
py -3.13 fleet_client.py live --name A --mic --vox                # Sprachaktivierung statt Taste
py -3.13 fleet_client.py live --mic-list                          # Mikrofone anzeigen
py -3.13 fleet_client.py live --name A --mic-device 3             # bestimmtes Mikrofon (Nummer oder Namensteil)

# Ohne Mikrofon testen: WAV-Datei als Funkspruch (einmal bzw. alle 20 s)
py -3.13 fleet_client.py sim --name S1 --mic-file captures\funk.wav
py -3.13 fleet_client.py sim --name S1 --mic-file captures\funk.wav --mic-file-repeat 20

# Test
py -3.13 test_comms.py
```

Die Funk-Optionen gibt es bei **allen** Quellen (`live`, `replay`, `sim`, `live3d`):

| Option | Bedeutung |
|---|---|
| `--mic` | Standard-Mikrofon senden (braucht `sounddevice`), Betriebsart PTT |
| `--mic-device N` | Mikrofon wählen: Nummer aus `--mic-list` oder Teil des Namens (setzt `--mic`) |
| `--mic-list` | Mikrofone auflisten und beenden |
| `--ptt` / `--vox` | Sprechtaste (Standard) bzw. Sprachaktivierung |
| `--vox-threshold DBFS` | feste VOX-Schwelle, z. B. `-38` (Standard: Rauschpegel + 12 dB, mindestens −55 dBFS) |
| `--vox-hang S` | VOX-Nachlauf (Standard 0,8 s); der Vorlauf beträgt fest 0,3 s |
| `--ptt-max S` | Höchstdauer eines Funkspruchs (Standard 30 s, danach endet er von selbst) |
| `--mic-file WAV` | Datei statt Mikrofon. Ohne `--ptt`/`--vox` wird sie als **ein** Funkspruch gesendet (bitgenau, wenn schon 16 kHz mono 16 bit, sonst umgewandelt) |
| `--mic-file-repeat S` | Datei alle S s erneut senden (mit `--ptt`/`--vox`: Pause zwischen den Wiederholungen) |
| `--mic-file-delay S` | Wartezeit bis zum ersten Senden (Standard 1 s) |
| `--mic-chunk-ms MS` | Stückgröße (Standard 250 ms, erlaubt 100–1000) |
| `--mic-queue N` | höchstens N ungesendete Stücke (Standard 8 = 2 s), ältere werden verworfen |

Fehlt `sounddevice`, meldet der Sender das einmal mit Installationsbefehl und läuft **ohne Funk**
weiter. Die Statuszeile zeigt den Funk, z. B. `Funk PTT bereit [F]`, `Funk SENDET 3,2s [F=Ende]` oder
`Funk VOX -52/-40dB` (aktueller Pegel und Schwelle).

## Tasten

Im Terminal gibt es kein Ereignis „Taste losgelassen“. Die Sprechtaste schaltet deshalb um, wie eine
eingerastete Sendetaste:

| Taste | Wirkung |
|---|---|
| **F** | Senden an, nochmal **F** = Ende. Nach `--ptt-max` s endet der Funkspruch selbst. Auch im VOX-Betrieb nutzbar, die Taste hat dann Vorrang. |
| **V** | nur mit `--vox`: Sprachaktivierung scharf/aus |

Bei der Simulation sind W/A/S/D/Q/E, Pfeile, Leertaste, Tab, H, X, +/− belegt, F und V sind frei.

**Ein Tastatur-Leser:** Liest die Sim die Tastatur selbst und der Funk ebenfalls, nehmen sich beide
gegenseitig Tasten weg. `fleet/comms/keys.py` hat deshalb einen gemeinsamen Leser (`KeyHub`), der die
bewährte Klasse `fleet/sim/keyboard.py` benutzt und die Tasten verteilt: F/V an den Funk, alle anderen an
die Sim. Funk (`shared().view(claim="fFvV")`) und Sim (`shared().view()` in `SimSource.start()`) holen
sich je eine Sicht auf diesen Leser.
Ohne Terminal (stdin umgeleitet) ist die Sprechtaste nicht bedienbar: dann `--vox` oder `--mic-file`.

## Format und Übertragung

- **16 kHz, mono, 16 bit PCM little-endian.** Das reicht für Sprache (Telefon arbeitet mit 8 kHz) und ist
  das Eingangsformat von Vosk und Whisper. Je sprechender Kraft fallen rund 32 kB/s an, im lokalen WLAN
  ist das unproblematisch. Kann das Mikrofon kein 16 kHz, nimmt der Sender die Geräterate und tastet
  fortlaufend um.
- Gesendet wird in Stücken von 250 ms per `POST /api/comms/audio`, Rumpf = rohes PCM (kein Base64,
  kein JSON). Ein eigener Thread hält eine Keep-Alive-Verbindung, die Warteschlange ist begrenzt. Bei
  Rückstau fallen die ältesten Stücke weg, statt dass sich Verzögerung aufbaut. Jedes Stück trägt
  Funkspruch-ID `tx`, laufende Nummer `seq` und Position `off` (in Samples). Der Server füllt Lücken
  deshalb an der richtigen Stelle mit Stille, die Dauer bleibt stimmig. Das letzte Stück trägt `end=1`
  (darf leer sein) und wird nie verworfen.
- Kommt 4 s lang kein Stück, gilt ein Funkspruch als beendet („unterbrochen“, z. B. WLAN weg).
- `audioop` gibt es ab Python 3.13 nicht mehr. Pegel und Umwandlung sind deshalb mit `array` gelöst
  (numpy nur zum schnelleren Umtasten, wenn vorhanden). Der Sender braucht ohne Mikrofon kein numpy.

## Schnittstelle

| Anfrage | Antwort |
|---|---|
| `POST /api/comms/audio?agent=A&session=S&tx=<id>&seq=<n>&off=<sample>&rate=16000&mode=ptt[&end=1]` | `{"ok": true, "id": 12, "duration_s": 1.25}`; `400` falscher Name/ID/Rate/ungerade Länge, `409` Name funkt gerade von einem anderen Sender, `413` Stück > 64 KiB oder Funkspruch > 120 s, `429` mehr als 1,5-fache Echtzeit (Vorrat 10 s) |
| `GET /api/comms?limit=50` | `{"version", "count", "items": [...], "speaking": [...], "transcriber": {...}}`, neueste zuerst |
| `GET /api/comms/<id>` | ein Funkspruch inkl. `segments` |
| `GET /api/comms/<id>.wav` | Aufnahme als WAV (läuft er noch: bisheriger Stand) |
| `GET /api/comms/live?since=<n>&wait=1` | Live-Mithören: neue Stücke mit Nummer > n als Base64-PCM, wartet bis zu `wait` s (Long-Poll). Ohne `since` nur die aktuelle Nummer (`next`). |
| `GET /api/comms/state` | wie `state.comms` |

Eintrag in `items`:

```jsonc
{"id": 12, "agent": "Trupp-A", "start": 1796464403.03, "duration_s": 4.2,
 "status": "fertig",                 // "live" solange gesendet wird
 "mode": "ptt",                      // ptt / vox / file
 "transcript": "Raum drei abgesucht, keine Personen.",
 "transcript_status": "fertig",      // keine / wartet / fertig / fehler / zu_kurz
 "language": "de", "url": "/api/comms/12.wav", "file": "2026-12-05/105323_Trupp-A_8a817b8d.wav",
 "chunks": 17, "gaps_s": 0.0, "incomplete": false, "end_reason": "ende", "level_dbfs": -21.5}
```

`GET /api/state` enthält zusätzlich `"comms": {"enabled", "version", "count", "last_id", "speaking":
[{"agent", "id", "start", "duration_s", "mode"}], "transcriber": {"name", "status", "detail"}, "save",
"keep_days", "live_next", "stats"}`. `/api/stream` sendet `event: comms` mit demselben Inhalt, sobald
sich `version` ändert (neuer oder fertiger Funkspruch, neues Transkript). Das Dashboard holt dann
`/api/comms` neu. Ins Ereignisprotokoll schreibt der Server `Trupp-A: Funkspruch 4,2 s` und, sobald
vorhanden, `Trupp-A (Funk): "<Transkript>"`, beides mit `src: "comms"`.

## Dashboard

- Kopfzeile: „Trupp-A spricht“ mit Pegelbalken, solange gesendet wird. Knopf **Funk mithören**: Der
  Browser erlaubt Ton erst nach einem Klick, deshalb startet erst dieser Knopf die Wiedergabe (WebAudio,
  150 ms Puffer, bei mehr als 2 s Rückstand springt sie zur aktuellen Stelle).
- Kräfte-Liste und Karte: „spricht“ an der Kraft, auf der Karte auslaufende Ringe in ihrer Farbe
  (bei „Bewegung reduzieren“ ein ruhender Ring).
- Reiter **Funk** neben dem Ereignisprotokoll: Kraft mit Farbe, Uhrzeit, Dauer, **Abspielen**,
  Transkript bzw. „Wird transkribiert …“, „Keine Transkription.“, „Nichts erkannt.“. Darüber steht der
  Zustand der Spracherkennung. `?log=funk` öffnet den Reiter direkt. Die Wahl wird gemerkt.
- Technik und Server: Ablage der Aufnahmen, Spracherkennung, Zahl der Funksprüche.

## Transkription (Server)

Austauschbar wie Quellen und Engines: eine Datei in `fleet/comms/transcribers/` plus ein Eintrag in
`TRANSCRIBERS`, Schnittstelle `base.Transcriber.transcribe(pcm16_bytes, rate) -> {"text", "language",
"segments"?}`. Das Backend läuft in einem eigenen Thread mit Warteschlange und bremst weder Engine noch
HTTP. Ist ein Paket oder Modell nicht vorhanden, meldet der Server das beim Start mit Installationshinweis
und läuft ohne Transkription weiter.

```powershell
py -3.13 fleet_server.py --transcriber none        # Standard
py -3.13 fleet_server.py --transcriber vosk [--transcriber-model models\vosk-model-small-de-0.15]
py -3.13 fleet_server.py --transcriber whisper [--transcriber-model small|base|<ordner>]
py -3.13 fleet_server.py --transcriber windows     # eingebaute Windows-Spracherkennung
            --transcriber-lang de                  # Sprache (Standard de)
```

| Backend | Installation (einmalig, mit Internet) | Eigenschaften |
|---|---|---|
| `vosk` | `py -3.13 -m pip install vosk`, Modell **vosk-model-small-de-0.15** (~45 MB) von https://alphacephei.com/vosk/models nach `models\` entpacken (wird dort automatisch gefunden, sonst `--transcriber-model` oder Umgebungsvariable `VOSK_MODEL`) | leicht, schnell auf jeder CPU, mäßige Genauigkeit. Größeres Modell `vosk-model-de-0.21` (~1,9 GB) ist genauer. |
| `whisper` | `py -3.13 -m pip install faster-whisper` (bevorzugt), sonst `openai-whisper`. Das Modell wird beim ersten Start in den Hugging-Face-Cache geladen. Danach für den Betrieb ohne Internet `set HF_HUB_OFFLINE=1` oder einen Modellordner angeben. | deutlich genauer. CPU int8: `base` ~0,3× Echtzeit, `small` ~1×. Für kurze Funksprüche reicht `small`. |
| `windows` | nichts: Windows-Spracherkennung (System.Speech), Erkenner „Deutsch“ muss installiert sein (Einstellungen > Zeit und Sprache > Sprache) | sofort verfügbar, läuft auch aus WSL über `powershell.exe`, Genauigkeit unter Whisper |
| `fake` | nichts | Testtext (`--transcriber-model "Text {dur}"`), für Tests und Vorführungen |

**Offline ist Absicht.** Funk im Einsatz enthält personenbezogene Daten und muss ohne Internet
funktionieren. Alle Backends laufen lokal auf dem Server. Ein Cloud-Backend gibt es bewusst nicht. Wer
eines ergänzt, macht es zu einer ausdrücklich zu wählenden Option und liest Zugangsdaten nur aus der
Umgebung, nie aus dem Code.

**Empfehlung: Whisper `small`.** Auf dem Entwicklungs-Laptop (Windows, Python 3.13, CPU int8) mit echten
Funksprüchen über das Laptop-Mikrofon verglichen:

| Funkspruch | `windows` | `whisper` small |
|---|---|---|
| 7,1 s | „Paketes ist alles andere als ein deutsches Wortshirt dann sollten theoretisch beim Transrapid rauskomme“ | „Okay, das heißt, wenn ich jetzt aber hier ein bisschen Deutsch quatsche, dann sollte theoretisch ein Transkript rauskommen.“ |
| 2,4 s | „Wilson“ | „Passt!“ |
| 2,2 s | „UAOK“ | „Hallo.“ |

Whisper `small` braucht 1–2 s je Funkspruch (Modell laden beim Serverstart ~20 s). Einrichtung:

```powershell
py -3.13 -m pip install faster-whisper
py -3.13 fleet_server.py --transcriber whisper --transcriber-model small
```

Beim ersten Start wird das Modell (~470 MB) in den Hugging-Face-Cache geladen; die Windows-Warnung zu
fehlenden Symlinks ist harmlos (das Modell belegt nur etwas mehr Platz). Danach läuft alles offline.

Ursprünglicher Stand beim Bau des Moduls (Dezember 2026): `sounddevice`, `vosk`, `faster-whisper` und
`openai-whisper` waren weder unter WSL noch unter Windows-Python 3.13 installiert. `whisper` (faster-whisper)
ist inzwischen real getestet (siehe oben), `vosk` nur gegen die Schnittstelle; beide prüfen beim Laden, ob
Paket und Modell vorhanden sind. Ebenfalls real getestet ist `windows` (deutscher Erkenner „MS-1031-80-DESK“ vorhanden): `test_comms.py` erzeugt
mit der Windows-Stimme „Hedda“ einen deutschen Satz, schickt ihn als Funkspruch und prüft das Transkript.

## Ablage und Datenschutz

- **Aufnahmen werden auf dem Server gespeichert**, Standard `comms/` neben `fleet_server.py`:
  `comms/<JJJJ-MM-TT>/<HHMMSS>_<Kraft>_<id>.wav`, dazu `index.jsonl` mit einer Zeile je fertigem
  Funkspruch und je Transkript (Kraft, Zeit, Dauer, Text). Der Ordner steht in `.gitignore`.
- Standard ist, **nichts automatisch zu löschen**, weil Einsatzdokumentation oft aufbewahrt werden muss.
  `--comms-keep-days N` löscht Tagesordner, die älter als N Tage sind (beim Start und stündlich, nur
  `*.wav` und `index.jsonl` darin). `--no-comms-save` hält Funksprüche nur im Arbeitsspeicher, nach
  einem Neustart sind sie dann weg. `--comms-dir` wählt einen anderen Ablageort.
- Im Arbeitsspeicher hält der Server die letzten `--comms-keep` (Standard 200) Funksprüche für die Liste.
  Den Ton gespeicherter Funksprüche liest er aus der Datei.
- Wer Zugriff auf das Dashboard hat, kann alle Funksprüche hören und live mithören. Die Schnittstelle
  hat wie der Rest des Servers **keine Anmeldung**: nur in einem geschlossenen Einsatznetz betreiben.
- Die Spracherkennung läuft auf dem Server. Kein Ton und kein Text verlässt den Rechner.
- Rechtlicher Rahmen (Aufbewahrung, Einwilligung, Zugriff) ist mit der jeweiligen Organisation zu klären.

## Installation `sounddevice` (Sender mit Mikrofon)

```powershell
py -3.13 -m pip install sounddevice      # bringt PortAudio unter Windows mit, zieht numpy nach
py -3.13 fleet_client.py live --mic-list
```

Linux/WSL: `python3 -m pip install sounddevice` plus `sudo apt install libportaudio2`. Unter WSL gibt es
in der Regel kein Mikrofon, dort mit `--mic-file` testen.

## Grenzen

- Kein Gegensprechen: Die Leitstelle hört zu, spricht aber nicht über das System zurück.
- Mehrere Kräfte dürfen gleichzeitig senden. Liste und Mithören mischen sie, eine Kanalvergabe wie im
  Digitalfunk gibt es nicht.
- Nach einem Server-Neustart beginnt die Liste leer. Die Dateien und `index.jsonl` bleiben erhalten.
