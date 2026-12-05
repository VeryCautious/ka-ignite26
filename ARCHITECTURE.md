# Architektur: austauschbare Module

```
 Sender (fleet_client.py)                          Server (fleet_server.py)                    Browser
 ┌──────────────────────────┐   POST /api/scan    ┌──────────────────────────────────┐      dashboard.html
 │ Quelle (fleet.sources)   │  ───────────────▶   │ Annahme + Uhr-Abgleich je Sitzung │      ├ 2D-Lage
 │  live   C1 waagrecht     │   kind=scan2d|3d    │ fleet.protocol.Scan               │      └ 3D-Raum
 │  replay Aufnahme         │                     │      │ an alle passenden Engines    │
 │  sim    Simulation 2D/3D │  ◀───────────────   │ ┌────▼─────┐   ┌──────────┐       │  /api/state
 │  live3d C1 + 2 Motoren   │   pose, state, ...  │ │ 2d       │──▶│ 3d       │       │  /api/stream (SSE)
 └──────────────────────────┘                     │ │ fleetmap │pose│ Voxel   │       │  /api/map?engine=
                                                  │ └──────────┘hint└──────────┘       │  /api/<engine>/<datei>
                                                  └──────────────────────────────────┘
```

Austauschen = Datei schreiben + **ein Eintrag** in der Registry:
- Quellen: `fleet/sources/__init__.py` (`SOURCES`), Schnittstelle `fleet/sources/base.py`
- Engines: `fleet/engines/__init__.py` (`ENGINES`), Schnittstelle `fleet/engines/base.py`

`fleet_client.py` und `fleet_server.py` kennen nur Registry + Schnittstelle.

## Dateien und Zustaendigkeit

| Bereich | Dateien |
|---|---|
| Vertraege (gemeinsam) | `fleet/protocol.py`, `fleet/kinematics.py`, `fleet/sources/base.py`, `fleet/engines/base.py`, beide `__init__.py` |
| Kern Sender/Server | `fleet_client.py`, `fleet_server.py`, `fleet/sources/live.py`, `fleet/sources/replay.py`, `fleet/engines/map2d.py`, `fleet_engine.py` (Kompat.-Huelle), `fleet_test.py`, `SERVER.md` |
| 3D | `fleet/engines/map3d.py`, `fleet/sources/live3d.py`, `fleet/motors.py`, `fleet/sim/scan3d.py`, `firmware/`, `test_3d.py`, `HARDWARE_3D.md` |
| Simulation | `fleet/sim/` (ausser `scan3d.py`), `fleet/sources/sim.py`, `worlds/`, `test_sim.py`, `SIM.md` |
| Dashboard | `dashboard.html`, `dashboard_mock.py` |
| Funk | `fleet/comms/`, `test_comms.py`, `COMMS.md` |
| Algorithmen (unveraendert) | `fleetmap.py`, `floorplan.py`, `rplidar_*.py`, `fleet_sim.py` |

## Koordinaten und Konventionen

- Lidar: 0 Grad = vorne, im Uhrzeigersinn, Distanz mm, nur Punkte mit Echo (`dist > 0`).
- Sensor/Koerper: x rechts, y vorne, z oben. Pose `(x, y, theta)`, theta mathematisch positiv,
  `p_welt = R(theta) p + (x, y)`. Die erste Einsatzkraft legt den Kartenrahmen fest.
- 3D-Halterung: siehe Kopf von `fleet/kinematics.py` (`two_axis`, Gelenke in Grad).
- Zeit: Sender schickt seine Uhr, Server haengt je Sitzung einen festen Offset an (wie bisher).

## Nachricht Sender -> Server

Siehe Kopf von `fleet/protocol.py`. Neu gegenueber bisher (alles optional, alte Sender gueltig):
`kind`, `source`, `sim`, `world`, `mount` im Kopf; `joints0`, `joints1`, `truth` je Scan.

Antwort `200`: wie bisher `{"ok", "accepted", "queue", "dropped", "state", "pose"}`, dazu
`"others_truth": [["B", x, y], ...]` - wahre Positionen anderer simulierter Einsatzkraefte **derselben
Welt** im Sim-Weltrahmen (damit sich simulierte Kraefte gegenseitig im Scan sehen); fehlt sonst.

## Server -> Dashboard (Erweiterungen)

`GET /api/state` - bisherige Felder bleiben. Zusaetzlich:

```jsonc
{
  "engines": [
    {"name": "2d", "title": "2D-Lage", "view": "2d", "kinds": ["scan2d", "scan3d"], "map": { /* meta */ }},
    {"name": "3d", "title": "3D-Raum", "view": "3d", "kinds": ["scan3d"], "map": { /* meta */ }}
  ],
  "map": { /* = Meta der Engine "2d" (wie bisher) */ },
  "sim": {"active": true, "worlds": ["office"], "aligned": true, "align_rms_m": 0.08},
  "agents": [{
    /* bisherige Felder ... */
    "kind": "scan2d",            // oder "scan3d"
    "source": "sim",             // live / replay / sim / live3d
    "sim": true, "world": "office",
    "joints": [12.5, 40.0],      // letzte Gelenkwinkel (scan3d), sonst null
    "truth": {"x": 1.2, "y": 3.4, "theta": 0.5, "theta_deg": 28.6},   // wahre Pose IM KARTENRAHMEN, nur Sim + ausgerichtet
    "truth_error_m": 0.07        // |Pose - truth|, sonst null
  }]
}
```

Ausrichtung Sim-Welt -> Kartenrahmen: der Server schaetzt eine starre Transformation (Kleinste Quadrate)
aus Paaren (geschaetzte Pose, wahre Pose) aller simulierten Kraefte im Zustand VERFOLGT derselben Welt
(`aligned` sobald >= 20 Paare, `align_rms_m` = Restfehler).

`GET /api/map?engine=2d` (Standard, = bisher `/api/map`), `GET /api/map.png` (= `/api/2d/map.png`).

`GET /api/map?engine=3d`:
```jsonc
{"version": 5, "engine": "3d", "engine_version": 812, "t": 1796423930.1,
 "voxel": 0.05,                          // m, Kantenlaenge
 "count": 48211,                         // Punkte (Voxelmittelpunkte bzw. Trefferschwerpunkte)
 "bounds": [xmin, ymin, zmin, xmax, ymax, zmax],
 "points": {"url": "/api/3d/points.bin?v=5", "format": "float32-xyz-le", "count": 48211},
 "agents": {"A": {"pose": [x, y, theta], "height": 1.2, "scans": 340}}}
```
`points.bin`: Float32 little-endian, `x0 y0 z0 x1 y1 z1 ...` (Meter, Kartenrahmen, z = Hoehe ueber Boden).

`GET /api/stream`: `event: state` wie bisher; `event: map` jetzt je Engine mit `{"engine": "2d", ...meta}`.

## Simulation (Schnittstellen zwischen fleet/sim und fleet/sim/scan3d.py)

```python
# fleet/sim/world.py
class World:
    name: str
    segments: np.ndarray        # (M,4) x1 y1 x2 y2, m - Waende/Hindernis-Kanten (2D), 3D = senkrecht extrudiert
    wall_height: float          # m (Standard 2.5); Boden z=0, Decke z=wall_height
    segment_z: np.ndarray       # (M,2) z_min z_max je Segment, m. Standard (0, wall_height) = raumhohe Wand.
                                # Niedrige Hindernisse (Tisch 0..0.75, Sofa 0..0.9), Tuersturz (2.0..wall_height),
                                # haengende Teile. 2D-Raycast (Lidar auf ~1.2 m Hoehe) sieht nur Segmente mit
                                # z_min <= sensor_z <= z_max (sensor_z = World.sensor_z, Standard 1.2).
    tops: list                  # optional [(polygon [(x,y),...], z), ...] waagrechte Flaechen (Tischplatten,
                                # Regalboeden), werden im 3D-Raycast als Deckel getroffen; [] wenn keine
    spawns: list                # [(x, y, theta), ...]
    bounds: tuple               # (xmin, ymin, xmax, ymax)
    def raycast(self, origins, dirs, max_range=12.0) -> np.ndarray   # (N,2),(N,2 Einheitsvektoren) -> (N,) m, inf = nichts
    def is_free(self, xy, radius=0.25) -> bool
def load_world(name_or_path) -> World       # Name aus worlds/ oder Pfad (auch *_floorplan.json)
def list_worlds() -> list[str]

# fleet/sim/lidar.py
class C1Model:                              # RPLIDAR C1: ~10 Hz, ~505 Punkte/Umdrehung, 0.05..12 m
    def revolution_angles(self, rng) -> np.ndarray            # Grad, Messreihenfolge
    def measure(self, true_dist_m, rng, incidence_cos=None) -> np.ndarray   # mm, 0 = kein Echo

# fleet/sim/scan3d.py   (3D-Teil)
def add_args(parser)                        # --sweep, --tilt-min, --tilt-max, --sweep-period, --mount-height ...
class Sim3D:
    mount: dict                             # normalisiert (fleet.kinematics)
    def __init__(self, world, args)
    def revolution(self, angle_deg, t_pts, poses) -> (true_dist_m, joints0, joints1)
        # angle_deg (N,), t_pts (N,) s, poses (N,3) wahre Koerperpose je Punkt
        # -> wahre Distanz je Strahl (inf = nichts, gegen Waende/Boden/Decke), Gelenkwinkel am Anfang/Ende
        # Gelenke bewegen sich innerhalb einer Umdrehung linear (der Server interpoliert linear).
```

Die Sim-Quelle (`fleet/sources/sim.py`) baut je Umdrehung: Winkel -> Zeiten -> wahre Posen ->
(2D: `world.raycast` + andere Kraefte als Kreise r=0.25 m | 3D: `Sim3D.revolution`) -> `C1Model.measure`
-> Punkte ohne Echo entfernen -> `Revolution(..., truth=Pose bei t_end)`.

## Funk (fleet/comms, Einzelheiten COMMS.md)

Optional und unabhaengig von den Scans: Sender mit `--mic`/`--mic-file` schicken Audio-Stuecke
(16 kHz mono 16 bit PCM, 250 ms) per `POST /api/comms/audio`; `fleet_server.py` reicht alles unter
`/api/comms` an `fleet.comms.hub.CommsHub` weiter (Andockstelle: `self.comms`, Feld `comms` in
`/api/state`, SSE `event: comms`). Spracherkennung austauschbar wie Quellen/Engines:
`fleet/comms/transcribers/__init__.py` (`TRANSCRIBERS`), Schnittstelle `fleet/comms/transcribers/base.py`.
Tastatur: `fleet/comms/keys.py` ist der gemeinsame Leser fuer Sprechtaste und Sim-Steuerung.

## Erweiterungen spaeter

- Neue Hardware (anderer Lidar, IMU): neue Quelle, gleicher `kind` -> Server unveraendert.
- Neues Kartenverfahren (z.B. 3D-SLAM): neue Engine, `--engines 2d,meins`.
- Dashboard waehlt Ansichten aus `state.engines[].view`.
