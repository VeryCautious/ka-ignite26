"""Schnittstelle einer Karten-Engine fuer fleet_server.py.

Threads: process/reset_agent/agent_states/new_events/map_version/map_copy werden nur aus EINEM
Thread (dem Engine-Worker des Servers) aufgerufen. MapJob.build() laeuft im Karten-Thread und darf
nur auf die Kopie zugreifen, die map_copy() angelegt hat.

Kartenprodukte (MapJob.build() -> dict):
    {"json":  dict,        # Inhalt von GET /api/map?engine=<name> (JSON-serialisierbar);
                           # der Server ergaenzt "version", "engine", "engine_version", "t"
     "files": {"map.png": (bytes, "image/png"), ...},   # GET /api/<name>/<datei>; im JSON per
                           # "{base}/<datei>?v={version}" referenzieren - der Server ersetzt {base} und {version}
     "meta":  dict}        # kleine Zusammenfassung fuer /api/state ("engines"[i]["map"]) und SSE "map"
"""


class Engine:
    name = "base"              # URL-Name, = Registry-Name
    title = "Engine"           # Anzeige im Dashboard
    kinds = ("scan2d",)        # welche Scan-Arten sie verarbeitet
    view = "2d"                # Ansicht im Dashboard: "2d" (Draufsicht) oder "3d" (Punktwolke)

    def __init__(self, **options):
        self.options = options

    def process(self, scan):
        """Ein fleet.protocol.Scan. Darf Scans ignorieren, die ihr nichts nuetzen."""
        raise NotImplementedError

    def reset_agent(self, name):
        """Einsatzkraft vergessen (Sender neu gestartet); die Karte bleibt."""

    def agent_states(self):
        """-> {name: {"pose": [x, y, theta] oder None, "state": str}} (weitere Schluessel erlaubt).
        Zustaende der 2D-Engine: WARTET / VERFOLGT / UNSICHER."""
        return {}

    def new_events(self):
        """Neue Ereignisse seit dem letzten Aufruf: Liste (t, text)."""
        return []

    def map_version(self):
        """Steigt, wenn sich die Karte geaendert hat (int)."""
        return 0

    def map_copy(self):
        """Schnappschuss fuer den Karten-Thread (schnell, im Engine-Thread) -> MapJob."""
        raise NotImplementedError


class MapJob:
    version = 0                # Engine-Kartenversion der Kopie

    def build(self):
        raise NotImplementedError
