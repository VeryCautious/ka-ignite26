"""Schnittstelle einer Datenquelle fuer fleet_client.py (nur Standardbibliothek).

Ablauf im Sender:
    cls = load_source(args.source)          # Unterkommando
    cls.add_args(parser)                    # eigene Kommandozeilen-Optionen
    src = cls(args)
    sender = Sender(..., kind=src.kind, meta=src.meta())
    src.start()
    while not src.finished():
        for rev in src.poll():              # neue Umdrehungen seit dem letzten Aufruf
            sender.put(rev)
        src.on_reply(sender.last_reply)     # letzte Server-Antwort (Pose, Zustand, ...)
        Statuszeile: sender.status() + " | " + src.status()
        time.sleep(src.poll_interval)
    src.close()

Regeln:
- poll() blockiert hoechstens kurz (< 50 ms) und gibt eine Liste fleet.protocol.Revolution zurueck.
- t_end ist streng steigend auf der Uhr der Quelle (monoton, beliebige Epoche).
- Echtzeit: die Quelle selbst sorgt fuer das richtige Tempo (Hardware von sich aus, Replay/Sim per Uhr).
- KeyboardInterrupt wird vom Sender behandelt; close() muss danach trotzdem aufraeumen.
"""


class Source:
    kind = "scan2d"          # oder "scan3d"
    name = "base"            # = Registry-Name, wird als "source" mitgeschickt
    sim = False              # True fuer simulierte Daten
    poll_interval = 0.01     # s Pause zwischen poll()-Aufrufen im Sender

    @classmethod
    def add_args(cls, parser):
        """Eigene argparse-Optionen ergaenzen (Unterparser des Unterkommandos)."""

    def __init__(self, args):
        self.args = args

    def meta(self):
        """Zusaetzliche Kopf-Felder fuer jede Nachricht (z.B. {"mount": {...}, "world": "office"})."""
        return {}

    def start(self):
        pass

    def poll(self):
        return []

    def finished(self):
        return False

    def on_reply(self, reply):
        """Letzte Antwort des Servers (dict, evtl. leer): ok, state, pose, others_truth, ..."""

    def status(self):
        """Kurzer Zusatz fuer die Statuszeile."""
        return ""

    def close(self):
        pass
