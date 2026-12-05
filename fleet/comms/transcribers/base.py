"""Schnittstelle der Spracherkennung (nur Standardbibliothek).

Ablauf im Server (eigener Thread, blockiert weder Engine noch HTTP):
    cls = load_transcriber(name)
    t = cls(model=args.transcriber_model, language="de")
    t.load()                                  # darf lange dauern (Modell laden); wirft TranscriberUnavailable
    for jeden fertigen Funkspruch:
        r = t.transcribe(pcm16_bytes, 16000)  # -> {"text": str, "language": "de", "segments": [...]?}

Regeln:
- pcm16_bytes: mono, 16 bit little-endian; rate i.d.R. 16000.
- "text" ohne fuehrende/abschliessende Leerzeichen, "" wenn nichts erkannt.
- "segments" optional: [{"start": s, "end": s, "text": str}, ...] relativ zum Anfang des Funkspruchs.
- transcribe() wird nur aus EINEM Thread aufgerufen; Ausnahmen faengt der Server (Status "fehler").
- Kein Cloud-Dienst als Standard: ein Online-Backend muss ausdruecklich gewaehlt werden und liest
  Zugangsdaten nur aus der Umgebung (nie im Code).
"""


class TranscriberUnavailable(Exception):
    """Paket/Modell fehlt - Text enthaelt den Installationshinweis."""


class Transcriber:
    name = "base"
    title = "Transkription"
    offline = True

    def __init__(self, model=None, language="de", **options):
        self.model = model
        self.language = (language or "de").lower()
        self.options = options

    def load(self):
        pass

    def transcribe(self, pcm16, rate):
        raise NotImplementedError

    def describe(self):
        return self.title + (f" ({self.model})" if self.model else "")


class NoTranscriber(Transcriber):
    name = "none"
    title = "keine"


class FakeTranscriber(Transcriber):
    """Fuer Tests und Vorfuehrung ohne Modell: liefert einen festen, nachpruefbaren Text."""
    name = "fake"
    title = "Test (fester Text)"

    def transcribe(self, pcm16, rate):
        from fleet.comms.audio import duration_s, level_dbfs

        dur = duration_s(len(pcm16), rate)
        text = self.model or f"Testtranskript {dur:.1f} s"
        return {"text": text.replace("{dur}", f"{dur:.1f}"), "language": self.language,
                "segments": [{"start": 0.0, "end": round(dur, 3), "text": text}],
                "level_dbfs": round(level_dbfs(pcm16), 1)}
