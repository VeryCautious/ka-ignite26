"""Whisper - deutlich genauer als Vosk, braucht mehr Rechenzeit (CPU geht, GPU optional). Offline.

Bevorzugt faster-whisper (CTranslate2, int8 auf CPU), sonst openai-whisper (PyTorch).
Installation (einmalig, mit Internet):
    py -3.13 -m pip install faster-whisper
    Modell beim ersten Start laden lassen (landet im Hugging-Face-Cache) ODER vorab herunterladen und
    den Ordner angeben. Fuer den Einsatz ohne Internet danach:  set HF_HUB_OFFLINE=1
Start:
    py -3.13 fleet_server.py --transcriber whisper                         # Modell "small"
    py -3.13 fleet_server.py --transcriber whisper --transcriber-model base   # schneller, ungenauer
    py -3.13 fleet_server.py --transcriber whisper --transcriber-model D:\\modelle\\faster-whisper-small
Richtwerte CPU (int8): base ~0,3x Echtzeit, small ~1x, medium ~3x - fuer kurze Funksprueche reicht small.
"""
from fleet.comms.transcribers.base import Transcriber, TranscriberUnavailable

HINT = "py -3.13 -m pip install faster-whisper   (alternativ: py -3.13 -m pip install openai-whisper)"


def _float_audio(pcm16, rate):
    import numpy as np

    x = np.frombuffer(bytes(pcm16[: len(pcm16) // 2 * 2]), dtype="<i2").astype(np.float32) / 32768.0
    if rate != 16000 and len(x):
        n = int(round(len(x) * 16000 / rate))
        x = np.interp(np.arange(n) * (rate / 16000), np.arange(len(x)), x).astype(np.float32)
    return x


class WhisperTranscriber(Transcriber):
    name = "whisper"
    title = "Whisper"

    def load(self):
        name = self.model or "small"
        self.model = name
        try:
            from faster_whisper import WhisperModel
            device = self.options.get("device") or "cpu"
            self.impl = "faster-whisper"
            self.mdl = WhisperModel(name, device=device, compute_type="int8" if device == "cpu" else "float16")
            return
        except ImportError:
            pass
        except Exception as e:
            raise TranscriberUnavailable(f"faster-whisper: Modell '{name}' nicht ladbar ({type(e).__name__}: {e}). "
                                         "Ohne Internet: Modell vorab laden und Ordner angeben, HF_HUB_OFFLINE=1")
        try:
            import whisper
        except Exception as e:
            raise TranscriberUnavailable(f"weder 'faster-whisper' noch 'openai-whisper' installiert ({e}). {HINT}")
        try:
            self.impl = "openai-whisper"
            self.mdl = whisper.load_model(name)
        except Exception as e:
            raise TranscriberUnavailable(f"openai-whisper: Modell '{name}' nicht ladbar ({type(e).__name__}: {e})")

    def describe(self):
        return f"Whisper ({getattr(self, 'impl', '?')}, {self.model})"

    def transcribe(self, pcm16, rate):
        x = _float_audio(pcm16, rate)
        if self.impl == "faster-whisper":
            segs, info = self.mdl.transcribe(x, language=self.language, beam_size=5, vad_filter=True)
            segs = [{"start": round(s.start, 2), "end": round(s.end, 2), "text": s.text.strip()} for s in segs]
            lang = getattr(info, "language", self.language)
        else:
            r = self.mdl.transcribe(x, language=self.language, fp16=False)
            segs = [{"start": round(s["start"], 2), "end": round(s["end"], 2), "text": s["text"].strip()}
                    for s in r.get("segments", [])]
            lang = r.get("language", self.language)
        return {"text": " ".join(s["text"] for s in segs if s["text"]).strip(), "language": lang, "segments": segs}
