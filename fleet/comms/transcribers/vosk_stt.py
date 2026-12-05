"""Vosk (Kaldi) - leicht, schnell auf CPU, offline. Deutsches Modell vosk-model-small-de (~45 MB).

Installation (einmalig, mit Internet):
    py -3.13 -m pip install vosk
    Modell laden: https://alphacephei.com/vosk/models  ->  vosk-model-small-de-0.15.zip
    entpacken nach  models/vosk-model-small-de-0.15  (neben fleet_server.py)
Start:
    py -3.13 fleet_server.py --transcriber vosk                      # sucht models/vosk-model*-de*
    py -3.13 fleet_server.py --transcriber vosk --transcriber-model D:\\modelle\\vosk-model-de-0.21
"""
import glob
import json
import os

from fleet.comms.transcribers.base import Transcriber, TranscriberUnavailable

HERE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
HINT = ("py -3.13 -m pip install vosk; Modell vosk-model-small-de-0.15 von https://alphacephei.com/vosk/models "
        "nach models/ entpacken (oder --transcriber-model PFAD)")


def find_model(language="de"):
    env = os.environ.get("VOSK_MODEL")
    if env and os.path.isdir(env):
        return env
    for base in (os.path.join(HERE, "models"), os.path.join(os.getcwd(), "models")):
        hits = sorted(p for p in glob.glob(os.path.join(base, f"vosk-model*-{language}*")) if os.path.isdir(p))
        if hits:
            return hits[0]
    return None


class VoskTranscriber(Transcriber):
    name = "vosk"
    title = "Vosk"

    def load(self):
        try:
            import vosk
        except Exception as e:
            raise TranscriberUnavailable(f"Paket 'vosk' fehlt ({type(e).__name__}: {e}). Installieren: {HINT}")
        path = self.model or find_model(self.language)
        if not path or not os.path.isdir(path):
            raise TranscriberUnavailable(f"Vosk-Modell nicht gefunden ({path or 'models/vosk-model*-' + self.language + '*'}). {HINT}")
        vosk.SetLogLevel(-1)
        self.vosk = vosk
        self.mdl = vosk.Model(path)
        self.model = os.path.basename(os.path.normpath(path))

    def transcribe(self, pcm16, rate):
        rec = self.vosk.KaldiRecognizer(self.mdl, float(rate))
        rec.SetWords(True)
        step = int(rate) // 2 * 2      # 0,5 s je Aufruf
        parts = []
        for i in range(0, len(pcm16), step * 2):
            if rec.AcceptWaveform(bytes(pcm16[i:i + step * 2])):
                parts.append(json.loads(rec.Result()))
        parts.append(json.loads(rec.FinalResult()))
        text = " ".join(p.get("text", "") for p in parts if p.get("text")).strip()
        segs = [{"start": round(p["result"][0]["start"], 2), "end": round(p["result"][-1]["end"], 2), "text": p["text"]}
                for p in parts if p.get("result") and p.get("text")]
        return {"text": text, "language": self.language, "segments": segs}
