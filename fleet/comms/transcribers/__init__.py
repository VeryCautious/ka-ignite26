"""Austauschbare Spracherkennung fuer den Funk (Server-Seite).

fleet/comms/hub.py kennt nur diese Registry und die Schnittstelle in base.Transcriber.
Neues Verfahren = neue Datei + ein Eintrag hier. Alle Backends laufen OFFLINE auf dem Server;
fehlt ein Paket oder Modell, meldet load() das mit Installationshinweis und der Server laeuft
ohne Transkription weiter.

    py -3.13 fleet_server.py --transcriber vosk --transcriber-model models\\vosk-model-small-de-0.15
    py -3.13 fleet_server.py --transcriber whisper --transcriber-model small
    py -3.13 fleet_server.py --transcriber windows            # Windows-Spracherkennung (System.Speech)

Name -> "modul:Klasse" (Import erst bei Benutzung: der Server braucht keines der Pakete).
"""
import importlib

TRANSCRIBERS = {
    "none":    "fleet.comms.transcribers.base:NoTranscriber",           # keine Transkription (Standard)
    "fake":    "fleet.comms.transcribers.base:FakeTranscriber",         # Test: fester Text, keine Abhaengigkeit
    "vosk":    "fleet.comms.transcribers.vosk_stt:VoskTranscriber",     # Vosk/Kaldi, leicht, vosk-model-small-de
    "whisper": "fleet.comms.transcribers.whisper_stt:WhisperTranscriber",  # faster-whisper oder openai-whisper
    "windows": "fleet.comms.transcribers.windows_stt:WindowsTranscriber",  # System.Speech (Windows/WSL), ohne pip
}
DEFAULT_TRANSCRIBER = "none"


def load_transcriber(name):
    """Name -> Klasse (Unterklasse von base.Transcriber). KeyError bei unbekanntem Namen."""
    mod, cls = TRANSCRIBERS[name].split(":")
    return getattr(importlib.import_module(mod), cls)
