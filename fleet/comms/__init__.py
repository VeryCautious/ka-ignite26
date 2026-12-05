"""Funk / Sprechfunk zwischen Einsatzkraeften und Leitstelle (optional, Einzelheiten: COMMS.md).

    fleet.comms.audio        Audioformat (16 kHz mono 16-bit PCM), WAV lesen/schreiben, Pegel, Umtastung
    fleet.comms.client       Sender-Seite: Mikrofon (sounddevice, optional) bzw. WAV-Datei, PTT/VOX,
                             Stuecke per HTTP an den Server (eigener Thread, begrenzte Warteschlange)
    fleet.comms.keys         EIN Tastatur-Leser je Prozess fuer mehrere Abnehmer (Sim-Steuerung + Sprechtaste)
    fleet.comms.hub          Server-Seite: Funksprueche zusammensetzen, speichern, Live-Mithoeren, API /api/comms/*
    fleet.comms.transcribers austauschbare Spracherkennung (Registry TRANSCRIBERS: none, fake, vosk, whisper, windows)

Sender-Seite braucht nur die Standardbibliothek (+ sounddevice fuer ein echtes Mikrofon),
Server-Seite ebenso (+ das jeweilige Transkriptions-Paket).
"""
