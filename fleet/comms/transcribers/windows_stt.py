"""Windows-Spracherkennung (System.Speech, Diktat) - offline, ohne pip-Paket.

Nutzt die in Windows eingebaute Desktop-Spracherkennung ueber PowerShell (laeuft unter Windows und
aus WSL heraus ueber powershell.exe). Voraussetzung: Erkenner fuer die Sprache installiert
(Windows-Einstellungen > Zeit und Sprache > Sprache > Deutsch > Spracherkennung); pruefen mit
    powershell -c "Add-Type -A System.Speech; [System.Speech.Recognition.SpeechRecognitionEngine]::InstalledRecognizers()"
Genauigkeit deutlich unter Whisper (allgemeines Diktat, keine Funk-Fachbegriffe), dafuer sofort verfuegbar.

    py -3.13 fleet_server.py --transcriber windows
"""
import base64
import os
import shutil
import subprocess
import tempfile

from fleet.comms import audio
from fleet.comms.transcribers.base import Transcriber, TranscriberUnavailable

CULTURES = {"de": "de-DE", "en": "en-US", "fr": "fr-FR", "es": "es-ES", "it": "it-IT"}

_SCRIPT = r"""
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Add-Type -AssemblyName System.Speech
$inv = [System.Globalization.CultureInfo]::InvariantCulture
$r = New-Object System.Speech.Recognition.SpeechRecognitionEngine((New-Object System.Globalization.CultureInfo('__CULTURE__')))
$r.LoadGrammar((New-Object System.Speech.Recognition.DictationGrammar))
$r.SetInputToWaveFile('__WAV__')
while ($true) {
  try { $res = $r.Recognize() } catch { break }
  if ($res -eq $null) { break }
  $a = $res.Audio.AudioPosition.TotalSeconds
  $b = $a + $res.Audio.Duration.TotalSeconds
  Write-Output ([string]::Format($inv, "{0:F2}`t{1:F2}`t{2}", $a, $b, $res.Text))
}
$r.Dispose()
"""

_LIST = r"""
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Add-Type -AssemblyName System.Speech
[System.Speech.Recognition.SpeechRecognitionEngine]::InstalledRecognizers() | ForEach-Object { $_.Culture.Name }
"""


def _is_wsl():
    try:
        with open("/proc/version") as f:
            return "microsoft" in f.read().lower()
    except OSError:
        return False


def _powershell():
    if os.name == "nt":
        return shutil.which("powershell") or shutil.which("powershell.exe")
    if _is_wsl():
        return shutil.which("powershell.exe")
    return None


def _run(ps, script, timeout):
    enc = base64.b64encode(script.encode("utf-16-le")).decode()
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    r = subprocess.run([ps, "-NoProfile", "-NonInteractive", "-EncodedCommand", enc], capture_output=True,
                       timeout=timeout, creationflags=flags)
    return r.returncode, r.stdout.decode("utf-8", "replace"), r.stderr.decode("utf-8", "replace")


def _win_path(path):
    if os.name == "nt":
        return path
    return subprocess.run(["wslpath", "-w", path], capture_output=True, text=True, check=True).stdout.strip()


class WindowsTranscriber(Transcriber):
    name = "windows"
    title = "Windows-Spracherkennung"

    def load(self):
        self.ps = _powershell()
        if not self.ps:
            raise TranscriberUnavailable("nur unter Windows (oder WSL mit powershell.exe) verfuegbar")
        self.culture = CULTURES.get(self.language, self.language if "-" in self.language else "de-DE")
        try:
            code, out, err = _run(self.ps, _LIST, 60)
        except (OSError, subprocess.SubprocessError) as e:
            raise TranscriberUnavailable(f"PowerShell nicht startbar: {e}")
        have = [ln.strip() for ln in out.splitlines() if ln.strip()]
        if self.culture not in have:
            raise TranscriberUnavailable(f"kein Windows-Spracherkenner fuer {self.culture} installiert "
                                         f"(vorhanden: {', '.join(have) or 'keiner'}); Windows-Einstellungen > "
                                         "Zeit und Sprache > Sprache > Spracherkennung")
        self.model = self.culture

    def transcribe(self, pcm16, rate):
        fd, path = tempfile.mkstemp(prefix="funk_", suffix=".wav")
        os.close(fd)
        try:
            audio.write_wav(path, pcm16, rate)
            script = _SCRIPT.replace("__CULTURE__", self.culture).replace("__WAV__", _win_path(path).replace("'", "''"))
            dur = audio.duration_s(len(pcm16), rate)
            code, out, err = _run(self.ps, script, timeout=30 + 3 * dur)
            if code != 0:
                raise RuntimeError(f"PowerShell-Fehler {code}: {err.strip()[:300]}")
        finally:
            try:
                os.remove(path)
            except OSError:
                pass
        segs, base = [], 0.0
        for ln in out.splitlines():     # AudioPosition zaehlt ab dem Ende des vorigen Ergebnisses
            parts = ln.rstrip("\r").split("\t", 2)
            if len(parts) == 3:
                a, b = base + float(parts[0]), base + float(parts[1])
                base = b
                if parts[2].strip():
                    segs.append({"start": round(a, 2), "end": round(b, 2), "text": parts[2].strip()})
        return {"text": " ".join(s["text"] for s in segs).strip(), "language": self.language, "segments": segs}
