#!/usr/bin/env python3
"""Test fuer den Funk (fleet/comms) - ohne Mikrofon, ohne Lidar (~30 s).

  1. Bausteine: Audioformat/WAV, Umtastung, VOX-Erkennung, Stueckelung, Warteschlange (Ende nie
     verworfen), gemeinsamer Tastatur-Leser, Registry der Transkription (fehlende Pakete -> klare Meldung)
  2. Ende-zu-Ende: Server (--transcriber fake) auf freiem Port; Sender `live --fake <Aufnahme>
     --mic-file <WAV>` schickt einen Funkspruch. Geprueft: Funkspruch bitgenau (Liste, WAV-Abruf, Datei
     auf der Platte, Live-Abruf), "spricht gerade" im Zustand, Ereignis im Protokoll, SSE "comms",
     Fake-Transkript in /api/comms
  3. Fehlerfaelle: falscher Name, zu gross, ungerade Laenge, falsche Rate, unbekannte ID, Name belegt
     (409), Ratenbegrenzung (429), Luecke wird Stille, fehlende Ende-Markierung (Zeitueberschreitung)
  4. Falls verfuegbar (Windows/WSL mit deutscher Stimme + deutschem Spracherkenner): echter Satz per
     Windows-Sprachausgabe, Transkription mit --transcriber windows

    python3 test_comms.py                  # WSL/Linux
    py -3.13 test_comms.py                 # Windows
    python3 test_comms.py --no-real        # Schritt 4 auslassen
"""
import argparse
import base64
import http.client
import json
import os
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from fleet.comms import audio, client as cc, keys  # noqa: E402
from fleet.comms.transcribers import TRANSCRIBERS, load_transcriber  # noqa: E402
from fleet.comms.transcribers.base import TranscriberUnavailable  # noqa: E402

TABLE = os.path.join(HERE, "captures", "scan_20261204_210651.csv")
SENTENCE = "Trupp A an Einsatzleitung. Erdgeschoss ist abgesucht, keine Personen gefunden. Wir gehen ins erste Obergeschoss."

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(f"  [{'OK ' if ok else 'FEHLER'}] {name}" + (f"  ({detail})" if detail else ""), flush=True)
    return ok


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def get(base, path, timeout=5.0):
    with urllib.request.urlopen(base + path, timeout=timeout) as r:
        return r.status, r.read(), r.headers.get("Content-Type", "")


def get_json(base, path, timeout=5.0):
    return json.loads(get(base, path, timeout)[1])


def post_audio(base, body, timeout=5.0, **qs):
    from urllib.parse import urlencode
    req = urllib.request.Request(base + "/api/comms/audio?" + urlencode(qs), data=body, method="POST",
                                 headers={"Content-Type": "application/octet-stream"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read() or b"{}")
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


def wait_until(fn, timeout, step=0.1):
    t0 = time.time()
    while time.time() - t0 < timeout:
        v = fn()
        if v:
            return v
        time.sleep(step)
    return None


def start_server(py, port, tmp, transcriber, model=None, log_name="server.log"):
    log = open(os.path.join(tmp, log_name), "w")
    cmd = [py, os.path.join(HERE, "fleet_server.py"), "--host", "127.0.0.1", "--port", str(port), "--engines", "2d",
           "--status", "0", "--transcriber", transcriber, "--comms-dir", os.path.join(tmp, "comms")]
    if model:
        cmd += ["--transcriber-model", model]
    p = subprocess.Popen(cmd, cwd=HERE, stdout=log, stderr=subprocess.STDOUT)
    base = f"http://127.0.0.1:{port}"
    ok = wait_until(lambda: _alive(base), 30, 0.2)
    if not ok:
        p.kill()
        raise SystemExit(f"Server startet nicht, siehe {log.name}")
    return p, base


def _alive(base):
    try:
        get(base, "/api/comms/state", 1.0)
        return True
    except Exception:
        return False


# --- 1. Bausteine ------------------------------------------------------------------------------
class FakeSink:
    def __init__(self):
        self.chunks = []

    def put(self, c):
        self.chunks.append(c)


class FakeKeyboard:
    pending = []

    def __init__(self):
        self.active, self.reason = False, ""

    def start(self):
        self.active = True
        return True

    def read(self):
        out, FakeKeyboard.pending = FakeKeyboard.pending, []
        return out

    def close(self):
        self.active = False


def units(tmp):
    print("1. Bausteine", flush=True)
    pcm = audio.synth_speechlike(1.0, seed=3)
    path = os.path.join(tmp, "u.wav")
    audio.write_wav(path, pcm)
    check("WAV schreiben/lesen bitgenau", audio.read_wav(path) == pcm)
    # Stereo 44,1 kHz 16 bit -> 16 kHz mono
    st = os.path.join(tmp, "st.wav")
    with wave.open(st, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(44100)
        w.writeframes(audio.to_bytes(audio.samples(audio.resample(pcm, 16000, 44100))) * 1)
    # (Mono-Daten als Stereo interpretiert = halbe Laenge; es geht um Format und Laenge)
    conv = audio.read_wav(st)
    exp = round(audio.duration_s(len(audio.resample(pcm, 16000, 44100)), 44100) / 2 * 16000)
    check("WAV-Umwandlung Stereo/44,1 kHz -> 16 kHz mono", abs(len(conv) // 2 - exp) <= 2, f"{len(conv) // 2} Samples")
    r = audio.Resampler(48000)
    out = b"".join(r.feed(bytes(960 * 2)) for _ in range(50))
    check("fortlaufende Umtastung 48 -> 16 kHz", abs(len(out) // 2 - 16000) <= 2, f"{len(out) // 2} Samples")
    check("Pegel: Stille / Signal", audio.level_dbfs(bytes(640)) < -90 and -30 < audio.level_dbfs(pcm) < 0,
          f"{audio.level_dbfs(pcm):.1f} dBFS")

    # Stueckelung
    sink = FakeSink()
    tx = cc.Transmitter(sink, chunk_ms=250)
    tx.begin("file")
    data = audio.synth_speechlike(1.13, seed=4)
    for i in range(0, len(data), 640):
        tx.feed(data[i:i + 640])
    tx.end()
    offs = [c["off"] for c in sink.chunks]
    check("Stueckelung: 250-ms-Stuecke, fortlaufende Offsets, Ende-Markierung zuletzt",
          b"".join(c["pcm"] for c in sink.chunks) == data and offs == [i * 4000 for i in range(len(offs))]
          and [c["end"] for c in sink.chunks] == [False] * (len(offs) - 1) + [True]
          and len({c["tx"] for c in sink.chunks}) == 1, f"{len(offs)} Stuecke")

    # VOX: Rauschen - Sprache - Rauschen -> genau ein Funkspruch mit Vor- und Nachlauf
    import random
    rnd = random.Random(5)
    noise = audio.to_bytes(audio.samples(b"".join(
        int(rnd.gauss(0, 30)).to_bytes(2, "little", signed=True) for _ in range(16000 * 3))))
    speech = audio.synth_speechlike(1.5, seed=6)
    sig = noise[:32000] + speech + noise[32000:80000]
    sink = FakeSink()
    tx = cc.Transmitter(sink)
    gate = cc.VoxGate()
    for i in range(0, len(sig), cc.FRAME_BYTES):
        ev, d = gate.process(sig[i:i + cc.FRAME_BYTES])
        if ev == "open":
            tx.begin("vox", d)
        elif ev == "data":
            tx.feed(d)
        elif ev == "close":
            tx.feed(d)
            tx.end()
    txs = {c["tx"] for c in sink.chunks}
    dur = sum(len(c["pcm"]) for c in sink.chunks) / 32000
    first = sink.chunks[0]["pcm"] if sink.chunks else b""
    check("VOX: ein Funkspruch, Vorlauf vor dem Einsatz, Nachlauf danach", tx.count == 1 and len(txs) == 1
          and 1.5 + 0.6 <= dur <= 1.5 + 0.8 + 0.4 and audio.level_dbfs(first[:3200]) < -50,
          f"{tx.count} Funkspruch, {dur:.2f} s, Schwelle {gate.threshold:.0f} dBFS")

    # Warteschlange: Ende-Markierung wird nie verworfen
    snd = cc.ChunkSender("http://127.0.0.1:9", "T", "s", max_queue=3)
    snd._stop = True          # Thread beendet sich, wir pruefen nur die Schlange
    with snd.cv:
        snd.cv.notify()
    snd._thread.join(1.0)
    for i in range(6):
        snd.put({"tx": "a", "seq": i, "off": i, "rate": 16000, "mode": "ptt", "end": i == 5, "pcm": b""})
    check("Warteschlange begrenzt, aelteste verworfen, Ende bleibt",
          [c["seq"] for c in snd.q] == [3, 4, 5] and snd.dropped == 3)

    # Gemeinsamer Tastatur-Leser
    hub = keys.KeyHub(keyboard_cls=FakeKeyboard)
    funk, sim = hub.view(claim="fFvV"), hub.view()
    ok = funk.start() and sim.start()
    FakeKeyboard.pending = ["w", "f", "a", "F", " ", "v"]
    got_sim, got_funk = sim.read(), funk.read()
    check("Tastatur: ein Leser, F/V an den Funk, Rest an die Sim",
          ok and got_funk == ["f", "F", "v"] and got_sim == ["w", "a", " "], f"Funk {got_funk}, Sim {got_sim}")
    funk.close()
    sim.close()
    check("Tastatur: echter Leser geschlossen, wenn alle Sichten zu sind", hub.kb is None)

    # Registry
    t = load_transcriber("fake")(model="Probe {dur}")
    t.load()
    r = t.transcribe(audio.synth_speechlike(2.0), 16000)
    check("Transkription 'fake' liefert Text", r["text"] == "Probe 2.0" and r["language"] == "de")
    for name in ("vosk", "whisper"):
        try:
            b = load_transcriber(name)(language="de")
            b.load()
            check(f"Transkription '{name}' installiert und geladen", True, b.describe())
        except TranscriberUnavailable as e:
            check(f"Transkription '{name}' fehlt -> klare Meldung mit Installationshinweis", "pip install" in str(e),
                  str(e)[:90])
    check("Registry vollstaendig", set(TRANSCRIBERS) >= {"none", "fake", "vosk", "whisper", "windows"})


# --- 2./3. Ende-zu-Ende -------------------------------------------------------------------------
class LiveListener(threading.Thread):
    def __init__(self, base):
        super().__init__(daemon=True)
        self.base = base
        self.chunks = []
        self.stop = False
        self.since = get_json(base, "/api/comms/live")["next"]

    def run(self):
        while not self.stop:
            try:
                r = get_json(self.base, f"/api/comms/live?since={self.since}&wait=1.0", timeout=5)
            except Exception:
                time.sleep(0.2)
                continue
            self.chunks += r["chunks"]
            self.since = r["next"]


class Watcher(threading.Thread):
    """/api/state abfragen: wann wurde wer als 'spricht' gemeldet."""

    def __init__(self, base):
        super().__init__(daemon=True)
        self.base, self.stop, self.speaking = base, False, set()

    def run(self):
        while not self.stop:
            try:
                s = get_json(self.base, "/api/state", 2)
                for sp in s.get("comms", {}).get("speaking", []):
                    self.speaking.add(sp["agent"])
            except Exception:
                pass
            time.sleep(0.15)


def read_sse(port, seconds, out):
    try:
        c = http.client.HTTPConnection("127.0.0.1", port, timeout=seconds + 2)
        c.request("GET", "/api/stream?hz=5")
        r = c.getresponse()
        t0 = time.time()
        buf = b""
        while time.time() - t0 < seconds:
            buf += r.fp.read1(65536) if hasattr(r.fp, "read1") else r.read(4096)
            end = 0
            for m in re.finditer(rb"event: comms\ndata: (.*?)\n\n", buf):
                out.append(json.loads(m.group(1)))
                end = m.end()
            buf = buf[end:][-200000:]
        c.close()
    except Exception as e:
        out.append({"error": str(e)})


def e2e(py, tmp):
    print("2. Ende-zu-Ende (Sender --mic-file -> Server -> Liste/WAV/Live/Transkript)", flush=True)
    port = free_port()
    srv, base = start_server(py, port, tmp, "fake", model="Testfunkspruch {dur} s")
    try:
        wav_path = os.path.join(tmp, "funk.wav")
        pcm = audio.synth_speechlike(3.37, seed=11)
        audio.write_wav(wav_path, pcm)
        wait_until(lambda: get_json(base, "/api/comms")["transcriber"]["status"] == "bereit", 10)
        live, watch = LiveListener(base), Watcher(base)
        live.start()
        watch.start()
        sse = []
        th_sse = threading.Thread(target=read_sse, args=(port, 9.0, sse), daemon=True)
        th_sse.start()
        cmd = [py, os.path.join(HERE, "fleet_client.py"), "live", "--fake", TABLE, "--name", "Funk1", "--duration", "8",
               "--server", base, "--quiet", "--mic-file", wav_path, "--mic-file-delay", "0.5"]
        t0 = time.time()
        pc = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True, timeout=60)
        check("Sender mit --mic-file laeuft durch", pc.returncode == 0, f"{time.time() - t0:.1f} s, rc {pc.returncode}"
              + ("" if pc.returncode == 0 else " " + pc.stdout[-400:] + pc.stderr[-400:]))
        check("Sender meldet den Funk", "Funk: Datei funk.wav" in pc.stdout)
        item = wait_until(lambda: next((i for i in get_json(base, "/api/comms")["items"]
                                        if i["agent"] == "Funk1" and i["transcript_status"] == "fertig"), None), 10)
        live.stop = watch.stop = True
        th_sse.join(12)
        check("Funkspruch in /api/comms, fertig, mit Ende-Markierung", item and item["status"] == "fertig"
              and item["end_reason"] == "ende" and not item["incomplete"], json.dumps(item)[:160] if item else "fehlt")
        if not item:
            return
        check("Dauer stimmt", abs(item["duration_s"] - 3.37) < 0.011, f"{item['duration_s']} s")
        st, body, ctype = get(base, item["url"])
        with wave.open(__import__("io").BytesIO(body)) as w:
            got = w.readframes(w.getnframes())
            fmt = (w.getnchannels(), w.getsampwidth(), w.getframerate())
        check("WAV-Abruf: 16 kHz mono 16 bit, bitgenau", st == 200 and "audio/wav" in ctype and fmt == (1, 2, 16000)
              and got == pcm, f"{len(got)} von {len(pcm)} Bytes")
        f = os.path.join(tmp, "comms", *item["file"].split("/")) if item.get("file") else None
        check("Datei unter comms/<datum>/ gespeichert, bitgenau", f and os.path.exists(f) and audio.read_wav(f) == pcm,
              item.get("file"))
        idx = os.path.join(os.path.dirname(f), "index.jsonl") if f else ""
        lines = [json.loads(x) for x in open(idx, encoding="utf-8")] if os.path.exists(idx) else []
        check("index.jsonl mit Eintrag und Transkript", any(x.get("transcript") for x in lines), f"{len(lines)} Zeilen")
        mine = [c for c in live.chunks if c["id"] == item["id"]]
        buf = bytearray()
        for c in sorted(mine, key=lambda c: c["n"]):
            d = base64.b64decode(c["pcm"])
            buf[c["off"] * 2:c["off"] * 2 + len(d)] = d
        check("Live-Abruf liefert alle Stuecke (bitgenau, mit Ende)", bytes(buf) == pcm and mine and mine[-1]["end"],
              f"{len(mine)} Stuecke")
        check("'spricht gerade' im Zustand gemeldet", "Funk1" in watch.speaking)
        exp = "Testfunkspruch 3.4 s"
        check("Fake-Transkript in /api/comms", item["transcript"] == exp, repr(item["transcript"]))
        ev = [e["text"] for e in get_json(base, "/api/state")["events"]]
        check("Ereignis 'Funk1: Funkspruch 3,4 s'", "Funk1: Funkspruch 3,4 s" in ev, "; ".join(ev[-3:]))
        check("Transkript im Ereignisprotokoll", f'Funk1 (Funk): "{exp}"' in ev)
        check("SSE-Ereignis 'comms'", any(s.get("count", 0) >= 1 for s in sse), f"{len(sse)} Ereignisse")
        one = get_json(base, f"/api/comms/{item['id']}")
        check("Einzelabruf mit Segmenten", one.get("segments") and one["id"] == item["id"])
        errors(base)
    finally:
        srv.terminate()
        try:
            srv.wait(5)
        except subprocess.TimeoutExpired:
            srv.kill()


def errors(base):
    print("3. Fehlerfaelle", flush=True)
    ok = dict(session="e1", tx="t1", seq=0, off=0, rate=16000)
    st, r = post_audio(base, b"\0\0" * 100, **{**ok, "agent": "Trupp A!"})
    check("falscher Name -> 400", st == 400, r.get("error"))
    st, r = post_audio(base, b"\0" * (64 * 1024 + 2), agent="E1", **ok)
    check("Stueck zu gross -> 413", st == 413, r.get("error"))
    st, r = post_audio(base, b"\0" * 101, agent="E1", **ok)
    check("ungerade Laenge -> 400", st == 400, r.get("error"))
    st, r = post_audio(base, b"\0\0", agent="E1", **{**ok, "rate": 12345})
    check("falsche Rate -> 400", st == 400, r.get("error"))
    st, r = post_audio(base, b"\0\0", agent="E1", **{**ok, "tx": "x/../y"})
    check("falsche Funkspruch-ID -> 400", st == 400, r.get("error"))
    st, r = post_audio(base, b"\0\0", agent="E1", **{**ok, "off": 16000 * 200})
    check("zu langer Funkspruch -> 413", st == 413, r.get("error"))
    try:
        get(base, "/api/comms/9999.wav")
        check("unbekannte ID -> 404", False)
    except urllib.error.HTTPError as e:
        check("unbekannte ID -> 404", e.code == 404)
    # Name belegt
    st1, _ = post_audio(base, b"\1\0" * 4000, agent="E2", session="A", tx="aa", seq=0, off=0, rate=16000)
    st2, r = post_audio(base, b"\1\0" * 4000, agent="E2", session="B", tx="bb", seq=0, off=0, rate=16000)
    check("zweiter Sender mit gleichem Namen -> 409", st1 == 200 and st2 == 409, r.get("error"))
    post_audio(base, b"", agent="E2", session="A", tx="aa", seq=1, off=4000, rate=16000, end=1)
    # Ratenbegrenzung: viel schneller als Echtzeit
    codes = []
    for i in range(12):
        st, r = post_audio(base, b"\1\0" * 32000, agent="E3", session="R", tx="rr", seq=i, off=i * 32000, rate=16000)
        codes.append(st)
    check("mehr als Echtzeit -> 429", 429 in codes and codes[0] == 200, "".join("." if c == 200 else "x" for c in codes))
    post_audio(base, b"", agent="E3", session="R", tx="rr", seq=99, off=0, rate=16000, end=1)
    # Luecke (verworfenes Stueck) -> Stille, Laenge stimmt
    a, b = b"\x10\x00" * 4000, b"\x20\x00" * 4000
    post_audio(base, a, agent="E4", session="G", tx="gg", seq=0, off=0, rate=16000)
    st, r = post_audio(base, b, agent="E4", session="G", tx="gg", seq=2, off=8000, rate=16000, end=1)
    item = wait_until(lambda: next((i for i in get_json(base, "/api/comms")["items"] if i["agent"] == "E4"), None), 3)
    body = get(base, item["url"])[1] if item else b""
    with wave.open(__import__("io").BytesIO(body)) as w:
        got = w.readframes(w.getnframes())
    check("Luecke wird mit Stille gefuellt", got == a + bytes(8000) + b and item["gaps_s"] == 0.25,
          f"{item and item['duration_s']} s, Luecke {item and item['gaps_s']} s")
    # keine Ende-Markierung -> nach Zeitueberschreitung beendet
    post_audio(base, b"\x05\x00" * 8000, agent="E5", session="T", tx="tt", seq=0, off=0, rate=16000)
    s = get_json(base, "/api/state")
    check("'spricht gerade' waehrend des Funkspruchs", any(x["agent"] == "E5" for x in s["comms"]["speaking"]))
    item = wait_until(lambda: next((i for i in get_json(base, "/api/comms")["items"]
                                    if i["agent"] == "E5" and i["status"] == "fertig"), None), 8)
    ev = [e["text"] for e in get_json(base, "/api/state")["events"]]
    check("ohne Ende-Markierung: nach Zeitueberschreitung 'unterbrochen'", item and item["incomplete"]
          and any(t.startswith("E5: Funkspruch 0,5 s (unterbrochen") for t in ev))


# --- 4. echtes Backend (falls vorhanden) ----------------------------------------------------------
def real_backend(py, tmp):
    from fleet.comms.transcribers import windows_stt as ws
    ps = ws._powershell()
    if not ps:
        print("4. Echtes Backend: uebersprungen (kein Windows/PowerShell)", flush=True)
        return
    try:
        t = load_transcriber("windows")(language="de")
        t.load()
    except TranscriberUnavailable as e:
        print(f"4. Echtes Backend: uebersprungen ({e})", flush=True)
        return
    print("4. Echtes Backend: Windows-Sprachausgabe (deutsch) -> Funk -> --transcriber windows", flush=True)
    wav = os.path.join(tmp, "satz.wav")
    script = (
        "Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
        "$v = $s.GetInstalledVoices() | Where-Object { $_.VoiceInfo.Culture.Name -eq 'de-DE' } | Select-Object -First 1; "
        "if ($v -eq $null) { exit 3 }; $s.SelectVoice($v.VoiceInfo.Name); "
        "$f = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(16000, "
        "[System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono); "
        f"$s.SetOutputToWaveFile('{ws._win_path(tmp)}\\satz.wav', $f); $s.Speak('{SENTENCE}'); $s.Dispose()")
    code, out, err = ws._run(ps, script, 60)
    if code != 0 or not os.path.exists(wav):
        print(f"   uebersprungen: keine deutsche Stimme ({code} {err.strip()[:100]})", flush=True)
        return
    port = free_port()
    srv, base = start_server(py, port, tmp, "windows", log_name="server_real.log")
    try:
        ready = wait_until(lambda: get_json(base, "/api/comms")["transcriber"]["status"] in ("bereit", "fehlt", "fehler"), 60)
        check("Backend 'windows' im Server geladen", ready and get_json(base, "/api/comms")["transcriber"]["status"] == "bereit")
        cmd = [py, os.path.join(HERE, "fleet_client.py"), "live", "--fake", TABLE, "--name", "Trupp-A",
               "--duration", "13", "--server", base, "--quiet", "--mic-file", wav, "--mic-file-delay", "0.3"]
        subprocess.run(cmd, cwd=HERE, capture_output=True, text=True, timeout=60)
        item = wait_until(lambda: next((i for i in get_json(base, "/api/comms")["items"]
                                        if i["transcript_status"] in ("fertig", "fehler")), None), 40)
        text = (item or {}).get("transcript") or ""
        words = [w for w in ("Einsatzleitung", "abgesucht", "Personen", "gefunden", "Obergeschoss") if w.lower() in text.lower()]
        check("echter deutscher Satz transkribiert (Windows-Spracherkennung)", len(words) >= 2,
              f"{len(words)}/5 Schluesselwoerter: \"{text}\"")
    finally:
        srv.terminate()
        try:
            srv.wait(5)
        except subprocess.TimeoutExpired:
            srv.kill()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-real", action="store_true", help="kein Test mit echtem Spracherkenner")
    ap.add_argument("--keep", action="store_true", help="Temp-Ordner (Logs, Aufnahmen) nicht loeschen")
    args = ap.parse_args()
    py = sys.executable
    tmp = tempfile.mkdtemp(prefix="test_comms_")
    t0 = time.time()
    try:
        units(tmp)
        e2e(py, tmp)
        if not args.no_real:
            real_backend(py, tmp)
    finally:
        if not args.keep:
            import shutil
            shutil.rmtree(tmp, ignore_errors=True)
        else:
            print(f"Temp-Ordner: {tmp}")
    bad = [n for n, ok in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(bad)} von {len(RESULTS)} Pruefungen bestanden ({time.time() - t0:.0f} s)"
          + (f" - FEHLER: {', '.join(bad)}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
