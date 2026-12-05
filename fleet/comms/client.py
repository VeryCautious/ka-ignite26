"""Funk, Sender-Seite: Mikrofon bzw. WAV-Datei -> Funksprueche -> Stuecke per HTTP an den Server.

Nur Standardbibliothek; ein echtes Mikrofon braucht zusaetzlich das Paket sounddevice
(PortAudio, bringt numpy mit):  py -3.13 -m pip install sounddevice

Betriebsarten (wie im BOS-Funk):
  PTT   Sprechtaste. Im Terminal gibt es kein "Taste losgelassen" -> F schaltet um:
        F = Senden an, nochmal F = Ende; nach --ptt-max s (Standard 30) endet der Funkspruch selbst.
  VOX   Sprachaktivierung: oeffnet, sobald der Pegel ueber der Schwelle liegt (Rauschpegel + 12 dB
        oder --vox-threshold), mit Vorlauf (0,3 s vor dem Ausloesen werden mitgeschickt) und
        Nachlauf (--vox-hang, Standard 0,8 s). V = VOX scharf/aus, F = Sprechtaste wie oben.
  Datei --mic-file WAV ohne --ptt/--vox: die Datei wird nach --mic-file-delay s als EIN Funkspruch in
        Echtzeit gesendet (bitgenau, falls schon 16 kHz mono 16 bit), mit --mic-file-repeat S alle S s erneut.
        Mit --ptt/--vox wirkt die Datei wie ein Mikrofon (Datei, Stille, Datei, ...).

Leitung: POST /api/comms/audio?agent=A&session=..&tx=<id>&seq=<n>&off=<sample>&rate=16000&mode=ptt[&end=1]
Rumpf = rohes PCM (16 kHz mono 16 bit little-endian), je Stueck --mic-chunk-ms (Standard 250 ms).
Ein eigener Thread sendet ueber eine Keep-Alive-Verbindung; die Warteschlange ist begrenzt
(--mic-queue Stuecke), bei Rueckstau fallen die aeltesten Stuecke weg (der Server fuellt die Luecke
anhand von off mit Stille) - die Ende-Markierung wird nie verworfen.
"""
import http.client
import json
import os
import queue
import socket
import sys
import threading
import time
from collections import deque
from urllib.parse import urlencode, urlparse

from fleet.comms import audio
from fleet.comms.audio import FRAME_SAMPLES, RATE, SAMPLE_BYTES

FRAME_BYTES = FRAME_SAMPLES * SAMPLE_BYTES
FRAME_S = FRAME_SAMPLES / RATE
PTT_KEYS = ("f", "F")
VOX_KEYS = ("v", "V")
INSTALL_HINT = "py -3.13 -m pip install sounddevice   (Linux/WSL: python3 -m pip install sounddevice, dazu libportaudio2)"


class MicUnavailable(Exception):
    pass


# --- Kommandozeile -----------------------------------------------------------------------
def add_args(parser):
    """Optionen fuer alle Quellen-Unterkommandos von fleet_client.py (ohne sie: kein Funk)."""
    g = parser.add_argument_group("Funk (optional, siehe COMMS.md)")
    g.add_argument("--mic", action="store_true", help="Mikrofon als Funk an den Server senden (braucht sounddevice)")
    g.add_argument("--mic-device", metavar="N", help="Mikrofon: Nummer oder Namensteil aus --mic-list (setzt --mic)")
    g.add_argument("--mic-list", action="store_true", help="Mikrofone auflisten und beenden")
    g.add_argument("--mic-file", metavar="WAV", help="WAV-Datei statt Mikrofon senden (Test ohne Hardware)")
    g.add_argument("--mic-file-repeat", type=float, default=0.0, metavar="S",
                   help="Datei alle S Sekunden erneut senden (0 = einmal); mit --ptt/--vox: Pause zwischen Wiederholungen")
    g.add_argument("--mic-file-delay", type=float, default=1.0, metavar="S", help="s bis zum ersten Senden der Datei")
    m = g.add_mutually_exclusive_group()
    m.add_argument("--ptt", action="store_true", help="Sprechtaste F: druecken = senden, nochmal = Ende (Standard bei --mic)")
    m.add_argument("--vox", action="store_true", help="Sprachaktivierung: sendet, sobald gesprochen wird (V = an/aus)")
    g.add_argument("--vox-threshold", type=float, default=None, metavar="DBFS",
                   help="feste VOX-Schwelle in dBFS, z.B. -38 (Standard: Rauschpegel + 12 dB, mindestens -55)")
    g.add_argument("--vox-hang", type=float, default=0.8, metavar="S", help="VOX-Nachlauf in s (Standard 0,8)")
    g.add_argument("--ptt-max", type=float, default=30.0, metavar="S", help="Hoechstdauer eines Funkspruchs in s (Standard 30)")
    g.add_argument("--mic-chunk-ms", type=int, default=250, metavar="MS", help="Stueckgroesse in ms (100..1000, Standard 250)")
    g.add_argument("--mic-queue", type=int, default=8, metavar="N", help="max. ungesendete Stuecke (Standard 8 = 2 s)")


def wanted(args):
    return bool(getattr(args, "mic", False) or getattr(args, "mic_device", None) or getattr(args, "mic_file", None)
                or getattr(args, "ptt", False) or getattr(args, "vox", False))


def list_devices(out=sys.stdout):
    """Eingabegeraete zeigen (fuer --mic-list)."""
    try:
        import sounddevice as sd
    except Exception as e:
        print(f"Funk: Paket 'sounddevice' fehlt ({type(e).__name__}: {e}).\n  Installieren: {INSTALL_HINT}", file=out)
        return 1
    try:
        devs = sd.query_devices()
        apis = sd.query_hostapis()
        default_in = sd.default.device[0] if isinstance(sd.default.device, (list, tuple)) else sd.default.device
    except Exception as e:
        print(f"Funk: Geraete nicht abfragbar ({type(e).__name__}: {e})", file=out)
        return 1
    print("Mikrofone (Nummer fuer --mic-device):", file=out)
    n = 0
    for i, d in enumerate(devs):
        if d.get("max_input_channels", 0) < 1:
            continue
        n += 1
        api = apis[d["hostapi"]]["name"] if 0 <= d.get("hostapi", -1) < len(apis) else "?"
        mark = "*" if i == default_in else " "
        print(f" {mark}{i:3d}  {d['name']}  ({api}, {int(d.get('default_samplerate', 0))} Hz)", file=out)
    if not n:
        print("  keine gefunden", file=out)
    print(" * = Standardgeraet (--mic ohne --mic-device)", file=out)
    return 0


# --- HTTP-Sender -----------------------------------------------------------------------------
class ChunkSender:
    """Eigener Thread, begrenzte Warteschlange, Keep-Alive. put() blockiert nie."""

    def __init__(self, server, name, session, max_queue=8):
        u = urlparse(server if "//" in server else "http://" + server)
        self.host, self.port = u.hostname, u.port or 80
        self.name, self.session = name, session
        self.max_queue = max(2, int(max_queue))
        self.q = deque()
        self.cv = threading.Condition()
        self.conn = None
        self.sent = self.dropped = self.errors = 0
        self.last_error = None
        self.last_reply = {}
        self._stop = False
        self._thread = threading.Thread(target=self._run, name="funk-senden", daemon=True)
        self._thread.start()

    def put(self, chunk):
        with self.cv:
            self.q.append(chunk)
            while len(self.q) > self.max_queue:
                idx = next((i for i, c in enumerate(self.q) if not c["end"]), None)
                if idx is None:
                    break
                del self.q[idx]
                self.dropped += 1
            self.cv.notify()

    def pending(self):
        return len(self.q)

    def close(self, timeout=3.0):
        t0 = time.monotonic()
        while self.q and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        self._stop = True
        with self.cv:
            self.cv.notify()
        self._thread.join(timeout=1.0)
        if self.conn:
            self.conn.close()

    def _connect(self):
        self.conn = http.client.HTTPConnection(self.host, self.port, timeout=5.0)
        self.conn.connect()
        self.conn.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def _post(self, c):
        qs = {"agent": self.name, "session": self.session, "tx": c["tx"], "seq": c["seq"], "off": c["off"],
              "rate": c["rate"], "mode": c["mode"]}
        if c["end"]:
            qs["end"] = 1
        if self.conn is None:
            self._connect()
        self.conn.request("POST", "/api/comms/audio?" + urlencode(qs), c["pcm"],
                          {"Content-Type": "application/octet-stream"})
        resp = self.conn.getresponse()
        data = resp.read()
        try:
            reply = json.loads(data) if data else {}
        except ValueError:
            reply = {}
        return resp.status, reply

    def _run(self):
        while True:
            with self.cv:
                while not self.q and not self._stop:
                    self.cv.wait(0.5)
                if self._stop and not self.q:
                    return
                c = self.q.popleft()
            for attempt in range(2):     # Verbindung weg (Server neu gestartet): einmal neu verbinden
                try:
                    status, reply = self._post(c)
                    if status == 200:
                        self.sent += 1
                        self.last_reply = reply
                    else:
                        self.errors += 1
                        self.dropped += 1
                        self.last_error = f"HTTP {status}: {reply.get('error', '')}"
                        if status == 409:
                            time.sleep(0.5)
                    break
                except (OSError, http.client.HTTPException) as e:
                    if self.conn:
                        self.conn.close()
                    self.conn = None
                    if attempt == 1:
                        self.errors += 1
                        self.dropped += 1
                        self.last_error = f"{type(e).__name__}: {e}"
                        time.sleep(0.3)


# --- Funkspruch in Stuecke zerlegen -------------------------------------------------------------
class Transmitter:
    def __init__(self, sink, chunk_ms=250, rate=RATE):
        self.sink, self.rate = sink, rate
        self.chunk_bytes = max(1, int(rate * min(max(chunk_ms, 100), 1000) / 1000)) * SAMPLE_BYTES
        self.active = False
        self.tx = None
        self.mode = None
        self.seq = self.off = 0
        self.buf = bytearray()
        self.count = 0
        self.lock = threading.Lock()

    def begin(self, mode, pcm=b""):
        with self.lock:
            if self.active:
                return
            self.active, self.mode = True, mode
            self.tx = os.urandom(4).hex()
            self.seq = self.off = 0
            self.buf = bytearray()
        self.feed(pcm)

    def feed(self, pcm):
        with self.lock:
            if not self.active:
                return
            self.buf += pcm
            while len(self.buf) >= self.chunk_bytes:
                self._emit(bytes(self.buf[:self.chunk_bytes]), False)
                del self.buf[:self.chunk_bytes]

    def end(self):
        with self.lock:
            if not self.active:
                return
            self._emit(bytes(self.buf), True)
            self.buf = bytearray()
            self.active = False
            self.count += 1

    def elapsed(self):
        return (self.off * SAMPLE_BYTES + len(self.buf)) / (SAMPLE_BYTES * self.rate)

    def _emit(self, pcm, end):
        self.sink.put({"tx": self.tx, "seq": self.seq, "off": self.off, "rate": self.rate, "mode": self.mode,
                       "end": end, "pcm": pcm})
        self.seq += 1
        self.off += len(pcm) // SAMPLE_BYTES


# --- VOX --------------------------------------------------------------------------------------
class VoxGate:
    """Energie-Schwelle mit mitlaufendem Rauschpegel, Ausloeseverzoegerung, Vor- und Nachlauf.
    process(frame) -> (ereignis, pcm): ("open", vorlauf+frame) | ("data", frame) | ("close", frame) | (None, b"")"""

    def __init__(self, threshold=None, hang_s=0.8, preroll_s=0.3, attack_frames=3, margin_db=12.0, min_db=-55.0):
        self.fixed = threshold
        self.hang_frames = max(1, int(round(hang_s / FRAME_S)))
        self.pre = deque(maxlen=max(1, int(round(preroll_s / FRAME_S))))
        self.attack = attack_frames
        self.margin, self.min_db = margin_db, min_db
        self.floor = None
        self.level = -96.0
        self.open = False
        self.above = self.below = 0

    @property
    def threshold(self):
        if self.fixed is not None:
            return self.fixed
        return max((self.floor if self.floor is not None else -96.0) + self.margin, self.min_db)

    def reset(self):
        self.open = False
        self.above = self.below = 0
        self.pre.clear()

    def process(self, frame):
        db = self.level = audio.level_dbfs(frame)
        if not self.open:   # Rauschpegel nur bei geschlossener VOX: faellt sofort, steigt langsam (~0,7 s)
            self.floor = db if self.floor is None or db < self.floor else self.floor + (db - self.floor) * 0.03
        thr = self.threshold
        if not self.open:
            self.pre.append(frame)
            self.above = self.above + 1 if db > thr else 0
            if self.above >= self.attack:
                self.open, self.below = True, 0
                data = b"".join(self.pre)
                self.pre.clear()
                return "open", data
            return None, b""
        self.below = 0 if db > thr - 2.0 else self.below + 1      # 2 dB Hysterese
        if self.below >= self.hang_frames:
            self.open, self.above = False, 0
            return "close", frame
        return "data", frame


# --- Eingaenge ---------------------------------------------------------------------------------
class MicInput:
    """Mikrofon ueber sounddevice; read() liefert 20-ms-Rahmen pcm16 mit 16 kHz."""

    def __init__(self, device=None):
        try:
            import sounddevice as sd
        except Exception as e:   # ImportError, OSError (PortAudio fehlt)
            raise MicUnavailable(f"Paket 'sounddevice' nicht verfuegbar ({type(e).__name__}: {e}). "
                                 f"Installieren: {INSTALL_HINT}")
        self.sd = sd
        self.q = queue.Queue(maxsize=200)
        self.carry = bytearray()
        self.resampler = None
        self.overflows = 0
        dev = self._resolve(device)
        self.device_name = "Standard"
        try:
            info = sd.query_devices(dev, "input")
            self.device_name = info["name"]
        except Exception as e:
            raise MicUnavailable(f"Mikrofon {device if device is not None else '(Standard)'} nicht gefunden: {e}")
        try:
            self.stream = sd.RawInputStream(samplerate=RATE, channels=1, dtype="int16", blocksize=FRAME_SAMPLES,
                                            device=dev, callback=self._cb)
            self.rate = RATE
        except Exception:
            rate = int(info.get("default_samplerate") or 48000)
            try:
                self.stream = sd.RawInputStream(samplerate=rate, channels=1, dtype="int16",
                                                blocksize=int(rate * FRAME_S), device=dev, callback=self._cb)
            except Exception as e:
                raise MicUnavailable(f"Mikrofon '{self.device_name}' laesst sich nicht oeffnen: {e}")
            self.rate = rate
            self.resampler = audio.Resampler(rate, RATE)

    def _resolve(self, device):
        if device is None or device == "":
            return None
        try:
            return int(device)
        except ValueError:
            pass
        want = str(device).lower()
        for i, d in enumerate(self.sd.query_devices()):
            if d.get("max_input_channels", 0) > 0 and want in d["name"].lower():
                return i
        raise MicUnavailable(f"kein Mikrofon mit '{device}' im Namen (--mic-list zeigt alle)")

    def _cb(self, indata, frames, time_info, status):
        data = bytes(indata)
        try:
            self.q.put_nowait(data)
        except queue.Full:
            self.overflows += 1
            try:
                self.q.get_nowait()
                self.q.put_nowait(data)
            except (queue.Empty, queue.Full):
                pass

    def start(self):
        self.stream.start()

    def read(self, timeout=0.2):
        while len(self.carry) < FRAME_BYTES:
            try:
                data = self.q.get(timeout=timeout)
            except queue.Empty:
                return None
            self.carry += self.resampler.feed(data) if self.resampler else data
        frame = bytes(self.carry[:FRAME_BYTES])
        del self.carry[:FRAME_BYTES]
        return frame

    def close(self):
        try:
            self.stream.stop()
            self.stream.close()
        except Exception:
            pass


class FileMic:
    """WAV-Datei als Mikrofon (fuer --ptt/--vox): Datei, Pause, Datei, ... in Echtzeit."""

    def __init__(self, pcm, gap_s=2.0, delay_s=1.0):
        self.loop = bytes(pcm) + bytes(int(max(gap_s, 0.2) * RATE) * SAMPLE_BYTES)
        self.pos = -int(max(delay_s, 0) * RATE) * SAMPLE_BYTES   # negativ = Stille vor dem ersten Mal
        self.t0 = None
        self.n = 0

    def start(self):
        self.t0 = time.monotonic()

    def read(self, timeout=0.2):
        due = self.t0 + self.n * FRAME_S
        wait = due - time.monotonic()
        if wait > 0:
            time.sleep(min(wait, timeout))
            if time.monotonic() < due:
                return None
        self.n += 1
        loop = self.loop
        if self.pos < 0:
            self.pos += FRAME_BYTES
            return bytes(FRAME_BYTES)
        frame = loop[self.pos:self.pos + FRAME_BYTES]
        self.pos += FRAME_BYTES
        if len(frame) < FRAME_BYTES:
            self.pos = FRAME_BYTES - len(frame)
            frame += loop[:self.pos]
        if self.pos >= len(loop):
            self.pos -= len(loop)
        return frame

    def close(self):
        pass


# --- Zusammenbau ---------------------------------------------------------------------------------
class MicLink:
    """Funk eines Senders. Ablauf in fleet_client.py:
        link = MicLink.from_args(args, server, name, session)   # None ohne Funk-Optionen / ohne Mikrofon
        link.start()             # vor src.start() (gemeinsamer Tastatur-Leser fuer die Sim)
        im Hauptschleifen-Takt:  changed = link.poll()   (Tasten)   und link.status() fuer die Statuszeile
        link.close()
    """

    def __init__(self, args, server, name, session, inp=None, file_pcm=None):
        self.args = args
        if args.vox:
            self.mode = "vox"
        elif args.ptt or file_pcm is None:
            self.mode = "ptt"
        else:
            self.mode = "file"
        self.inp = inp
        self.file_pcm = file_pcm
        self.sender = ChunkSender(server, name, session, max_queue=args.mic_queue)
        self.tx = Transmitter(self.sender, chunk_ms=args.mic_chunk_ms)
        self.gate = VoxGate(threshold=args.vox_threshold, hang_s=args.vox_hang)
        self.ptt_max = max(1.0, float(args.ptt_max or 30.0))
        self.lock = threading.Lock()
        self.ptt_on = False
        self.vox_armed = True
        self.kb = None
        self.file_done = False
        self.file_pos = 0.0
        self._note, self._note_until = "", 0.0
        self._stop = threading.Event()
        self._thread = None

    @classmethod
    def from_args(cls, args, server, name, session, out=sys.stdout):
        if not wanted(args):
            return None
        if args.mic_file:
            try:
                pcm = audio.read_wav(args.mic_file)
            except Exception as e:   # OSError, EOFError, wave.Error, ValueError
                print(f"Funk: --mic-file {args.mic_file} nicht lesbar ({type(e).__name__}: {e}) - Sender laeuft ohne Funk.",
                      file=out, flush=True)
                return None
            inp = None
            if args.ptt or args.vox:
                gap = args.mic_file_repeat if args.mic_file_repeat > 0 else 2.0
                inp = FileMic(pcm, gap_s=gap, delay_s=args.mic_file_delay)
            return cls(args, server, name, session, inp=inp, file_pcm=pcm)
        try:
            inp = MicInput(args.mic_device)
        except MicUnavailable as e:
            print(f"Funk: {e}\n      Sender laeuft ohne Funk weiter.", file=out, flush=True)
            return None
        return cls(args, server, name, session, inp=inp)

    def describe(self):
        if self.mode == "file":
            rep = f", alle {self.args.mic_file_repeat:g} s" if self.args.mic_file_repeat > 0 else ""
            return (f"Funk: Datei {os.path.basename(self.args.mic_file)} "
                    f"({audio.duration_s(len(self.file_pcm)):.1f} s{rep}) als Funkspruch")
        src = (f"Datei {os.path.basename(self.args.mic_file)}" if self.file_pcm is not None
               else f"Mikrofon '{getattr(self.inp, 'device_name', '?')}'")
        if self.mode == "vox":
            thr = f"{self.args.vox_threshold:g} dBFS" if self.args.vox_threshold is not None else "Rauschpegel + 12 dB"
            return f"Funk: {src}, VOX (Schwelle {thr}, V = VOX an/aus, F = Sprechtaste)"
        return f"Funk: {src}, Sprechtaste F (druecken = senden, nochmal = Ende, max {self.ptt_max:g} s)"

    def start(self, out=sys.stdout):
        print(self.describe(), file=out, flush=True)
        if self.mode in ("ptt", "vox"):
            from fleet.comms import keys
            self.kb = keys.shared().view(claim=PTT_KEYS + VOX_KEYS)
            if not self.kb.start():
                print(f"Funk: keine Tastatur ({self.kb.reason}) - Sprechtaste nicht bedienbar"
                      + ("" if self.mode == "vox" else "; --vox oder --mic-file benutzen") + ".", file=out, flush=True)
                self.kb = None
        if self.inp is not None:
            self.inp.start()
        target = self._run_file if self.mode == "file" else self._run_frames
        self._thread = threading.Thread(target=target, name="funk-audio", daemon=True)
        self._thread.start()

    def note(self, text, secs=3.0):
        self._note, self._note_until = text, time.monotonic() + secs

    # Hauptthread
    def poll(self):
        if self.kb is None:
            return False
        changed = False
        for k in self.kb.read():
            if k in PTT_KEYS:
                with self.lock:
                    self.ptt_on = not self.ptt_on
                changed = True
            elif k in VOX_KEYS and self.mode == "vox":
                with self.lock:
                    self.vox_armed = not self.vox_armed
                self.note("VOX scharf" if self.vox_armed else "VOX aus")
                changed = True
        return changed

    def toggle_ptt(self, on=None):
        with self.lock:
            self.ptt_on = (not self.ptt_on) if on is None else bool(on)

    # Audio-Thread
    def _run_frames(self):
        while not self._stop.is_set():
            frame = self.inp.read(0.2)
            if frame is None:
                continue
            self._frame(frame)
        if self.tx.active:
            self.tx.end()

    def _frame(self, frame):
        with self.lock:
            ptt, armed = self.ptt_on, self.vox_armed
        if ptt:                                   # Sprechtaste hat Vorrang (auch im VOX-Betrieb)
            if self.tx.active and self.tx.mode != "ptt":
                self.tx.end()
            if not self.tx.active:
                self.tx.begin("ptt")
                self.gate.reset()
            self.tx.feed(frame)
            if self.tx.elapsed() >= self.ptt_max:
                self.tx.end()
                with self.lock:
                    self.ptt_on = False
                self.note(f"Hoechstdauer {self.ptt_max:g} s erreicht - Funkspruch beendet")
            return
        if self.tx.active and self.tx.mode == "ptt":
            self.tx.end()
        if self.mode != "vox":
            return
        if not armed:
            if self.tx.active:
                self.tx.end()
            self.gate.reset()
            return
        ev, data = self.gate.process(frame)
        if ev == "open":
            self.tx.begin("vox", data)
        elif ev == "data":
            self.tx.feed(data)
            if self.tx.elapsed() >= self.ptt_max:
                self.tx.end()
                self.gate.reset()
                self.note(f"Hoechstdauer {self.ptt_max:g} s erreicht - Funkspruch beendet")
        elif ev == "close":
            self.tx.feed(data)
            self.tx.end()

    def _wait(self, s):
        return self._stop.wait(max(0.0, s))

    def _run_file(self):
        """Datei als Funkspruch in Echtzeit (20-ms-Rahmen), bitgenau."""
        if self._wait(self.args.mic_file_delay):
            return
        pcm = self.file_pcm
        while not self._stop.is_set():
            self.tx.begin("file")
            t0 = time.monotonic()
            n = 0
            for i in range(0, len(pcm), FRAME_BYTES):
                if self._stop.is_set():
                    break
                n += 1
                self._wait(t0 + n * FRAME_S - time.monotonic())
                self.tx.feed(pcm[i:i + FRAME_BYTES])
                self.file_pos = (i + FRAME_BYTES) / (SAMPLE_BYTES * RATE)
            self.tx.end()
            if self.args.mic_file_repeat <= 0:
                break
            if self._wait(self.args.mic_file_repeat):
                break
        self.file_done = True

    def idle(self):
        """True, wenn nichts mehr zu senden ist (Datei fertig und Warteschlange leer)."""
        return self.file_done and not self.tx.active and self.sender.pending() == 0

    def status(self):
        s = self.sender
        if self.tx.active:
            what = f"SENDET {self.tx.elapsed():4.1f}s" + (" [F=Ende]" if self.tx.mode == "ptt" else "")
        elif self.mode == "file":
            what = "Datei gesendet" if self.file_done else "Datei wartet"
        elif self.mode == "vox":
            what = (f"VOX {self.gate.level:4.0f}/{self.gate.threshold:3.0f}dB" if self.vox_armed else "VOX aus")
        else:
            what = "PTT bereit [F]" if self.kb is not None else "PTT ohne Tastatur"
        extra = ""
        if s.errors or s.dropped:
            extra = f" verl.{s.dropped}" + (f" Fehler: {s.last_error}" if s.last_error else "")
        msg = f" {self._note}" if time.monotonic() < self._note_until else ""
        return f"Funk {what}{msg}{extra}"

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.tx.active:
            self.tx.end()
        if self.inp is not None:
            self.inp.close()
        if self.kb is not None:
            self.kb.close()
        self.sender.close()
