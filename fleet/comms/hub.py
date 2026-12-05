"""Funk, Server-Seite: Stuecke annehmen, Funksprueche zusammensetzen, speichern, live verteilen, transkribieren.

fleet_server.py kennt davon nur:
    hub = CommsHub(add_event=..., **options_from_args(args))   hub.start() / hub.shutdown()
    hub.handle(method, path, query, body) -> (status, body, content_type[, extra_headers])   alles unter /api/comms
    hub.summary()      kleines dict fuer /api/state ("comms") und das SSE-Ereignis "comms"
    hub.version        steigt bei neuem/fertigem Funkspruch und neuem Transkript
    hub.max_body       groesster erlaubter Rumpf eines Stuecks

Schnittstelle (Einzelheiten COMMS.md):
    POST /api/comms/audio?agent=A&session=S&tx=<id>&seq=<n>&off=<sample>&rate=16000&mode=ptt[&end=1]
         Rumpf = pcm16 mono little-endian (hoechstens 64 KiB, gerade Laenge, darf mit end=1 leer sein)
         -> {"ok": true, "id": 12, "duration_s": 1.25}  | 400 / 409 Name belegt / 413 zu gross / 429 zu schnell
    GET  /api/comms                 Liste (neueste zuerst, ?limit=50): id, agent, start, duration_s, status
                                    (live/fertig), transcript, transcript_status, url, ...
    GET  /api/comms/<id>            ein Funkspruch inkl. Segmente
    GET  /api/comms/<id>.wav        Aufnahme als WAV (auch waehrend er noch laeuft: bisheriger Stand)
    GET  /api/comms/live?since=<n>&wait=1.0
                                    Live-Mithoeren: neue Stuecke seit Nummer n (base64-PCM), wartet bis
                                    zu wait s auf neue Daten (Long-Poll). Ohne since: nur aktuelle Nummer.
    GET  /api/comms/state           = summary()

Threads: HTTP-Threads (handle), ein Haushalts-Thread (Zeitueberschreitung, Aufraeumen), ein
Transkriptions-Thread (TranscribeWorker) - Engine und HTTP warten nie auf die Spracherkennung.
Nur Standardbibliothek.
"""
import base64
import json
import os
import queue
import re
import sys
import threading
import time
from collections import OrderedDict, deque

from fleet.comms import audio
from fleet.comms.transcribers import DEFAULT_TRANSCRIBER, TRANSCRIBERS, load_transcriber
from fleet.comms.transcribers.base import TranscriberUnavailable
from fleet.protocol import check_name

HERE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULT_DIR = os.path.join(HERE, "comms")
MAX_CHUNK = 64 * 1024          # Bytes je Stueck (= 2 s bei 16 kHz)
RATES = (8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000)
MODES = ("ptt", "vox", "file")
MAX_TX_S = 120.0               # s, laengster Funkspruch
TX_TIMEOUT = 4.0               # s ohne Stueck -> Funkspruch gilt als beendet ("unterbrochen")
SPEAKING_AGE = 1.5             # s seit dem letzten Stueck -> "spricht gerade"
SESSION_TAKEOVER = 1.0         # s Ruhe, bevor ein anderer Sender denselben Namen benutzen darf
LIVE_KEEP_S = 20.0             # s Stuecke fuer Live-Mithoeren vorhalten
LIVE_MAX = 600
RATE_BURST_S = 10.0            # Ratenbegrenzung je Kraft: Vorrat 10 s Audio ...
RATE_FACTOR = 1.5              # ... Nachschub 1,5-fache Echtzeit
MIN_TRANSCRIBE_S = 0.3
TX_ID = re.compile(r"[0-9A-Za-z_-]{1,32}")
DAY_DIR = re.compile(r"\d{4}-\d{2}-\d{2}")


def de_num(v, digits=1):
    return f"{v:.{digits}f}".replace(".", ",")


# --- Kommandozeile fleet_server.py -------------------------------------------------------------
def add_server_args(ap):
    g = ap.add_argument_group("Funk (siehe COMMS.md)")
    g.add_argument("--transcriber", default=DEFAULT_TRANSCRIBER, choices=list(TRANSCRIBERS),
                   help=f"Spracherkennung fuer Funksprueche (Standard {DEFAULT_TRANSCRIBER}); offline, fehlt das "
                        "Paket/Modell, laeuft der Server ohne Transkription")
    g.add_argument("--transcriber-model", default=None, metavar="M",
                   help="Modell: vosk = Ordner, whisper = Name (tiny/base/small/...) oder Ordner")
    g.add_argument("--transcriber-lang", default="de", metavar="L", help="Sprache (Standard de)")
    g.add_argument("--comms-dir", default=DEFAULT_DIR, metavar="DIR",
                   help="Ablage der Aufnahmen: DIR/<datum>/<uhrzeit>_<name>_<id>.wav + index.jsonl (Standard comms/)")
    g.add_argument("--no-comms-save", action="store_true", help="Funksprueche nur im Speicher halten, nichts speichern")
    g.add_argument("--comms-keep-days", type=float, default=0.0, metavar="N",
                   help="Tagesordner aelter als N Tage loeschen (0 = nie, Standard)")
    g.add_argument("--comms-keep", type=int, default=200, metavar="N", help="Funksprueche in der Liste (Ringpuffer)")


def options_from_args(args):
    return {"directory": args.comms_dir, "save": not args.no_comms_save, "keep": args.comms_keep,
            "keep_days": args.comms_keep_days, "transcriber": args.transcriber,
            "transcriber_model": args.transcriber_model, "transcriber_lang": args.transcriber_lang}


# --- Datentypen --------------------------------------------------------------------------------
class Transmission:
    def __init__(self, tid, agent, session, tx, rate, mode, start, now_m):
        self.id, self.agent, self.session, self.tx = tid, agent, session, tx
        self.rate, self.mode = rate, mode
        self.start = start                # Unix-Zeit Serveruhr (Anzeige)
        self.first_m = self.last_m = now_m
        self.pcm = bytearray()            # None, sobald gespeichert (dann aus der Datei)
        self.nbytes = 0
        self.seqs = set()
        self.chunks = 0
        self.gap_bytes = 0
        self.status = "live"
        self.end_reason = None            # "ende" / "unterbrochen" / "abbruch"
        self.file = None                  # relativ zu comms-dir
        self.transcript = None
        self.transcript_status = "keine"  # keine / wartet / fertig / fehler / zu_kurz
        self.transcript_error = None
        self.language = None
        self.segments = None
        self.level_dbfs = None

    @property
    def duration(self):
        return audio.duration_s(self.nbytes, self.rate)

    def add(self, seq, off, pcm, now_m):
        """Stueck an Position off (Samples) einsetzen; Luecken (verworfene Stuecke) werden Stille."""
        self.last_m = now_m
        if seq in self.seqs:
            return False
        self.seqs.add(seq)
        self.chunks += 1
        pos = off * audio.SAMPLE_BYTES
        if pos > len(self.pcm):
            self.gap_bytes += pos - len(self.pcm)
            self.pcm.extend(bytes(pos - len(self.pcm)))
        self.pcm[pos:pos + len(pcm)] = pcm
        self.nbytes = len(self.pcm)
        return True

    def to_dict(self, segments=False):
        d = {"id": self.id, "agent": self.agent, "start": round(self.start, 3), "duration_s": round(self.duration, 2),
             "status": self.status, "mode": self.mode, "rate": self.rate,
             "transcript": self.transcript, "transcript_status": self.transcript_status, "language": self.language,
             "url": f"/api/comms/{self.id}.wav", "file": self.file, "chunks": self.chunks,
             "gaps_s": round(audio.duration_s(self.gap_bytes, self.rate), 2),
             "incomplete": self.end_reason in ("unterbrochen", "abbruch"), "end_reason": self.end_reason,
             "level_dbfs": self.level_dbfs}
        if self.transcript_error:
            d["transcript_error"] = self.transcript_error
        if segments:
            d["segments"] = self.segments
        return d


class TranscribeWorker:
    """Eigener Thread: laedt das Backend (darf dauern) und arbeitet die Warteschlange ab."""

    def __init__(self, name, model, language, on_status, on_result, max_queue=50):
        self.name, self.model, self.language = name, model, language
        self.on_status, self.on_result = on_status, on_result
        self.q = queue.Queue(maxsize=max_queue)
        self.failed = False
        self.backend = None
        self._thread = threading.Thread(target=self._run, name="funk-transkription", daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        try:
            self.q.put_nowait(None)
        except queue.Full:
            pass

    def submit(self, tid, pcm, rate):
        if self.failed:
            return False
        try:
            self.q.put_nowait((tid, pcm, rate))
            return True
        except queue.Full:
            return False

    def _run(self):
        self.on_status("laedt", f"{self.name} wird geladen")
        try:
            cls = load_transcriber(self.name)
            t = cls(model=self.model, language=self.language)
            t.load()
            self.backend = t
            self.on_status("bereit", t.describe())
        except Exception as e:
            self.failed = True
            msg = str(e) if isinstance(e, TranscriberUnavailable) else f"{type(e).__name__}: {e}"
            self.on_status("fehlt" if isinstance(e, TranscriberUnavailable) else "fehler", msg)
            print(f"WARNUNG: Transkription '{self.name}' nicht verfuegbar - Server laeuft ohne Transkription.\n"
                  f"         {msg}", file=sys.stderr, flush=True)
            while True:   # bereits eingereihte Funksprueche freigeben
                try:
                    item = self.q.get_nowait()
                except queue.Empty:
                    break
                if item:
                    self.on_result(item[0], None, None)
            return
        while True:
            item = self.q.get()
            if item is None:
                return
            tid, pcm, rate = item
            try:
                r = self.backend.transcribe(pcm, rate)
                self.on_result(tid, r, None)
            except Exception as e:
                self.on_result(tid, None, f"{type(e).__name__}: {e}")


# --- Hub ----------------------------------------------------------------------------------------
class CommsHub:
    max_body = MAX_CHUNK

    def __init__(self, add_event=None, directory=DEFAULT_DIR, save=True, keep=200, keep_days=0.0,
                 transcriber=DEFAULT_TRANSCRIBER, transcriber_model=None, transcriber_lang="de", quiet=False):
        self.add_event = add_event or (lambda t, text, src="comms": None)
        self.dir = os.path.abspath(directory)
        self.save = bool(save)
        self.keep = max(10, int(keep))
        self.keep_days = float(keep_days or 0.0)
        self.quiet = quiet
        self.lock = threading.Lock()
        self.cv = threading.Condition(self.lock)
        self.items = OrderedDict()           # id -> Transmission (Ringpuffer)
        self.open = {}                       # (agent, tx) -> Transmission
        self.closed = deque(maxlen=500)      # (agent, tx) bereits beendet -> spaete Stuecke ignorieren
        self.sessions = {}                   # agent -> (session, monotone Zeit)
        self.buckets = {}                    # agent -> [Vorrat Bytes, monotone Zeit]
        self.live = deque()                  # (n, id, agent, off, rate, pcm, end, t_m)
        self.live_n = 0
        self.next_id = 1
        self.version = 0
        self.total = 0
        self.stats = {"chunks": 0, "bytes": 0, "rejected": 0, "limited": 0, "save_errors": 0}
        self.trans = {"name": transcriber, "status": "aus", "detail": ""}
        self.worker = None
        if transcriber and transcriber != "none":
            self.worker = TranscribeWorker(transcriber, transcriber_model, transcriber_lang,
                                           self._on_trans_status, self._on_transcript)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._housekeeping, name="funk", daemon=True)

    # --- Lebenszyklus
    def start(self):
        if self.worker:
            self.worker.start()
        self._thread.start()

    def shutdown(self):
        self._stop.set()
        with self.cv:
            self.cv.notify_all()
        for t in list(self.open.values()):
            self._finalize(t, "abbruch")
        if self.worker:
            self.worker.stop()

    # --- HTTP
    def handle(self, method, path, q, body=b""):
        now, now_m = time.time(), time.monotonic()
        sub = path[len("/api/comms"):].strip("/")
        if method == "POST":
            if sub == "audio":
                return self.post_audio(q, body, now, now_m)
            return 404, {"ok": False, "error": "unbekannter Pfad"}, "application/json"
        if sub == "":
            try:
                limit = min(max(int(q.get("limit", ["50"])[0]), 1), self.keep)
            except ValueError:
                limit = 50
            return 200, self.list(limit), "application/json"
        if sub == "state":
            return 200, self.summary(), "application/json"
        if sub == "live":
            try:
                since = int(q["since"][0]) if "since" in q else None
                wait = min(max(float(q.get("wait", ["1"])[0]), 0.0), 2.0)
            except ValueError:
                return 400, {"ok": False, "error": "since/wait: Zahl erwartet"}, "application/json"
            return 200, self.live_since(since, wait), "application/json"
        m = re.fullmatch(r"(\d+)(\.wav)?", sub)
        if m:
            tid = int(m.group(1))
            if m.group(2):
                r = self.wav(tid)
                if r is None:
                    return 404, {"ok": False, "error": f"Funkspruch {tid} unbekannt"}, "application/json"
                data, fname = r
                return 200, data, "audio/wav", {"Content-Disposition": f'inline; filename="{fname}"'}
            with self.lock:
                t = self.items.get(tid)
                d = t.to_dict(segments=True) if t else None
            if d is None:
                return 404, {"ok": False, "error": f"Funkspruch {tid} unbekannt"}, "application/json"
            return 200, d, "application/json"
        return 404, {"ok": False, "error": "unbekannter Pfad"}, "application/json"

    def _reject(self, status, text):
        self.stats["rejected"] += 1
        return status, {"ok": False, "error": text}, "application/json"

    def post_audio(self, q, body, now, now_m):
        def arg(k, default=None):
            v = q.get(k)
            return v[0] if v else default

        agent = arg("agent")
        if not check_name(agent):
            return self._reject(400, "agent: 1-32 Zeichen aus A-Z a-z 0-9 _ - .")
        tx = arg("tx") or ""
        if not TX_ID.fullmatch(tx):
            return self._reject(400, "tx: 1-32 Zeichen aus A-Z a-z 0-9 _ -")
        try:
            seq, off, rate = int(arg("seq", "0")), int(arg("off", "0")), int(arg("rate", str(audio.RATE)))
        except ValueError:
            return self._reject(400, "seq/off/rate: ganze Zahlen erwartet")
        if rate not in RATES:
            return self._reject(400, f"rate: eine von {', '.join(map(str, RATES))} (empfohlen 16000)")
        if seq < 0 or off < 0:
            return self._reject(400, "seq/off: nicht negativ")
        if len(body) > MAX_CHUNK:
            return self._reject(413, f"Stueck zu gross (hoechstens {MAX_CHUNK} Bytes)")
        if len(body) % 2:
            return self._reject(400, "PCM 16 bit: gerade Anzahl Bytes erwartet")
        if (off * 2 + len(body)) / (2.0 * rate) > MAX_TX_S + 0.5:
            return self._reject(413, f"Funkspruch zu lang (hoechstens {MAX_TX_S:g} s)")
        end = arg("end", "0") in ("1", "true", "yes")
        mode = arg("mode", "ptt")
        mode = mode if mode in MODES else "ptt"
        session = (arg("session") or "")[:64]
        key = (agent, tx)
        fin = None
        with self.lock:
            s = self.sessions.get(agent)
            if s and s[0] != session and now_m - s[1] < SESSION_TAKEOVER:
                self.stats["rejected"] += 1
                return 409, {"ok": False, "error": f"Name '{agent}' funkt gerade von einem anderen Sender"}, "application/json"
            self.sessions[agent] = (session, now_m)
            b = self.buckets.get(agent)
            cap = RATE_BURST_S * 2 * rate
            if b is None:
                b = self.buckets[agent] = [cap, now_m]
            b[0] = min(cap, b[0] + (now_m - b[1]) * RATE_FACTOR * 2 * rate)
            b[1] = now_m
            if len(body) > b[0]:
                self.stats["limited"] += 1
                self.stats["rejected"] += 1
                return 429, {"ok": False, "error": "zu viele Audiodaten (mehr als Echtzeit)"}, "application/json"
            b[0] -= len(body)
            t = self.open.get(key)
            if t is None:
                if key in self.closed:     # verspaetetes Stueck eines beendeten Funkspruchs
                    return 200, {"ok": True, "id": None, "ignored": True}, "application/json"
                t = Transmission(self.next_id, agent, session, tx, rate, mode,
                                 now - audio.duration_s(off * 2 + len(body), rate), now_m)
                self.next_id += 1
                self.items[t.id] = t
                self.open[key] = t
                self.total += 1
                self.version += 1
                self._trim()
            if t.rate != rate:
                return self._reject(400, "rate aendert sich innerhalb eines Funkspruchs")
            if t.add(seq, off, body, now_m) and (body or end):
                self.live_n += 1
                self.live.append((self.live_n, t.id, agent, off, rate, bytes(body), end, now_m))
                while len(self.live) > LIVE_MAX:
                    self.live.popleft()
                self.cv.notify_all()
            self.stats["chunks"] += 1
            self.stats["bytes"] += len(body)
            if end:
                fin = self.open.pop(key)
                self.closed.append(key)
            reply = {"ok": True, "id": t.id, "duration_s": round(t.duration, 2)}
        if fin is not None:
            self._finalize(fin, "ende")
        return 200, reply, "application/json"

    def _trim(self):
        while len(self.items) > self.keep:
            victim = next((k for k, t in self.items.items() if t.status != "live"), None)
            if victim is None:
                break
            del self.items[victim]

    # --- Abschluss, Speichern, Transkription
    def _finalize(self, t, reason):
        with self.lock:
            if t.status != "live":
                return
            if self.open.get((t.agent, t.tx)) is t:
                del self.open[(t.agent, t.tx)]
                self.closed.append((t.agent, t.tx))
            t.status, t.end_reason = "fertig", reason
            pcm = bytes(t.pcm)
            self.version += 1
        t.level_dbfs = round(audio.level_dbfs(pcm), 1) if pcm else None
        saved = self._save(t, pcm) if self.save and pcm else False
        note = {"unterbrochen": " (unterbrochen, keine Ende-Markierung)", "abbruch": " (Server beendet)"}.get(reason, "")
        if t.gap_bytes:
            note += f", {de_num(audio.duration_s(t.gap_bytes, t.rate))} s fehlen"
        self.add_event(time.time(), f"{t.agent}: Funkspruch {de_num(t.duration)} s{note}", src="comms")
        status = "keine"
        if self.worker is not None and pcm:
            if t.duration < MIN_TRANSCRIBE_S:
                status = "zu_kurz"
            elif self.worker.submit(t.id, pcm, t.rate):
                status = "wartet"
        with self.lock:
            t.transcript_status = status
            if saved:
                t.pcm = None          # ab jetzt aus der Datei
            self.version += 1

    def _save(self, t, pcm):
        lt = time.localtime(t.start)
        day = time.strftime("%Y-%m-%d", lt)
        fname = f"{time.strftime('%H%M%S', lt)}_{t.agent}_{t.tx}.wav"
        try:
            os.makedirs(os.path.join(self.dir, day), exist_ok=True)
            audio.write_wav(os.path.join(self.dir, day, fname), pcm, t.rate)
            t.file = f"{day}/{fname}"
            self._index(t)
            return True
        except OSError as e:
            self.stats["save_errors"] += 1
            if self.stats["save_errors"] == 1:
                self.add_event(time.time(), f"Funk: Speichern fehlgeschlagen ({e})", src="comms")
            return False

    def _index(self, t):
        """Eine Zeile je Ereignis in <datum>/index.jsonl (Funkspruch fertig, Transkript da)."""
        if not t.file:
            return
        day = t.file.split("/")[0]
        rec = {k: v for k, v in t.to_dict().items() if k not in ("url",)}
        rec["t_logged"] = round(time.time(), 3)
        try:
            with open(os.path.join(self.dir, day, "index.jsonl"), "a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        except OSError:
            self.stats["save_errors"] += 1

    def _on_trans_status(self, status, detail):
        with self.lock:
            self.trans = {"name": self.trans["name"], "status": status, "detail": detail}
            self.version += 1

    def _on_transcript(self, tid, result, error):
        with self.lock:
            t = self.items.get(tid)
            if t is None:
                return
            if result is None and error is None:      # Backend fehlt
                t.transcript_status = "keine"
            elif error:
                t.transcript_status, t.transcript_error = "fehler", error[:300]
            else:
                t.transcript = str(result.get("text") or "").strip()
                t.language = result.get("language")
                t.segments = result.get("segments")
                t.transcript_status = "fertig"
            self.version += 1
        if t.transcript:
            self.add_event(time.time(), f'{t.agent} (Funk): "{t.transcript}"', src="comms")
        if t.transcript_status in ("fertig", "fehler"):
            self._index(t)

    # --- Lesen
    def wav(self, tid):
        with self.lock:
            t = self.items.get(tid)
            if t is None:
                return None
            pcm = bytes(t.pcm) if t.pcm is not None else None
            rate, rel = t.rate, t.file
            fname = os.path.basename(rel) if rel else f"funk_{tid}_{t.agent}.wav"
        if pcm is not None:
            return audio.wav_bytes(pcm, rate), fname
        try:
            with open(os.path.join(self.dir, *rel.split("/")), "rb") as f:
                return f.read(), fname
        except (OSError, AttributeError):
            return None

    def speaking(self, now_m=None):
        now_m = time.monotonic() if now_m is None else now_m
        return [{"agent": t.agent, "id": t.id, "start": round(t.start, 3), "duration_s": round(t.duration, 1),
                 "mode": t.mode}
                for t in self.open.values() if now_m - t.last_m < SPEAKING_AGE]

    def list(self, limit=50):
        with self.lock:
            items = [t.to_dict() for t in reversed(self.items.values())][:limit]
            return {"version": self.version, "count": self.total, "items": items,
                    "speaking": self.speaking(), "transcriber": dict(self.trans), "live_next": self.live_n}

    def summary(self):
        with self.lock:
            last = next(reversed(self.items.values()), None)
            return {"enabled": True, "version": self.version, "count": self.total,
                    "last_id": last.id if last else None, "speaking": self.speaking(),
                    "transcriber": dict(self.trans), "save": self.save,
                    "keep_days": self.keep_days or None, "live_next": self.live_n,
                    "stats": dict(self.stats)}

    def live_since(self, since, wait=1.0):
        deadline = time.monotonic() + wait
        with self.cv:
            if since is None or since < 0:
                return {"next": self.live_n, "reset": False, "chunks": []}
            if since > self.live_n:            # Server neu gestartet
                return {"next": self.live_n, "reset": True, "chunks": []}
            while self.live_n <= since and not self._stop.is_set():
                rest = deadline - time.monotonic()
                if rest <= 0:
                    break
                self.cv.wait(rest)
            oldest = self.live[0][0] if self.live else self.live_n + 1
            entries = [e for e in self.live if e[0] > since]
            nxt = self.live_n
        return {"next": nxt, "reset": since + 1 < oldest and bool(entries),
                "chunks": [{"n": e[0], "id": e[1], "agent": e[2], "off": e[3], "rate": e[4], "end": e[6],
                            "pcm": base64.b64encode(e[5]).decode("ascii")} for e in entries]}

    # --- Haushalt
    def _housekeeping(self):
        last_clean = -1e9
        while not self._stop.wait(0.25):
            now_m = time.monotonic()
            with self.lock:
                stale = [t for t in self.open.values() if now_m - t.last_m > TX_TIMEOUT]
                while self.live and now_m - self.live[0][7] > LIVE_KEEP_S:
                    self.live.popleft()
            for t in stale:
                self._finalize(t, "unterbrochen")
            if self.keep_days > 0 and now_m - last_clean > 3600:
                last_clean = now_m
                self.cleanup_old()

    def cleanup_old(self):
        """Tagesordner (JJJJ-MM-TT) aelter als keep_days loeschen - nur *.wav und index.jsonl darin."""
        if self.keep_days <= 0 or not os.path.isdir(self.dir):
            return 0
        limit = time.time() - self.keep_days * 86400.0
        removed = 0
        for d in os.listdir(self.dir):
            p = os.path.join(self.dir, d)
            if not DAY_DIR.fullmatch(d) or not os.path.isdir(p):
                continue
            try:
                day_end = time.mktime(time.strptime(d, "%Y-%m-%d")) + 86400.0
            except ValueError:
                continue
            if day_end >= limit:
                continue
            for f in os.listdir(p):
                if f.endswith(".wav") or f == "index.jsonl":
                    try:
                        os.remove(os.path.join(p, f))
                        removed += 1
                    except OSError:
                        pass
            try:
                os.rmdir(p)
            except OSError:
                pass
        if removed:
            self.add_event(time.time(), f"Funk: {removed} alte Aufnahmedateien geloescht (aelter als "
                                        f"{de_num(self.keep_days, 0)} Tage)", src="comms")
        return removed
