"""Audioformat des Funks und kleine Helfer (nur Standardbibliothek, numpy wird genutzt, wenn vorhanden).

Format auf der Leitung und in den Dateien: 16 kHz, mono, 16-bit PCM little-endian ("pcm16").
Das genuegt fuer Sprache (Telefon hat 8 kHz), ist das Eingangsformat von Vosk und Whisper und
kostet ~32 kB/s je sprechender Einsatzkraft - im lokalen WLAN unproblematisch.

audioop gibt es ab Python 3.13 nicht mehr; Pegel und Umrechnung sind hier mit array/numpy geloest.
"""
import io
import math
import sys
import wave
from array import array

RATE = 16000                 # Abtastrate auf der Leitung
SAMPLE_BYTES = 2             # 16 bit
FRAME_MS = 20                # Rahmen fuer Pegel/VOX
FRAME_SAMPLES = RATE * FRAME_MS // 1000
_BIG = sys.byteorder == "big"


def samples(pcm):
    """pcm16-Bytes -> array('h') (Maschinenreihenfolge)."""
    a = array("h")
    a.frombytes(bytes(pcm[: len(pcm) - (len(pcm) % 2)]))
    if _BIG:
        a.byteswap()
    return a


def to_bytes(a):
    """array('h') -> pcm16-Bytes (little-endian)."""
    if _BIG:
        a = array("h", a)
        a.byteswap()
    return a.tobytes()


def duration_s(nbytes, rate=RATE):
    return nbytes / (SAMPLE_BYTES * rate)


def level_dbfs(pcm):
    """Effektivwert eines Stuecks in dBFS (0 = Vollaussteuerung, Stille ~ -90)."""
    a = samples(pcm)
    if not a:
        return -96.0
    ms = sum(v * v for v in a) / len(a)
    return 10.0 * math.log10(ms / (32768.0 * 32768.0)) if ms > 0 else -96.0


def peak_dbfs(pcm):
    a = samples(pcm)
    p = max((abs(v) for v in a), default=0)
    return 20.0 * math.log10(p / 32768.0) if p > 0 else -96.0


def wav_bytes(pcm, rate=RATE):
    """pcm16 mono -> komplette WAV-Datei (Bytes)."""
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(SAMPLE_BYTES)
        w.setframerate(int(rate))
        w.writeframes(bytes(pcm))
    return buf.getvalue()


def write_wav(path, pcm, rate=RATE):
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(SAMPLE_BYTES)
        w.setframerate(int(rate))
        w.writeframes(bytes(pcm))


def read_wav(path, rate=RATE):
    """Beliebige PCM-WAV (8/16/24/32 bit, mono/stereo, beliebige Rate) -> pcm16 mono mit `rate`.
    Liegt die Datei schon im Zielformat vor, kommen die Bytes unveraendert zurueck."""
    with wave.open(path, "rb") as w:
        ch, sw, fr, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    if ch == 1 and sw == 2 and fr == rate:
        return raw
    # nach 16 bit
    if sw == 1:                                  # 8 bit ist vorzeichenlos
        vals = array("h", ((b - 128) << 8 for b in raw))
    elif sw == 2:
        vals = samples(raw)
    elif sw == 3:
        vals = array("h", (int.from_bytes(raw[i + 1:i + 3], "little", signed=True) for i in range(0, len(raw) - 2, 3)))
    elif sw == 4:
        a = array("i")
        a.frombytes(raw[: len(raw) - len(raw) % 4])
        if _BIG:
            a.byteswap()
        vals = array("h", (v >> 16 for v in a))
    else:
        raise ValueError(f"WAV mit {sw * 8} bit nicht unterstuetzt")
    if ch > 1:                                   # Kanaele mitteln
        vals = array("h", (int(sum(vals[i:i + ch]) / ch) for i in range(0, len(vals) - ch + 1, ch)))
    pcm = to_bytes(vals)
    return resample(pcm, fr, rate) if fr != rate else pcm


def resample(pcm, src_rate, dst_rate):
    """Lineare Interpolation (fuer Sprache ausreichend). numpy, wenn vorhanden."""
    if src_rate == dst_rate or not pcm:
        return bytes(pcm)
    a = samples(pcm)
    n_out = max(1, int(round(len(a) * dst_rate / src_rate)))
    try:
        import numpy as np
        x = np.frombuffer(to_bytes(a), dtype="<i2").astype(np.float64)
        pos = np.arange(n_out) * (src_rate / dst_rate)
        y = np.interp(pos, np.arange(len(x)), x)
        return np.clip(np.round(y), -32768, 32767).astype("<i2").tobytes()
    except ImportError:
        out = array("h")
        step = src_rate / dst_rate
        last = len(a) - 1
        for i in range(n_out):
            p = i * step
            j = int(p)
            f = p - j
            v = a[min(j, last)] * (1 - f) + a[min(j + 1, last)] * f
            out.append(max(-32768, min(32767, int(round(v)))))
        return to_bytes(out)


class Resampler:
    """Fortlaufende Umtastung (Mikrofon liefert z.B. 48 kHz) ohne Knackser an Blockgrenzen."""

    def __init__(self, src_rate, dst_rate=RATE):
        self.src, self.dst = float(src_rate), float(dst_rate)
        self.step = self.src / self.dst
        self.pos = 0.0                # Position des naechsten Ausgabewerts relativ zum Puffer
        self.buf = array("h")

    def feed(self, pcm):
        if self.src == self.dst:
            return bytes(pcm)
        self.buf.extend(samples(pcm))
        out = array("h")
        b, n = self.buf, len(self.buf)
        p = self.pos
        while p + 1 < n:
            j = int(p)
            f = p - j
            out.append(int(round(b[j] * (1 - f) + b[j + 1] * f)))
            p += self.step
        drop = int(p) if n else 0
        drop = min(drop, max(0, n - 1))
        del self.buf[:drop]
        self.pos = p - drop
        return to_bytes(out)


def synth_speechlike(seconds, seed=1, rate=RATE, level=0.3):
    """Sprachaehnliches Testsignal (Silben aus Grundton + Obertoenen + Rauschen, mit Pausen).
    Deterministisch; fuer Tests und das Dashboard-Mock."""
    import random
    rnd = random.Random(seed)
    n = int(seconds * rate)
    out = array("h", bytes(2 * n))
    t = 0
    f0 = rnd.uniform(105, 190)
    while t < n:
        syl = int(rate * rnd.uniform(0.12, 0.28))
        gap = int(rate * (rnd.uniform(0.25, 0.5) if rnd.random() < 0.18 else rnd.uniform(0.02, 0.07)))
        f = f0 * rnd.uniform(0.85, 1.2)
        formants = (rnd.uniform(500, 900), rnd.uniform(1100, 2200))
        amp = level * rnd.uniform(0.6, 1.0) * 32767
        noise = rnd.uniform(0.05, 0.25)
        for i in range(min(syl, n - t)):
            env = math.sin(math.pi * i / syl) ** 1.5
            ph = 2 * math.pi * (t + i) / rate
            v = (0.55 * math.sin(ph * f) + 0.25 * math.sin(ph * formants[0]) + 0.12 * math.sin(ph * formants[1])
                 + noise * (rnd.random() * 2 - 1))
            out[t + i] = max(-32768, min(32767, int(amp * env * v)))
        t += syl + gap
    # leises Grundrauschen (Funkkanal)
    for i in range(n):
        out[i] = max(-32768, min(32767, out[i] + int(rnd.gauss(0, 120))))
    return to_bytes(out)
