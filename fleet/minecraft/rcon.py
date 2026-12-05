"""RCON-Client fuer Minecraft (Java Edition) - nur Standardbibliothek.

Protokoll (Source RCON): Paket = int32 Laenge | int32 Anfrage-Id | int32 Typ | Text (UTF-8) | 0 0,
alles little-endian. Typ 3 = Anmeldung, 2 = Befehl, 0 = Antwort. Falsches Passwort: Antwort-Id -1.

Eigenheiten des Minecraft-Servers, auf die dieser Client Ruecksicht nimmt:
  - Er liest genau EIN Paket je Lesevorgang. Zwei Befehle direkt hintereinander (Pipelining) lassen
    ihn die Verbindung schliessen -> streng Anfrage, Antwort, Anfrage, ...
  - Ein Befehl darf hoechstens 1446 Byte lang sein, eine Antwort kommt in Stuecken zu 4096 Byte.
  - Befehle laufen im Haupt-Thread des Servers, die Antwort sammelt er aber in EINEM gemeinsamen Puffer
    fuer alle RCON-Verbindungen. Mit mehreren gleichzeitigen Verbindungen kommen Antworten vertauscht,
    doppelt oder leer an (gemessen mit Minecraft 26.3: "Test passedTest passed" bzw. ""). Die Bruecke
    wertet Antworten aus ("not loaded" -> spaeter noch einmal), deshalb arbeitet sie mit EINER Verbindung;
    bei ~0,4 ms je Befehl sind das ueber 2000 Befehle/s. RconPool(size > 1) nur, wenn Antworten egal sind.
"""
import socket
import struct
import threading
import time

MAX_COMMAND = 1446
T_RESPONSE, T_COMMAND, T_LOGIN = 0, 2, 3


class RconError(Exception):
    pass


class Rcon:
    """Eine RCON-Verbindung. command() ist thread-sicher (Sperre) und verbindet nach einem
    Abbruch beim naechsten Aufruf neu."""

    def __init__(self, host, port=25575, password="", timeout=5.0):
        self.host, self.port, self.password, self.timeout = host, int(port), password, timeout
        self.sock = None
        self._id = 0
        self._lock = threading.Lock()
        self.sent = 0                      # Befehle insgesamt
        self.ms = 0.0                      # gleitendes Mittel der Antwortzeit

    # --- Verbindung ---------------------------------------------------------------------------
    def connect(self):
        self.close()
        try:
            s = socket.create_connection((self.host, self.port), timeout=self.timeout)
        except OSError as e:
            raise RconError(f"keine Verbindung zu {self.host}:{self.port} ({e})") from None
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock = s
        try:
            rid = self._send(T_LOGIN, self.password)
            got, _typ, _body = self._recv()
        except (OSError, RconError) as e:
            self.close()
            raise RconError(f"Anmeldung an {self.host}:{self.port} gescheitert ({e})") from None
        if got != rid:
            self.close()
            raise RconError("RCON-Passwort falsch (rcon.password in server.properties)")
        return self

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def _send(self, typ, text):
        self._id = self._id % 0x7FFFFFF0 + 1
        body = text.encode("utf-8")
        if len(body) > MAX_COMMAND:
            raise RconError(f"Befehl zu lang ({len(body)} > {MAX_COMMAND} Byte)")
        self.sock.sendall(struct.pack("<iii", len(body) + 10, self._id, typ) + body + b"\0\0")
        return self._id

    def _read(self, n):
        buf = b""
        while len(buf) < n:
            part = self.sock.recv(n - len(buf))
            if not part:
                raise RconError("Verbindung vom Server geschlossen")
            buf += part
        return buf

    def _recv(self):
        (size,) = struct.unpack("<i", self._read(4))
        if not 10 <= size <= 1 << 16:
            raise RconError(f"unerwartete Paketlaenge {size}")
        data = self._read(size)
        rid, typ = struct.unpack("<ii", data[:8])
        return rid, typ, data[8:-2].decode("utf-8", "replace")

    # --- Befehle ------------------------------------------------------------------------------
    def command(self, text):
        """Befehl ausfuehren (ohne fuehrenden Schraegstrich) -> Antworttext des Servers."""
        with self._lock:
            for attempt in (0, 1):
                try:
                    if self.sock is None:
                        self.connect()
                    t0 = time.perf_counter()
                    rid = self._send(T_COMMAND, text)
                    got, _typ, body = self._recv()
                    # lange Antworten kommen in mehreren Paketen: ein Stueck mit genau 4096 Byte heisst
                    # "es folgt noch eins" (so stueckelt der Minecraft-Server)
                    out = body
                    while len(body.encode("utf-8")) >= 4096:
                        self.sock.settimeout(0.3)      # genau 4096 Byte ohne Fortsetzung: nicht haengen
                        try:
                            got, _typ, body = self._recv()
                        except socket.timeout:
                            break
                        finally:
                            self.sock.settimeout(self.timeout)
                        out += body
                    if got != rid:
                        raise RconError("Antwort passt nicht zur Anfrage")
                    dt = (time.perf_counter() - t0) * 1000.0
                    self.sent += 1
                    self.ms = dt if self.sent == 1 else 0.95 * self.ms + 0.05 * dt
                    return out
                except (OSError, struct.error, RconError) as e:
                    self.close()
                    if attempt or "zu lang" in str(e) or "Passwort" in str(e):
                        raise e if isinstance(e, RconError) else RconError(str(e)) from None
        raise RconError("nicht erreichbar")


class RconPool:
    """Verbindung(en) fuer viele unabhaengige Befehle (fill/particle). Standard: eine Verbindung -
    mit mehreren vertauscht der Minecraft-Server die Antworten (siehe oben).

    run_many(cmds, budget_s) verteilt die Befehle auf die Verbindungen und liefert je Befehl die
    Antwort oder None (nicht mehr geschickt, Zeitbudget verbraucht bzw. Verbindungsfehler)."""

    def __init__(self, host, port=25575, password="", size=1, timeout=5.0):
        self.conns = [Rcon(host, port, password, timeout) for _ in range(max(1, int(size)))]
        self.main = self.conns[0]
        self.errors = 0
        self.last_error = None

    def connect(self):
        self.main.connect()               # Fehler hier sollen sofort sichtbar sein
        for c in self.conns[1:]:
            try:
                c.connect()
            except RconError:
                pass                       # wird bei Bedarf neu versucht
        return self

    def close(self):
        for c in self.conns:
            c.close()

    def command(self, text):
        return self.main.command(text)

    @property
    def sent(self):
        return sum(c.sent for c in self.conns)

    @property
    def ms(self):
        used = [c.ms for c in self.conns if c.sent]
        return sum(used) / len(used) if used else 0.0

    def run_many(self, cmds, budget_s=None):
        n = len(cmds)
        out = [None] * n
        if n == 0:
            return out
        deadline = None if budget_s is None else time.monotonic() + budget_s
        nxt = [0]
        lock = threading.Lock()

        def work(conn):
            while True:
                with lock:
                    i = nxt[0]
                    if i >= n or (deadline is not None and time.monotonic() > deadline):
                        return
                    nxt[0] = i + 1
                try:
                    out[i] = conn.command(cmds[i])
                except RconError as e:
                    self.errors += 1
                    self.last_error = str(e)
                    return

        k = min(len(self.conns), n)
        if k == 1:
            work(self.conns[0])
            return out
        threads = [threading.Thread(target=work, args=(c,), daemon=True) for c in self.conns[:k]]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        return out
