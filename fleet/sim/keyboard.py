"""Tastaturabfrage im Terminal ohne Enter, ohne Echo (nur Standardbibliothek).

Windows: msvcrt.kbhit/getwch (Pfeiltasten kommen als Praefix '\\x00'/'\\xe0' + Code).
POSIX:   termios + tty.setcbreak + select; der alte Terminalzustand wird in close() wiederhergestellt,
         zusaetzlich per atexit (auch nach Strg+C oder Absturz). setcbreak laesst ISIG an -> Strg+C
         loest weiterhin KeyboardInterrupt aus, und die Ausgabe ("\\r"-Statuszeile) bleibt unveraendert.

    kb = Keyboard()
    kb.start()          # False, wenn keine Tastatur (z.B. stdin umgeleitet)
    for k in kb.read(): # nicht blockierend: 'w', 'W', ' ', '\\t', 'UP', 'DOWN', 'LEFT', 'RIGHT', 'ESC'
        ...
    kb.close()
Gibt nichts aus - die Statuszeile des Senders bleibt allein zustaendig fuer die Anzeige.
"""
import atexit
import os
import sys

_WIN_ARROWS = {"H": "UP", "P": "DOWN", "K": "LEFT", "M": "RIGHT"}
_ANSI_ARROWS = {"A": "UP", "B": "DOWN", "D": "LEFT", "C": "RIGHT"}


class Keyboard:
    def __init__(self):
        self.active = False
        self.reason = ""
        self._fd = None
        self._old = None
        self._buf = ""

    def start(self):
        try:
            if os.name == "nt":
                import msvcrt  # noqa: F401
                if not sys.stdin or not sys.stdin.isatty():
                    self.reason = "keine Konsole (stdin umgeleitet)"
                    return False
                self.active = True
                return True
            import termios
            import tty
            if not sys.stdin or not sys.stdin.isatty():
                self.reason = "kein Terminal (stdin umgeleitet)"
                return False
            self._fd = sys.stdin.fileno()
            self._old = termios.tcgetattr(self._fd)
            tty.setcbreak(self._fd)
            atexit.register(self.close)
            self.active = True
            return True
        except Exception as e:     # z.B. IDE-Konsole ohne echtes Terminal
            self.reason = f"{type(e).__name__}: {e}"
            self.active = False
            return False

    def read(self):
        """Alle seit dem letzten Aufruf gedrueckten Tasten (Liste), blockiert nicht."""
        if not self.active:
            return []
        if os.name == "nt":
            return self._read_win()
        return self._read_posix()

    def _read_win(self):
        import msvcrt
        out = []
        for _ in range(64):
            if not msvcrt.kbhit():
                break
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):
                code = msvcrt.getwch()
                if code in _WIN_ARROWS:
                    out.append(_WIN_ARROWS[code])
                continue
            if ch == "\x03":
                raise KeyboardInterrupt
            out.append("ESC" if ch == "\x1b" else ch)
        return out

    def _read_posix(self):
        import select
        data = ""
        while select.select([self._fd], [], [], 0)[0]:
            chunk = os.read(self._fd, 64)
            if not chunk:
                break
            data += chunk.decode("utf-8", "ignore")
        s = self._buf + data
        self._buf = ""
        out, i = [], 0
        while i < len(s):
            ch = s[i]
            if ch == "\x1b":
                if i + 2 < len(s) and s[i + 1] in "[O":       # Pfeiltaste: ESC [ A
                    if s[i + 2] in _ANSI_ARROWS:
                        out.append(_ANSI_ARROWS[s[i + 2]])
                    i += 3
                    continue
                if i + 1 < len(s) and s[i + 1] in "[O":       # Folge noch unvollstaendig -> naechstes Mal
                    self._buf = s[i:]
                    break
                out.append("ESC")
                i += 1
                continue
            out.append(ch)
            i += 1
        return out

    def close(self):
        if self._old is not None and self._fd is not None:
            try:
                import termios
                termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)
            except Exception:
                pass
            self._old = None
        self.active = False
