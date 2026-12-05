"""EIN Tastatur-Leser je Prozess, mehrere Abnehmer (Sprechtaste des Funks + Sim-Steuerung).

Zwei Leser auf demselben stdin wuerden sich gegenseitig Tasten "stehlen". Darum: KeyHub besitzt den einzigen echten Leser (die bewaehrte
Klasse aus fleet/sim/keyboard.py) und verteilt die Tasten:
  - Tasten, die ein Abnehmer beansprucht (claim, z.B. Funk: "f", "F", "v", "V"), bekommt nur er;
  - alle anderen Tasten bekommen die uebrigen Abnehmer (z.B. die Sim).

    hub = shared()
    funk = hub.view(claim="fFvV")          # Keyboard-kompatibel: start(), read(), close(), active, reason
    sim = hub.view()                       # so liest fleet/sources/sim.py die Tastatur
"""
import threading

_hub = None
_hub_lock = threading.Lock()


def _real_keyboard_class():
    try:
        from fleet.sim import keyboard as kbmod
    except Exception:
        return None
    return kbmod.Keyboard


class KeyView:
    """Sicht eines Abnehmers - gleiche Schnittstelle wie fleet.sim.keyboard.Keyboard."""

    def __init__(self, hub=None, claim=()):
        self.hub = hub or shared()
        self.claim = set(claim or ())
        self.active = False
        self.reason = ""
        self._buf = []

    def start(self):
        ok = self.hub._attach(self)
        self.active = ok
        self.reason = "" if ok else self.hub.reason
        return ok

    def read(self):
        if not self.active:
            return []
        self.hub._pump()
        with self.hub.lock:
            out, self._buf = self._buf, []
        return out

    def close(self):
        if self.active:
            self.active = False
            self.hub._detach(self)



class KeyHub:
    def __init__(self, keyboard_cls=None):
        self.lock = threading.RLock()
        self.views = []
        self.kb = None
        self.reason = ""
        self._cls = keyboard_cls

    def view(self, claim=()):
        return KeyView(self, claim)

    def _attach(self, v):
        with self.lock:
            if self.kb is None:
                cls = self._cls or _real_keyboard_class()
                if cls is None:
                    self.reason = "Tastaturmodul fleet/sim/keyboard.py fehlt"
                    return False
                kb = cls()
                if not kb.start():
                    self.reason = kb.reason or "keine Tastatur"
                    return False
                self.kb = kb
            if v not in self.views:
                self.views.append(v)
            return True

    def _detach(self, v):
        with self.lock:
            if v in self.views:
                self.views.remove(v)
            if not self.views and self.kb is not None:
                self.kb.close()
                self.kb = None

    def _pump(self):
        """Neue Tasten vom echten Leser holen und verteilen (KeyboardInterrupt geht durch)."""
        with self.lock:
            if self.kb is None:
                return
            keys = self.kb.read()
            for k in keys:
                owners = [v for v in self.views if k in v.claim]
                targets = owners[:1] if owners else [v for v in self.views if not v.claim]
                for v in targets:
                    v._buf.append(k)

    def close(self):
        with self.lock:
            for v in list(self.views):
                v.active = False
            self.views = []
            if self.kb is not None:
                self.kb.close()
                self.kb = None


def shared():
    global _hub
    with _hub_lock:
        if _hub is None:
            _hub = KeyHub()
        return _hub

