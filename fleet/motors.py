"""Motoren der Zwei-Motor-Halterung (Schwenken + Kippen der Lidar-Messebene).

Nur Standardbibliothek (pyserial erst in SerialMotors.connect), damit der 3D-Sender ohne numpy laeuft.
Gelenkwinkel j1, j2 in Grad wie in fleet.kinematics (Standard-Achsen ["z", "x"]: j1 = Schwenken/pan,
j2 = Kippen/tilt; j2 = 0 = Messebene waagrecht).

Bausteine
---------
Sweep-Muster   reine Funktionen der Zeit seit Sweep-Start -> (j1, j2), stueckweise linear
               (der Server interpoliert die Gelenke innerhalb einer Umdrehung linear zwischen
               joints0/joints1 - Knicke gibt es nur an den Umkehrpunkten):
                 fixed     feste Stellung (--pan, --tilt), z.B. 0/0 = waagrecht wie 2D
                 tilt      Kippen dreieckfoermig tilt_min..tilt_max bei festem pan
                 roll180   Kippen 0..180..0 Grad bei festem pan - jede Halbperiode deckt allein die
                           ganze Kugel ab (Achse x liegt immer in der Messebene)
                 pan_tilt  Raster: Kippen schnell (period), Schwenken langsam (pan_period), beides Dreieck
                 spin      Kippen endlos mit konstanter Geschwindigkeit (nur Schrittmotor + Schleifring;
                           Winkel werden NICHT auf 0..360 gefaltet, damit die lineare Interpolation stimmt)
MotorDriver    Schnittstelle: connect, set_target, start_sweep, stop, home, read, angles_at, close.
               Haelt einen Positionsverlauf (Host-Uhr time.monotonic) und interpoliert daraus die
               Gelenkwinkel zu beliebigen Zeitpunkten (Anfang/Ende jeder Lidar-Umdrehung).
SimMotors      virtuelle Motoren mit Geschwindigkeits-/Beschleunigungsgrenze (Tests, Simulation, --motors sim)
SerialMotors   Mikrocontroller ueber ASCII-Zeilenprotokoll (siehe unten, Firmware firmware/mount3d/)

Zeilenprotokoll (115200 Baud 8N1, ASCII, Zeilenende "\\n", "\\r" wird ignoriert, max. 63 Zeichen)
--------------------------------------------------------------------------------------------------
Jede Zeile darf eine Pruefsumme "*HH" tragen: XOR aller Bytes vor dem "*", zwei Hex-Ziffern
(wie NMEA). Mit Pruefsumme muss sie stimmen, sonst wird die Zeile verworfen; ohne Pruefsumme
wird sie angenommen (Handbetrieb im seriellen Monitor). Der Host sendet immer mit Pruefsumme,
die Firmware antwortet immer mit Pruefsumme. Zahlen dezimal mit Punkt, Winkel in Grad.

Host -> Controller                          Antwort
    V?                                      V mount3d <proto> <motor> <lag_ms> <j1min> <j1max> <j2min> <j2max>
                                              <v1max> <v2max> <a1max> <a2max>
                                              motor = servo|stepper, lag_ms = geschaetzte Nachlaufzeit
                                              zwischen gemeldeter und wirklicher Stellung (Servos ohne Rueckmeldung)
    P?                                      P <t_ms> <j1> <j2> <zustand>   (eine Position)
    R <hz>                                  OK R        Positionsstrom mit hz Zeilen/s (0 = aus, max. 200)
    M <j1> <j2>                             OK M        Ziel anfahren (mit v/a-Grenzen), dann halten
    S TILT <pan> <tmin> <tmax> <period_s>   OK S        Kipp-Dreieck (roll180 = S TILT 0 0 180 12)
    S RASTER <pmin> <pmax> <tmin> <tmax> <tperiod_s> <pperiod_s>   OK S
    S SPIN <pan> <period_s>                 OK S        Kippen endlos, 360 Grad je period_s (ERR bei Servos)
    X                                       OK X        sofort anhalten (aktuelle Stellung halten)
    H                                       OK H        Nullstellung 0/0 anfahren und halten
    Fehler: ERR <befehl> <text>  (befehl = erster Buchstabe des Befehls, "?" wenn unbekannt)
Controller -> Host (unaufgefordert)
    P <t_ms> <j1> <j2> <zustand>            Positionsstrom, t_ms = millis() des Controllers (uint32, laeuft
                                              nach 49 Tagen ueber - der Host wickelt ab), zustand I=haelt
                                              M=faehrt S=Sweep
    # <text>                                Meldung/Log (z.B. "# mount3d bereit" nach dem Reset)
Ziele ausserhalb der Grenzen klemmt der Controller (Meldung "# geklemmt").

Zeitabgleich: der Host ordnet jeder P-Zeile ihre Ankunftszeit zu und schaetzt den Uhrversatz
Controller -> Host als kleinste beobachtete Differenz (Ankunft - t_ms) im gleitenden Fenster
(DeviceClock). Damit liegen Motorstellungen und Lidar-Umdrehungen auf derselben monotonen Uhr.
"""
import bisect
import math
import threading
import time

PROTO_VERSION = 1
DEFAULT_BAUD = 115200
DEFAULT_RATE_HZ = 100

# --- Sweep-Muster (reine Funktionen) ----------------------------------------------------------


def tri(t, period, lo, hi):
    """Dreieck lo -> hi -> lo mit Periode period (s), beginnt bei lo. Stueckweise linear."""
    if period <= 0:
        return lo
    ph = (t / period) % 1.0
    return lo + (hi - lo) * (2.0 * ph if ph < 0.5 else 2.0 - 2.0 * ph)


def pattern_fixed(t, pan=0.0, tilt=0.0):
    return (pan, tilt)


def pattern_tilt(t, pan=0.0, tilt_min=-45.0, tilt_max=45.0, period=6.0):
    return (pan, tri(t, period, tilt_min, tilt_max))


def pattern_pan_tilt(t, pan_min=-90.0, pan_max=90.0, tilt_min=-45.0, tilt_max=45.0, period=4.0, pan_period=40.0):
    return (tri(t, pan_period, pan_min, pan_max), tri(t, period, tilt_min, tilt_max))


def pattern_spin(t, pan=0.0, period=6.0):
    return (pan, 360.0 * t / period if period > 0 else 0.0)


# Name -> (Funktion, Standardparameter). roll180 = tilt mit 0..180.
SWEEPS = {
    "fixed":    (pattern_fixed, {"pan": 0.0, "tilt": 0.0}),
    "tilt":     (pattern_tilt, {"pan": 0.0, "tilt_min": -45.0, "tilt_max": 45.0, "period": 6.0}),
    "roll180":  (pattern_tilt, {"pan": 0.0, "tilt_min": 0.0, "tilt_max": 180.0, "period": 12.0}),
    "pan_tilt": (pattern_pan_tilt, {"pan_min": -90.0, "pan_max": 90.0, "tilt_min": -45.0, "tilt_max": 45.0,
                                    "period": 4.0, "pan_period": 40.0}),
    "spin":     (pattern_spin, {"pan": 0.0, "period": 6.0}),
}


class Sweep:
    """Ein Sweep-Muster mit Parametern. at(t) mit t = Sekunden seit Sweep-Start -> (j1, j2)."""

    def __init__(self, name="roll180", **params):
        if name not in SWEEPS:
            raise ValueError(f"Sweep '{name}' unbekannt ({', '.join(SWEEPS)})")
        self.name = name
        self.func, defaults = SWEEPS[name]
        self.params = dict(defaults)
        for k, v in params.items():
            if v is None:
                continue
            if k not in defaults:
                raise ValueError(f"Sweep {name}: Parameter '{k}' unbekannt ({', '.join(defaults)})")
            self.params[k] = float(v)
        for k in ("period", "pan_period"):
            if k in self.params and self.params[k] <= 0:
                raise ValueError(f"Sweep {name}: {k} muss > 0 sein")

    def at(self, t):
        return self.func(t, **self.params)

    def speeds(self):
        """Hoechste Gelenkgeschwindigkeit (Grad/s) je Gelenk ausserhalb der Umkehrpunkte."""
        p = self.params
        if self.name == "fixed":
            return (0.0, 0.0)
        if self.name == "spin":
            return (0.0, 360.0 / p["period"])
        v2 = 2.0 * abs(p["tilt_max"] - p["tilt_min"]) / p["period"]
        v1 = 2.0 * abs(p["pan_max"] - p["pan_min"]) / p["pan_period"] if self.name == "pan_tilt" else 0.0
        return (v1, v2)

    def bounds(self):
        """Bereich je Gelenk ((lo, hi), (lo, hi)); None = unbegrenzt (spin). Die Motoren benutzen ihn im
        Sweep als Anschlag, damit sie an den Umkehrpunkten nicht ueber das Muster hinausschiessen."""
        p = self.params
        if self.name == "fixed":
            return ((p["pan"], p["pan"]), (p["tilt"], p["tilt"]))
        if self.name == "spin":
            return ((p["pan"], p["pan"]), None)
        t = (min(p["tilt_min"], p["tilt_max"]), max(p["tilt_min"], p["tilt_max"]))
        if self.name == "pan_tilt":
            return ((min(p["pan_min"], p["pan_max"]), max(p["pan_min"], p["pan_max"])), t)
        return ((p["pan"], p["pan"]), t)

    def command(self):
        """Befehlszeile fuer den Controller (ohne Pruefsumme)."""
        p = self.params
        if self.name == "fixed":
            return f"M {p['pan']:.2f} {p['tilt']:.2f}"
        if self.name in ("tilt", "roll180"):
            return f"S TILT {p['pan']:.2f} {p['tilt_min']:.2f} {p['tilt_max']:.2f} {p['period']:.3f}"
        if self.name == "pan_tilt":
            return (f"S RASTER {p['pan_min']:.2f} {p['pan_max']:.2f} {p['tilt_min']:.2f} {p['tilt_max']:.2f} "
                    f"{p['period']:.3f} {p['pan_period']:.3f}")
        return f"S SPIN {p['pan']:.2f} {p['period']:.3f}"

    def describe(self):
        return self.name + " " + " ".join(f"{k}={v:g}" for k, v in self.params.items())


# --- Kommandozeile (gemeinsam fuer live3d und die 3D-Simulation) -------------------------------


def _add_arg(parser, *flags, **kw):
    """Option nur ergaenzen, wenn der Parser sie noch nicht hat (Quellen teilen sich Optionen)."""
    if any(f in getattr(parser, "_option_string_actions", {}) for f in flags):
        return
    parser.add_argument(*flags, **kw)


def add_sweep_args(parser):
    _add_arg(parser, "--sweep", default="roll180", choices=list(SWEEPS),
             help="Bewegungsmuster der Halterung (Standard roll180: Kippen 0..180 Grad, deckt die Kugel ab)")
    _add_arg(parser, "--pan", type=float, default=None, help="Grad, fester Schwenkwinkel (fixed/tilt/roll180/spin)")
    _add_arg(parser, "--tilt", type=float, default=None, help="Grad, fester Kippwinkel (nur fixed)")
    _add_arg(parser, "--tilt-min", type=float, default=None, help="Grad, unteres Ende des Kippens")
    _add_arg(parser, "--tilt-max", type=float, default=None, help="Grad, oberes Ende des Kippens")
    _add_arg(parser, "--pan-min", type=float, default=None, help="Grad (pan_tilt)")
    _add_arg(parser, "--pan-max", type=float, default=None, help="Grad (pan_tilt)")
    _add_arg(parser, "--sweep-period", type=float, default=None,
             help="s, Periode des Kippens hin und zurueck (roll180 12, tilt 6, pan_tilt 4) bzw. 360 Grad bei spin")
    _add_arg(parser, "--pan-period", type=float, default=None, help="s, Periode des Schwenkens (pan_tilt, 40)")


def sweep_from_args(args):
    g = lambda k: getattr(args, k, None)   # noqa: E731
    name = g("sweep") or "roll180"
    names = set(SWEEPS[name][1]) if name in SWEEPS else set()
    cand = {"pan": g("pan"), "tilt": g("tilt"), "tilt_min": g("tilt_min"), "tilt_max": g("tilt_max"),
            "pan_min": g("pan_min"), "pan_max": g("pan_max"), "period": g("sweep_period"),
            "pan_period": g("pan_period")}
    return Sweep(name, **{k: v for k, v in cand.items() if k in names})


def add_mount_args(parser):
    _add_arg(parser, "--mount-height", type=float, default=1.2, help="m, Hoehe des Drehpunkts ueber dem Boden")
    _add_arg(parser, "--mount-axes", default="z,x",
             help="Drehachsen Gelenk 1 (aussen), Gelenk 2 (innen), je x/y/z (Standard z,x = Schwenken, Kippen)")
    _add_arg(parser, "--lidar-offset", default="0,0,0",
             help="m, optisches Zentrum im Rahmen nach beiden Gelenken: x,y,z")


def mount_from_args(args):
    """mount-dict nach fleet.kinematics (ohne numpy; der Server normalisiert/prueft es)."""
    axes = [a.strip().lower() for a in str(getattr(args, "mount_axes", "z,x") or "z,x").split(",")]
    off = [float(v) for v in str(getattr(args, "lidar_offset", "0,0,0") or "0,0,0").split(",")]
    if len(axes) != 2 or any(a not in ("x", "y", "z") for a in axes):
        raise ValueError("--mount-axes: zwei aus x/y/z, z.B. z,x")
    if len(off) != 3:
        raise ValueError("--lidar-offset: drei Zahlen x,y,z")
    h = getattr(args, "mount_height", 1.2)
    return {"type": "two_axis", "axes": axes, "lidar_offset": off, "height": float(1.2 if h is None else h)}


# --- Bewegungsregler (gleich in SimMotors und Firmware) ---------------------------------------

KP = 20.0   # 1/s, Rueckfuehrung des Folgefehlers (Zeitkonstante 50 ms)


def axis_step(pos, vel, target, v_ff, dt, vmax, amax, lo=None, hi=None):
    """Ein Regelschritt einer Achse: Geschwindigkeitsvorsteuerung + Rueckfuehrung, begrenzt auf
    vmax (Grad/s) und amax (Grad/s^2). Rueckfuehrung ueber die Bremskurve
    v(e) = sqrt(2 a e + (a/KP)^2) - a/KP: weit weg ~ sqrt(2 a e), nah am Ziel ~ KP e, und die zum
    Abbremsen noetige Verzoegerung bleibt immer < a -> Ziele werden ohne Ueberschwingen erreicht. -> (pos, vel)"""
    e = target - pos
    c = amax / KP
    corr = math.sqrt(2.0 * amax * abs(e) + c * c) - c
    v_des = max(-vmax, min(vmax, v_ff + math.copysign(corr, e)))
    dv = max(-amax * dt, min(amax * dt, v_des - vel))
    vel += dv
    pos += vel * dt
    if lo is not None and pos < lo:
        pos, vel = lo, 0.0
    if hi is not None and pos > hi:
        pos, vel = hi, 0.0
    return pos, vel


# --- Schnittstelle --------------------------------------------------------------------------


class MotorDriver:
    """Gemeinsame Schnittstelle. Zeiten immer auf der Host-Uhr time.monotonic() (bzw. der
    Simulationsuhr bei SimMotors(clock=None)).

    limits: ((j1min, j1max), (j2min, j2max)) Grad oder None (unbegrenzt)
    """
    name = "base"
    HIST_MAX = 4000            # Proben im Positionsverlauf (bei 100 Hz 40 s, bei SimMotors 8 s)

    def __init__(self, limits=None):
        self.limits = limits
        self._ht, self._h1, self._h2 = [], [], []
        self._hlock = threading.Lock()

    # Befehle
    def connect(self):
        pass

    def set_target(self, j1, j2):
        raise NotImplementedError

    def start_sweep(self, sweep):
        raise NotImplementedError

    def stop(self):
        """Sofort anhalten und aktuelle Stellung halten."""
        raise NotImplementedError

    def home(self):
        """Nullstellung (0, 0) anfahren."""
        self.set_target(0.0, 0.0)

    def close(self):
        pass

    def status(self):
        return self.name

    # Positionsverlauf
    def _push(self, t, j1, j2):
        with self._hlock:
            if self._ht and t <= self._ht[-1]:
                return False
            self._ht.append(t)
            self._h1.append(j1)
            self._h2.append(j2)
            if len(self._ht) > 2 * self.HIST_MAX:
                del self._ht[:self.HIST_MAX], self._h1[:self.HIST_MAX], self._h2[:self.HIST_MAX]
            return True

    def _clear_history(self):
        with self._hlock:
            self._ht, self._h1, self._h2 = [], [], []

    def history(self, t0=None):
        """(ts, j1s, j2s) als Listen, ab der letzten Probe vor t0 (alles bei t0=None)."""
        with self._hlock:
            k = 0 if t0 is None else max(0, bisect.bisect_right(self._ht, t0) - 1)
            return self._ht[k:], self._h1[k:], self._h2[k:]

    def latest_time(self):
        """Zeit der neuesten bekannten Stellung (None ohne Daten)."""
        with self._hlock:
            return self._ht[-1] if self._ht else None

    def read(self):
        """Neueste Stellung (t, j1, j2) oder None."""
        with self._hlock:
            return (self._ht[-1], self._h1[-1], self._h2[-1]) if self._ht else None

    def angles_at(self, t, max_extrapolate=0.05):
        """Gelenkwinkel zur Zeit t, linear interpoliert; vor der ersten Probe deren Wert, nach der
        letzten hoechstens max_extrapolate s linear weitergefuehrt. None ohne Daten."""
        with self._hlock:
            ts = self._ht
            n = len(ts)
            if n == 0:
                return None
            k = bisect.bisect_right(ts, t)
            if k == 0:
                return (self._h1[0], self._h2[0])
            if k >= n:
                if n < 2:
                    return (self._h1[-1], self._h2[-1])
                dtl = ts[-1] - ts[-2]
                f = min(t - ts[-1], max_extrapolate) / dtl if dtl > 0 else 0.0
                return (self._h1[-1] + f * (self._h1[-1] - self._h1[-2]),
                        self._h2[-1] + f * (self._h2[-1] - self._h2[-2]))
            t0, t1 = ts[k - 1], ts[k]
            f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            return (self._h1[k - 1] + f * (self._h1[k] - self._h1[k - 1]),
                    self._h2[k - 1] + f * (self._h2[k] - self._h2[k - 1]))


# --- Virtuelle Motoren ----------------------------------------------------------------------


class SimMotors(MotorDriver):
    """Virtuelle Motoren: folgen dem Ziel bzw. Sweep mit Geschwindigkeits- und Beschleunigungsgrenze.

    clock=time.monotonic: Echtzeit (--motors sim im Sender). clock=None: Zeit wird nur ueber
    angles_at(t)/set_target(..., t=) vorgegeben (Simulation mit eigener Uhr). Die Stellung ist eine
    deterministische Funktion der Zeit; intern wird mit dt integriert und jeder Schritt im Verlauf
    abgelegt. Anfragen in die Zukunft integrieren weiter, in die Vergangenheit lesen den Verlauf.
    """
    name = "sim"
    MAX_GAP = 10.0     # s, groessere Zeitspruenge werden nicht integriert (Stellung springt aufs Ziel)

    def __init__(self, vmax=(300.0, 300.0), amax=(1500.0, 1500.0), limits=None, clock=time.monotonic,
                 dt=0.002, start=(0.0, 0.0)):
        super().__init__(limits)
        self.vmax = tuple(float(v) for v in (vmax if isinstance(vmax, (tuple, list)) else (vmax, vmax)))
        self.amax = tuple(float(v) for v in (amax if isinstance(amax, (tuple, list)) else (amax, amax)))
        self.clock, self.dt = clock, float(dt)
        self.pos = [float(start[0]), float(start[1])]
        self.vel = [0.0, 0.0]
        self._t = None                     # Zeit des Integrationszustands
        self._mode = ("hold", (self.pos[0], self.pos[1]))
        self._lock = threading.RLock()

    def _now(self, t):
        if t is not None:
            return float(t)
        return self.clock() if self.clock else self._t

    def connect(self):
        if self.clock:
            self._init_time(self.clock())

    def _init_time(self, t):
        if self._t is None:
            self._t = float(t)
            self._push(self._t, self.pos[0], self.pos[1])
            if self._mode[0] == "sweep" and self._mode[2] is None:
                self._mode = ("sweep", self._mode[1], self._t)

    def _clip(self, j, i):
        if self.limits is None:
            return j
        lo, hi = self.limits[i]
        return max(lo, min(hi, j))

    def _target(self, t):
        """Ziel und Ziel-Geschwindigkeit zur Zeit t."""
        if self._mode[0] == "hold":
            return self._mode[1], (0.0, 0.0)
        sweep, t0 = self._mode[1], self._mode[2]
        a = sweep.at(t - t0)
        b = sweep.at(t - t0 + 1e-3)
        return a, ((b[0] - a[0]) / 1e-3, (b[1] - a[1]) / 1e-3)

    def _advance(self, t):
        if self._t is None:
            self._init_time(t)
            return
        if t <= self._t:
            return
        if t - self._t > self.MAX_GAP:
            tgt, v = self._target(t)
            self.pos = [self._clip(tgt[0], 0), self._clip(tgt[1], 1)]
            self.vel = list(v)
            self._t = t
            self._push(t, self.pos[0], self.pos[1])
            return
        lim = [list(self.limits[i]) if self.limits else [None, None] for i in (0, 1)]
        if self._mode[0] == "sweep":                      # Musterbereich als Anschlag (wie die Firmware)
            for i, b in enumerate(self._mode[1].bounds()):
                if b is not None:
                    lim[i][0] = b[0] if lim[i][0] is None else max(lim[i][0], b[0])
                    lim[i][1] = b[1] if lim[i][1] is None else min(lim[i][1], b[1])
        while self._t < t:
            dt = min(self.dt, t - self._t)
            if dt < 1e-9:
                break
            tn = self._t + dt
            tgt, vff = self._target(tn)
            for i in (0, 1):
                self.pos[i], self.vel[i] = axis_step(self.pos[i], self.vel[i], self._clip(tgt[i], i), vff[i], dt,
                                                     self.vmax[i], self.amax[i], lim[i][0], lim[i][1])
            self._t = tn
            self._push(tn, self.pos[0], self.pos[1])

    # Befehle (t optional: Zeitpunkt des Befehls, Standard = jetzt)
    def set_target(self, j1, j2, t=None):
        with self._lock:
            t = self._now(t)
            if t is not None:
                self._advance(t)
            self._mode = ("hold", (self._clip(float(j1), 0), self._clip(float(j2), 1)))

    def start_sweep(self, sweep, t=None, snap=False):
        """Sweep starten (Zeit 0 des Musters = t bzw. jetzt). snap=True: Stellung sofort auf den
        Musteranfang setzen (nur sinnvoll vor der ersten Bewegung, z.B. Simulationsstart)."""
        with self._lock:
            t = self._now(t)
            if t is not None:
                self._advance(t)
            self._mode = ("sweep", sweep, t)
            if snap:
                a = sweep.at(0.0)
                self.pos = [self._clip(a[0], 0), self._clip(a[1], 1)]
                self.vel = [0.0, 0.0]
                self._clear_history()
                if self._t is not None:
                    self._push(self._t, self.pos[0], self.pos[1])

    def stop(self, t=None):
        with self._lock:
            t = self._now(t)
            if t is not None:
                self._advance(t)
            self._mode = ("hold", (self.pos[0], self.pos[1]))
            self.vel = [0.0, 0.0]

    def home(self, t=None):
        self.set_target(0.0, 0.0, t)

    def angles_at(self, t, max_extrapolate=0.05):
        with self._lock:
            self._advance(float(t))
            return super().angles_at(t, max_extrapolate)

    def read(self):
        with self._lock:
            if self.clock:
                self._advance(self.clock())
            return super().read()

    def latest_time(self):
        with self._lock:
            if self.clock:
                self._advance(self.clock())
            return super().latest_time()

    def status(self):
        r = super().read()
        mode = self._mode[1].name if self._mode[0] == "sweep" else "haelt"
        return f"Motoren sim ({mode})" + (f" j=({r[1]:.1f}, {r[2]:.1f})" if r else "")


# --- Serielles Protokoll --------------------------------------------------------------------


def checksum(body):
    x = 0
    for b in body.encode("ascii", "replace"):
        x ^= b
    return f"{x:02X}"


def with_checksum(body):
    return f"{body}*{checksum(body)}"


def parse_line(line):
    """Eine Zeile vom Controller -> dict oder None (leer, kaputt, Pruefsumme falsch, unbekannt).

    {"type": "P", "t_ms": int, "j1": float, "j2": float, "state": str}
    {"type": "OK", "cmd": str} / {"type": "ERR", "cmd": str, "text": str}
    {"type": "V", "proto": int, "motor": str, "lag_ms": float, "limits": ((..),(..)), "vmax": (..), "amax": (..)}
    {"type": "#", "text": str}
    """
    if isinstance(line, (bytes, bytearray)):
        line = line.decode("ascii", "replace")
    line = line.strip()
    if not line:
        return None
    if line.startswith("#"):
        return {"type": "#", "text": line[1:].strip()}
    if "*" in line:
        body, _, cs = line.rpartition("*")
        if len(cs) != 2 or cs.upper() != checksum(body):
            return None
        line = body.strip()
    parts = line.split()
    if not parts:
        return None
    typ = parts[0].upper()
    try:
        if typ == "P" and len(parts) >= 4:
            t_ms, j1, j2 = int(parts[1]), float(parts[2]), float(parts[3])
            if t_ms < 0 or t_ms >= 1 << 32 or not (math.isfinite(j1) and math.isfinite(j2)):
                return None
            return {"type": "P", "t_ms": t_ms, "j1": j1, "j2": j2, "state": parts[4] if len(parts) > 4 else "?"}
        if typ == "OK":
            return {"type": "OK", "cmd": parts[1].upper() if len(parts) > 1 else ""}
        if typ == "ERR":
            return {"type": "ERR", "cmd": parts[1].upper() if len(parts) > 1 else "", "text": " ".join(parts[2:])}
        if typ == "V" and len(parts) >= 13 and parts[1] == "mount3d":
            f = [float(v) for v in parts[5:13]]
            return {"type": "V", "proto": int(parts[2]), "motor": parts[3], "lag_ms": float(parts[4]),
                    "limits": ((f[0], f[1]), (f[2], f[3])), "vmax": (f[4], f[5]), "amax": (f[6], f[7])}
    except ValueError:
        return None
    return None


class DeviceClock:
    """Controller-Millisekunden -> Host-Uhr. Versatz = kleinste (Ankunft - Geraetezeit) im
    gleitenden Fenster: die Uebertragung kann nur verzoegern, nie verfruehen. Wickelt den
    32-Bit-Ueberlauf von millis() ab und erkennt einen Neustart des Controllers (Zeit springt zurueck)."""

    def __init__(self, window=2.0):
        self.window = window
        self._samples = []          # (t_dev_s, offset)
        self._wrap = 0
        self._last_ms = None
        self.resets = 0

    def device_seconds(self, t_ms):
        if self._last_ms is not None and t_ms < self._last_ms:
            if self._last_ms - t_ms > (1 << 31):
                self._wrap += 1 << 32            # Ueberlauf
            else:
                self._wrap, self._samples = 0, []  # Neustart des Controllers
                self.resets += 1
        self._last_ms = t_ms
        return (t_ms + self._wrap) / 1000.0

    def to_host(self, t_ms, t_arrival):
        """-> (Host-Zeit der Probe, war_neustart)"""
        r0 = self.resets
        td = self.device_seconds(t_ms)
        s = self._samples
        s.append((td, t_arrival - td))
        k = 0
        while k < len(s) and s[k][0] < td - self.window:
            k += 1
        if k:
            del s[:k]
        return td + min(o for _, o in s), self.resets != r0


class SerialMotors(MotorDriver):
    """Mikrocontroller mit firmware/mount3d (oder kompatibel) am seriellen Port.

    port   z.B. "COM7" oder "/dev/ttyACM0"; ser = bereits geoeffnetes serial-artiges Objekt
           (readline(), write(bytes), close()) - fuer Tests.
    lag    s, Nachlauf der wirklichen Stellung hinter der gemeldeten (None = Wert aus der V-Zeile).
    """
    name = "serial"

    def __init__(self, port=None, baud=DEFAULT_BAUD, rate_hz=DEFAULT_RATE_HZ, lag=None, ser=None,
                 boot_wait=2.5, timeout=0.5, log=None):
        super().__init__(None)
        self.port, self.baud, self.rate_hz = port, baud, rate_hz
        self.lag_override = lag
        self.lag = lag or 0.0
        self.ser = ser
        self.boot_wait, self.timeout = boot_wait, timeout
        self.log = log or (lambda text: None)
        self.info = None
        self.clock = DeviceClock()
        self.lines = self.bad = self.samples = 0
        self.last_state = "?"
        self.last_error = None
        self._replies = []
        self._cv = threading.Condition()
        self._wlock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread = None
        self._rate_t, self._rate_n, self.rate_meas = time.monotonic(), 0, 0.0

    # Verbindung
    def connect(self):
        if self.ser is None:
            import serial

            try:
                self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
            except serial.SerialException as e:
                raise SystemExit(f"Motor-Controller an {self.port} nicht erreichbar: {e}") from None
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        # Arduino Uno & Co. starten beim Oeffnen neu: auf Banner/Antwort warten, V? wiederholen
        t0 = time.monotonic()
        while self.info is None and time.monotonic() - t0 < self.boot_wait + 1.0:
            self._send("V?")
            with self._cv:
                self._cv.wait_for(lambda: self.info is not None, timeout=0.3)
        if self.info is None:
            raise SystemExit(f"Motor-Controller an {self.port}: keine Antwort auf V? (Firmware mount3d geladen? "
                             f"Baudrate {self.baud}?)")
        if self.info["proto"] != PROTO_VERSION:
            self.log(f"Warnung: Controller spricht Protokoll {self.info['proto']}, erwartet {PROTO_VERSION}")
        self.limits = self.info["limits"]
        if self.lag_override is None:
            self.lag = self.info["lag_ms"] / 1000.0
        self._command(f"R {int(self.rate_hz)}")

    def close(self):
        if self.ser is not None and self._thread is not None:
            try:
                self._send("R 0")
            except Exception:
                pass
        self._stop_evt.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass

    # Senden
    def _send(self, body):
        data = (with_checksum(body) + "\n").encode("ascii")
        with self._wlock:
            self.ser.write(data)

    def _command(self, body, retries=2):
        """Befehl senden und auf OK/ERR mit gleichem Befehlsbuchstaben warten. Wirft RuntimeError."""
        letter = body.split()[0][0].upper()
        for _ in range(retries + 1):
            with self._cv:
                self._replies = [r for r in self._replies if r["cmd"] != letter]
            self._send(body)
            with self._cv:
                ok = self._cv.wait_for(lambda: any(r["cmd"] == letter for r in self._replies), timeout=self.timeout)
                if ok:
                    r = next(r for r in self._replies if r["cmd"] == letter)
                    self._replies.remove(r)
                    if r["type"] == "ERR":
                        self.last_error = f"{body}: {r['text']}"
                        raise RuntimeError(f"Controller: {self.last_error}")
                    return True
        self.last_error = f"{body}: keine Antwort"
        raise RuntimeError(f"Controller: {self.last_error}")

    def set_target(self, j1, j2):
        self._command(f"M {float(j1):.2f} {float(j2):.2f}")

    def start_sweep(self, sweep):
        self._command(sweep.command())

    def stop(self):
        self._command("X")

    def home(self):
        self._command("H")

    # Empfangen
    def _reader(self):
        while not self._stop_evt.is_set():
            try:
                raw = self.ser.readline()
            except Exception as e:   # Kabel gezogen o.ae.
                self.last_error = f"{type(e).__name__}: {e}"
                time.sleep(0.2)
                continue
            if raw:
                self.handle_line(raw, time.monotonic())

    def handle_line(self, raw, t_arrival):
        """Eine empfangene Zeile verarbeiten (auch direkt aufrufbar, z.B. in Tests)."""
        self.lines += 1
        msg = parse_line(raw)
        if msg is None:
            if (raw.strip() if isinstance(raw, (bytes, bytearray, str)) else raw):
                self.bad += 1
            return
        typ = msg["type"]
        if typ == "P":
            t_host, reset = self.clock.to_host(msg["t_ms"], t_arrival)
            if reset:
                self._clear_history()
                self.log("Motor-Controller neu gestartet")
            if self._push(t_host + self.lag, msg["j1"], msg["j2"]):
                self.samples += 1
                self._rate_n += 1
            self.last_state = msg["state"]
            dt = t_arrival - self._rate_t
            if dt >= 1.0:
                self.rate_meas, self._rate_t, self._rate_n = self._rate_n / dt, t_arrival, 0
        elif typ in ("OK", "ERR"):
            with self._cv:
                self._replies.append(msg)
                self._cv.notify_all()
        elif typ == "V":
            with self._cv:
                self.info = msg
                self._cv.notify_all()
        elif typ == "#":
            self.log("Controller: " + msg["text"])

    def status(self):
        r = self.read()
        if r is None:
            return f"Motoren {self.port}: keine Positionsdaten"
        age = (time.monotonic() - r[0]) * 1000.0
        err = f" | {self.last_error}" if self.last_error else ""
        return (f"Motoren {self.port}: {self.last_state} j=({r[1]:.1f}, {r[2]:.1f}) {self.rate_meas:.0f} Hz, "
                f"Alter {age:.0f} ms, kaputte Zeilen {self.bad}{err}")


def open_motors(spec, baud=DEFAULT_BAUD, vmax=300.0, amax=1500.0, lag=None, log=None):
    """--motors-Angabe -> MotorDriver (noch nicht verbunden): "sim" oder ein Port (COM7, /dev/ttyACM0)."""
    if spec in (None, "", "sim"):
        return SimMotors(vmax=vmax, amax=amax)
    return SerialMotors(spec, baud=baud, lag=lag, log=log)
