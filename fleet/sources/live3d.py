"""Quelle "live3d": RPLIDAR C1 auf der Zwei-Motor-Halterung (scan3d), nur Standardbibliothek + pyserial.

    py -3.13 fleet_client.py live3d --name A --motors COM7 --sweep roll180 --server http://192.168.0.10:8765
    py -3.13 fleet_client.py live3d --name A --port COM5 --motors COM7 --sweep tilt --tilt-min -30 --tilt-max 60
    py -3.13 fleet_client.py live3d --name T --fake captures/scan_20261204_210651.csv --motors sim --duration 10
    py -3.13 fleet_client.py live3d --list-ports

Ablauf je Umdrehung:
  Lidar   get_since(seq) -> (n, t_arr, pts); RevClock glaettet die (gebuendelten) Ankunftszeiten zu
          t_end auf der monotonen Uhr (bei --fake wird die Aufnahme-Uhr einmal auf time.monotonic()
          umgerechnet), Dauer = gemessene Umlaufdauer.
  Motoren MotorDriver haelt einen Positionsverlauf auf derselben monotonen Uhr (SerialMotors: Strom
          "P <t_ms> <j1> <j2>" mit Uhrabgleich, SimMotors: berechnet).
  joints0 = Stellung bei t_end - Dauer - lidar_latency, joints1 = Stellung bei t_end - lidar_latency.
  Eine Umdrehung wird erst verschickt, wenn der Motorverlauf ihr Ende abdeckt (hoechstens HOLD_MAX s
  Wartezeit); ohne frische Motordaten wird sie verworfen statt mit falschen Winkeln gesendet.

--fake braucht numpy (rplidar_c1.ReplaySource); die Geometrie ist dann natuerlich Unsinn (die Aufnahme
war waagrecht), der Datenweg bis zum Server aber derselbe wie mit Hardware.
"""
import argparse
import time

from fleet import motors as M
from fleet.protocol import Revolution
from fleet.sources.base import Source

try:                                    # RevClock gehoert dem Kern (frueher fleet_client.py)
    from fleet.sources.live import RevClock
except ImportError:                     # pragma: no cover
    try:
        from fleet_client import RevClock
    except ImportError:
        RevClock = None

C1_USB_IDS = {(0x10C4, 0xEA60)}  # Silicon Labs CP210x, USB-Adapter des RPLIDAR C1
HOLD_MAX = 0.3                   # s, so lange darf eine Umdrehung auf Motordaten warten
MOTOR_STALE = 0.25               # s, aeltere Motordaten gelten nicht mehr fuer eine Umdrehung


class _SimpleRevClock:
    """Notbehelf, falls RevClock nicht importierbar ist: Ankunftszeit + gleitende Umlaufdauer."""

    def __init__(self):
        self.period, self.last, self.last_seq = 0.1, None, None

    def __call__(self, seq, t_arrival):
        if self.last is not None and seq > self.last_seq:
            p = (t_arrival - self.last) / (seq - self.last_seq)
            if 0.04 < p < 0.25:
                self.period += 0.05 * (p - self.period)
        self.last, self.last_seq = t_arrival, seq
        return t_arrival


class _ListPorts(argparse.Action):
    def __init__(self, option_strings, dest, **kw):
        super().__init__(option_strings, dest, nargs=0, **kw)

    def __call__(self, parser, namespace, values, option_string=None):
        from serial.tools import list_ports

        for p in list_ports.comports():
            tag = "  <- RPLIDAR C1?" if (p.vid, p.pid) in C1_USB_IDS else ""
            print(f"{p.device}: {p.description}{tag}")
        parser.exit(0)


def find_lidar_port(exclude=None):
    """CP210x-Port des Lidars; der Port des Motor-Controllers wird ausgelassen."""
    from serial.tools import list_ports

    ports = [p for p in list_ports.comports() if p.device != exclude]
    c1 = [p for p in ports if (p.vid, p.pid) in C1_USB_IDS]
    if len(c1) == 1:
        return c1[0].device
    if not c1 and len(ports) == 1:
        return ports[0].device
    names = ", ".join(f"{p.device} ({p.description})" for p in ports) or "keine"
    raise SystemExit(f"Lidar-Port nicht eindeutig - bitte --port angeben. Gefunden: {names}")


class Live3DSource(Source):
    kind = "scan3d"
    name = "live3d"
    sim = False
    poll_interval = 0.01

    @classmethod
    def add_args(cls, p):
        add = lambda *f, **kw: M._add_arg(p, *f, **kw)   # noqa: E731
        add("--port", help="serieller Port des Lidars, z.B. COM5 (ohne: automatisch suchen)")
        add("--list-ports", action=_ListPorts, help="serielle Ports auflisten und beenden")
        add("--baud", type=int, default=460800, help="Baudrate des Lidars")
        add("--fake", metavar="CSV", help="Aufnahme statt Lidar (zusammen mit --motors sim ganz ohne Hardware)")
        add("--duration", type=float, default=0.0, help="nach so vielen Sekunden beenden (0 = nie)")
        add("--warmup", type=float, default=2.0, help="s nach dem Start verwerfen (Motor laeuft hoch)")
        add("--motors", default="sim", help="Motor-Controller: Port (z.B. COM7, /dev/ttyACM0) oder 'sim' (Standard)")
        add("--motor-baud", type=int, default=M.DEFAULT_BAUD, help=f"Baudrate des Controllers ({M.DEFAULT_BAUD})")
        add("--motor-rate", type=int, default=M.DEFAULT_RATE_HZ, help="Hz, Positionsstrom des Controllers")
        add("--motor-lag", type=float, default=None,
            help="s, Nachlauf der wirklichen hinter der gemeldeten Stellung (Standard: Wert der Firmware)")
        add("--motor-vmax", type=float, default=300.0, help="Grad/s, nur --motors sim")
        add("--motor-amax", type=float, default=1500.0, help="Grad/s^2, nur --motors sim")
        add("--lidar-latency", type=float, default=0.0,
            help="s, um so viel liegt das wirkliche Umdrehungsende vor der (geglaetteten) Ankunft")
        add("--no-park", action="store_true", help="beim Beenden nicht in die Nullstellung fahren")
        M.add_sweep_args(p)
        M.add_mount_args(p)

    def __init__(self, args):
        super().__init__(args)
        self.mount = M.mount_from_args(args)
        self.sweep = M.sweep_from_args(args)
        self.lidar = None
        self.motors = None
        self.clock = RevClock() if RevClock is not None else _SimpleRevClock()
        self.seq = 0
        self.t_start = None
        self.lidar_off = 0.0      # Lidar-Uhr -> time.monotonic()
        self.pending = []         # (n, t_end, period, pts, t_got)
        self.last_t = None
        self.n_revs = self.n_nomotor = 0
        self.last_joints = None
        self._replay_done = False

    def meta(self):
        return {"mount": dict(self.mount)}

    def _log(self, text):
        print("\n" + text, flush=True)

    def start(self):
        a = self.args
        motor_port = None if a.motors in (None, "", "sim") else a.motors
        self.motors = M.open_motors(a.motors, baud=a.motor_baud, vmax=a.motor_vmax, amax=a.motor_amax,
                                    lag=a.motor_lag, log=self._log)
        if isinstance(self.motors, M.SerialMotors):
            self.motors.rate_hz = a.motor_rate
        self.motors.connect()
        if motor_port:
            info = self.motors.info
            print(f"Motoren an {motor_port}: {info['motor']}, Grenzen {info['limits']}, "
                  f"Nachlauf {self.motors.lag * 1000:.0f} ms", flush=True)
        else:
            print("Motoren: simuliert", flush=True)
        self.motors.start_sweep(self.sweep)
        print(f"Sweep: {self.sweep.describe()}  ({self.sweep.command()})", flush=True)

        if a.fake:
            from rplidar_c1 import ReplaySource   # braucht numpy

            self.lidar = ReplaySource(a.fake, 1.0)
            print(f"Kein Lidar: spiele {a.fake} ueber ReplaySource ab", flush=True)
        else:
            from rplidar_c1 import RPLidarC1

            port = a.port or find_lidar_port(exclude=motor_port)
            self.lidar = RPLidarC1(port, a.baud)
            print(f"Lidar an {port}: {self.lidar.get_info()}  Health: {self.lidar.get_health()}", flush=True)
        self.lidar.start_scan()
        # RPLidarC1.now() = time.monotonic(); ReplaySource.now() = Uhr der Aufnahme (Tempo 1)
        self.lidar_off = time.monotonic() - self.lidar.now()
        self.t_start = time.monotonic()

    def poll(self):
        now = time.monotonic()
        for n, t_arr, pts in self.lidar.get_since(self.seq):
            self.seq = n
            if now - self.t_start < self.args.warmup:
                continue                                    # Lidar-Motor laeuft hoch
            t_end = self.clock(n, t_arr + self.lidar_off)   # monotone Uhr
            if len(pts):
                self.pending.append((n, t_end, self.clock.period, pts, now))
        out = []
        lat = self.args.lidar_latency
        while self.pending:
            n, t_end, period, pts, t_got = self.pending[0]
            t1 = t_end - lat
            t_m = self.motors.latest_time()
            if (t_m is None or t_m < t1) and now - t_got < HOLD_MAX:
                break                                       # Motordaten fuer das Ende fehlen noch
            self.pending.pop(0)
            if t_m is None or t_m < t1 - MOTOR_STALE:
                self.n_nomotor += 1                         # keine frischen Motordaten -> verwerfen
                continue
            j0 = self.motors.angles_at(t1 - period)
            j1 = self.motors.angles_at(t1)
            if self.last_t is not None and t_end <= self.last_t:
                t_end = self.last_t + 1e-4                  # streng steigend (Vertrag)
            self.last_t = t_end
            self.last_joints = j1
            out.append(Revolution(n, t_end, period, [p[0] for p in pts], [p[1] for p in pts],
                                  joints0=(round(j0[0], 3), round(j0[1], 3)),
                                  joints1=(round(j1[0], 3), round(j1[1], 3))))
            self.n_revs += 1
        return out

    def finished(self):
        if self.lidar is None:
            return False
        if self.args.fake:
            pos, end = self.lidar.position()
            if pos >= end and not self.pending:
                return True
        return bool(self.args.duration) and time.monotonic() - self.t_start >= self.args.duration

    def status(self):
        j = self.last_joints
        js = f"j=({j[0]:.1f}, {j[1]:.1f})" if j else "j=-"
        drop = f", ohne Motordaten {self.n_nomotor}" if self.n_nomotor else ""
        mot = self.motors.status() if isinstance(self.motors, M.SerialMotors) else ""
        return (f"3D {self.sweep.name} {js} Umlauf {self.clock.period * 1000:.1f} ms{drop}"
                + (f" | {mot}" if mot else ""))

    def close(self):
        try:
            if self.lidar is not None:
                self.lidar.close()
                self.lidar = None
        finally:
            if self.motors is not None:
                try:
                    if not self.args.no_park:
                        self.motors.home()
                except Exception as e:   # Controller weg - trotzdem schliessen
                    print(f"\nMotoren: Parken fehlgeschlagen ({e})", flush=True)
                self.motors.close()
                self.motors = None
