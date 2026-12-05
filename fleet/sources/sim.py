"""Quelle "sim": simulierte Einsatzkraft in einer simulierten Welt (numpy).

    py -3.13 fleet_client.py sim --name A                       # Buero, Autopilot
    py -3.13 fleet_client.py sim --name B --world house --control manual
    py -3.13 fleet_client.py sim --name C --world warehouse --spawn 12.0,3.5,90 --seed 7
    py -3.13 fleet_client.py sim --name D --3d                  # Halterung simuliert (fleet/sim/scan3d.py)

Echtzeit auf der monotonen Uhr (--speed > 1 = Zeitraffer, nur fuer Tests sinnvoll: der Server rechnet
die Zeit ab der ersten Nachricht mit festem Versatz). Tasten und Weltformat: SIM.md.
"""
import math
import time

from fleet.sources.base import Source

HELP = """Simulation - Tasten (ohne Enter):
  W / S      vorwaerts / rueckwaerts (gedrueckt halten = gehen, loslassen = ausrollen)
  A / D      drehen links / rechts (je Druck 15 Grad, halten = weiterdrehen)
  Q / E      seitwaerts links / rechts
  Leertaste  sofort stehen          Shift (Grossbuchstabe) = schneller, + / - = Grundtempo
  Tab        Autopilot <-> manuell  (eine Bewegungstaste uebernimmt die Steuerung vom Autopiloten)
  H          diese Hilfe            X = Beenden (oder Strg+C)
  Pfeiltasten wie W/S/A/D"""


def _parse_spawn(s):
    if s is None:
        return 0
    parts = [p for p in str(s).replace(";", ",").split(",") if p.strip()]
    if len(parts) == 1:
        return int(parts[0])
    return tuple(float(p) for p in parts)


class SimSource(Source):
    name = "sim"
    sim = True
    kind = "scan2d"
    poll_interval = 0.01

    @classmethod
    def add_args(cls, parser):
        try:
            from fleet.sim.world import list_worlds
            have = ", ".join(list_worlds()) or "-"
        except Exception:
            have = "-"
        g = parser.add_argument_group("Simulation")
        g.add_argument("--world", default="office",
                       help=f"Welt: Name aus worlds/ ({have}) oder Pfad (auch captures/*_floorplan.json)")
        g.add_argument("--control", choices=("auto", "manual"), default="auto",
                       help="auto = Autopilot laeuft selbst, manual = Tastatur (Tab schaltet um)")
        g.add_argument("--spawn", default=None,
                       help="Start: Index in den Startposen der Welt (0, 1 = gemeinsamer Eingang) oder x,y,theta_grad")
        g.add_argument("--seed", type=int, default=None, help="Zufallszahlen fest (reproduzierbarer Lauf)")
        g.add_argument("--speed", type=float, default=1.0, help="Zeitraffer-Faktor (Standard 1 = Echtzeit)")
        g.add_argument("--duration", type=float, default=0.0, help="s Simulationszeit, dann Ende (0 = unbegrenzt)")
        g.add_argument("--noise-scale", type=float, default=1.0, help="Faktor fuer Distanzrauschen (0 = ideal)")
        g.add_argument("--drop-scale", type=float, default=1.0, help="Faktor fuer Messungen ohne Echo (0 = keine)")
        g.add_argument("--body-deg", type=float, default=65.0,
                       help="Grad, Sektor hinter dem Lidar, den der eigene Koerper verdeckt (0 = aus)")
        g.add_argument("--3d", dest="sim3d", action="store_true",
                       help="Lidar auf simulierter Zwei-Motor-Halterung (kind scan3d, Optionen von fleet/sim/scan3d.py)")
        try:   # 3D-Optionen (--sweep, --tilt-min, ...) - Modul wird parallel entwickelt, fehlt evtl. noch
            from fleet.sim import scan3d
            scan3d.add_args(parser)
        except Exception:
            pass

    def __init__(self, args):
        super().__init__(args)
        from fleet.sim.lidar import C1Model
        from fleet.sim.simulator import Simulator
        from fleet.sim.world import load_world

        self.world = load_world(args.world)
        self.sim3d = None
        if getattr(args, "sim3d", False):
            try:
                from fleet.sim.scan3d import Sim3D
            except Exception as e:
                raise SystemExit(f"--3d: fleet/sim/scan3d.py nicht verfuegbar ({type(e).__name__}: {e})")
            self.sim3d = Sim3D(self.world, args)
            self.kind = "scan3d"
        self.speed = max(float(args.speed or 1.0), 0.01)
        lidar = C1Model(noise_scale=args.noise_scale, drop_scale=args.drop_scale)
        self.sim = Simulator(self.world, spawn=_parse_spawn(args.spawn), seed=args.seed, control="auto",
                             lidar=lidar, body_deg=args.body_deg, sim3d=self.sim3d)
        self.want_manual = args.control == "manual"
        self.agent = getattr(args, "name", None)
        self.duration = float(args.duration or 0.0)
        self.kb = None
        self.t0 = None
        self.epoch = None
        self._quit = False
        self._msg, self._msg_until = "", 0.0
        self._last_reply = None

    def meta(self):
        m = {"world": self.world.name}
        if self.sim3d is not None:
            m["mount"] = self.sim3d.mount
        return m

    def start(self):
        try:   # gemeinsamer Tastatur-Leser (Funk-Sprechtaste F/V laeuft ueber denselben Leser)
            from fleet.comms.keys import shared

            self.kb = shared().view()
        except ImportError:
            from fleet.sim.keyboard import Keyboard

            self.kb = Keyboard()
        ok = self.kb.start()
        if self.want_manual and not ok:
            print(f"Keine Tastatur ({self.kb.reason}) - Autopilot statt manueller Steuerung.", flush=True)
        if self.want_manual and ok:
            self.sim.set_mode("manual")
        x, y, th = self.sim.truth()
        print(f"Simulation: Welt '{self.world.name}' ({len(self.world.segments)} Segmente), Start "
              f"({x:.2f}, {y:.2f}, {math.degrees(th):.0f} Grad), {self.sim.mode}"
              + (f", Zeitraffer x{self.speed:g}" if self.speed != 1 else ""), flush=True)
        if ok:
            print(HELP, flush=True)
        self.t0 = time.monotonic()
        self.epoch = time.time()

    def _note(self, text, secs=3.0):
        self._msg, self._msg_until = text, time.monotonic() + secs

    def _keys(self):
        if self.kb is None:
            return
        for k in self.kb.read():
            kl = k.lower() if len(k) == 1 else k
            if kl == "x":
                self._quit = True
            elif k == "\t":
                self._note("Modus: " + ("MANUELL" if self.sim.toggle_mode() == "manual" else "AUTOPILOT"))
            elif kl == "h":
                print("\n" + HELP, flush=True)
            else:
                th = self.sim.walker.th
                if self.sim.mode == "auto" and kl in ("w", "s", "a", "d", "q", "e", "UP", "DOWN", "LEFT", "RIGHT"):
                    self.sim.set_mode("manual")
                    self._note("manuell uebernommen (Tab = Autopilot)")
                if self.sim.manual.key(k, self.sim.t, th) and self.sim.manual.message:
                    self._note(self.sim.manual.message)
                    self.sim.manual.message = ""

    def poll(self):
        if self.t0 is None:
            self.start()
        self._keys()
        target = (time.monotonic() - self.t0) * self.speed
        if self.duration:
            target = min(target, self.duration)
        lag = target - self.sim.t
        if lag > 1.0:                    # Rechner hing (oder Zeitraffer zu hoch): nicht alles nachholen
            self.t0 += (lag - 0.5) / self.speed
            target = self.sim.t + 0.5
        revs = self.sim.advance(target)
        for r in revs:
            r.t_end += self.epoch        # Uhr der Quelle: Startzeit + Simulationszeit (streng steigend)
        return revs

    def finished(self):
        return self._quit or bool(self.duration and self.sim.t >= self.duration - 1e-9)

    def on_reply(self, reply):
        if not reply or reply is self._last_reply:
            return
        self._last_reply = reply
        others = reply.get("others_truth") if isinstance(reply, dict) else None
        if others:
            self.sim.set_others([o for o in others if o and str(o[0]) != self.agent])

    def status(self):
        x, y, th = self.sim.truth()
        mode = "AUTO" if self.sim.mode == "auto" else f"MANUELL {self.sim.manual.speed:.1f}m/s"
        msg = self._msg if time.monotonic() < self._msg_until else "Tab=Modus H=Hilfe X=Ende"
        n = len(self.sim._live_others())
        return (f"SIM {self.world.name} {mode} wahr ({x:5.1f},{y:5.1f},{math.degrees(th):4.0f}G)"
                + (f" {n} andere" if n else "") + f" | {msg}")

    def close(self):
        if self.kb is not None:
            self.kb.close()
