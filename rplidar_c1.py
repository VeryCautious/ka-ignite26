#!/usr/bin/env python3
"""Minimaler Treiber + Live-Anzeige fuer den Slamtec RPLIDAR C1.

Aufruf:
    python3 rplidar_c1.py info            # Geraeteinfo, Health, ein paar Umdrehungen auswerten
    python3 rplidar_c1.py                 # Live-Draufsicht mit Bewegungserkennung (matplotlib)
    python3 rplidar_c1.py --persist 8 --floor 0.3 --max 6000
    python3 rplidar_c1.py --replay                   # neueste Aufnahme aus captures/ abspielen
    python3 rplidar_c1.py --replay captures/scan_X.csv --speed 0.5

Anzeige: dauerhafte Karte in Zellen (--cell). Nicht mehr getroffene Punkte verblassen in
--persist Sekunden auf --floor (20 %), verschwinden aber nie durch Zeitablauf. Geloescht wird ein
Punkt nur, wenn spaetere Strahlen in seiner Richtung ein Echo deutlich *dahinter* liefern.
  gruen = stationaer (neu + alt bestaetigen sich; oder lange belegt und gerade nur verdeckt)
  blau  = Bewegung / neu (ganz neu, oder kurz belegte Spur)
  rot   = verschwunden (nachweislich durchschaut), blendet in 1,5 s aus
  gelbe Linien = erkannte Waende (lange gerade Stuecke, siehe floorplan.py; abschaltbar mit --no-walls)
Annahme: der Lidar steht still.

Protokoll: Slamtec RPLIDAR Standard-Protokoll, 460800 Baud 8N1 (C1).
"""
import argparse
import os
import struct
import sys
import threading
import time
from collections import deque

import serial

SYNC = 0xA5
CMD_STOP, CMD_RESET, CMD_SCAN = 0x25, 0x40, 0x20
CMD_GET_INFO, CMD_GET_HEALTH = 0x50, 0x52
HEALTH = {0: "OK", 1: "Warning", 2: "Error"}


def find_port():
    """Seriellen Port des Lidars suchen (USB-Chip CP2102N, 10c4:ea60) - unter Windows COMx,
    unter Linux /dev/ttyUSBx. Ohne Treffer der uebliche Standard des Betriebssystems."""
    try:
        from serial.tools import list_ports

        for p in list_ports.comports():
            if (p.vid, p.pid) == (0x10C4, 0xEA60):
                return p.device
    except Exception:
        pass
    return "COM3" if os.name == "nt" else "/dev/ttyUSB0"


class RPLidarC1:
    def __init__(self, port=None, baud=460800, timeout=1.0):
        self.port = port or find_port()
        try:
            self.ser = serial.Serial(self.port, baud, timeout=timeout)
        except serial.SerialException as e:
            raise SystemExit(f"Lidar an {self.port} nicht erreichbar: {e}\n"
                             f"Angeschlossen? Unter Windows: Silicon-Labs-CP210x-Treiber installiert? "
                             f"Anderer Port: --port COM5 bzw. --port /dev/ttyUSB1") from None
        self.ser.dtr = False  # bei manchen Adaptern: DTR low = Motor an
        self._stop = threading.Event()
        self._thread = None
        self.latest_scan = []  # Liste (winkel_grad, distanz_mm, qualitaet) der letzten vollen Umdrehung
        self.history = deque(maxlen=200)  # (nummer, zeitstempel, punkte) der letzten Umdrehungen
        self.scan_count = 0
        self._lock = threading.Lock()

    # --- Low level ---------------------------------------------------------
    def _send(self, cmd):
        self.ser.write(bytes([SYNC, cmd]))

    def _read_descriptor(self):
        d = self.ser.read(7)
        if len(d) != 7 or d[0] != 0xA5 or d[1] != 0x5A:
            raise IOError(f"Ungueltiger Antwort-Header: {d.hex()}")
        size_mode = struct.unpack("<I", d[2:6])[0]
        return size_mode & 0x3FFFFFFF, size_mode >> 30, d[6]

    def _request(self, cmd):
        self.ser.reset_input_buffer()
        self._send(cmd)
        size, _, _ = self._read_descriptor()
        data = self.ser.read(size)
        if len(data) != size:
            raise IOError("Timeout beim Lesen der Antwort")
        return data

    def stop(self):
        self._send(CMD_STOP)
        time.sleep(0.05)
        self.ser.reset_input_buffer()

    # --- Abfragen ---------------------------------------------------------
    def get_info(self):
        d = self._request(CMD_GET_INFO)
        return {
            "model": d[0],
            "firmware": f"{d[2]}.{d[1]:02d}",
            "hardware": d[3],
            "serial": d[4:20].hex().upper(),
        }

    def get_health(self):
        d = self._request(CMD_GET_HEALTH)
        status, err = d[0], struct.unpack("<H", d[1:3])[0]
        return HEALTH.get(status, str(status)), err

    # --- Scan -------------------------------------------------------------
    def start_scan(self):
        self.stop()
        self._send(CMD_SCAN)
        self._read_descriptor()
        self._stop.clear()
        self._thread = threading.Thread(target=self._scan_loop, daemon=True)
        self._thread.start()

    def _scan_loop(self):
        current = []
        buf = b""
        while not self._stop.is_set():
            buf += self.ser.read(max(5, self.ser.in_waiting))
            while len(buf) >= 5:
                b0, b1 = buf[0], buf[1]
                s, ns, c = b0 & 1, (b0 >> 1) & 1, b1 & 1
                if s == ns or c != 1:  # Pruefbits stimmen nicht -> 1 Byte verwerfen, neu synchronisieren
                    buf = buf[1:]
                    continue
                pkt, buf = buf[:5], buf[5:]
                quality = pkt[0] >> 2
                angle = ((pkt[1] >> 1) | (pkt[2] << 7)) / 64.0
                dist = (pkt[3] | (pkt[4] << 8)) / 4.0
                if s and current:  # Start einer neuen Umdrehung
                    with self._lock:
                        self.scan_count += 1
                        self.latest_scan = current
                        self.history.append((self.scan_count, time.monotonic(), current))
                    current = []
                if dist > 0:
                    current.append((angle, dist, quality))

    def get_scan(self):
        with self._lock:
            return list(self.latest_scan), self.scan_count

    def get_since(self, seq):
        """Alle Umdrehungen mit Nummer > seq als Liste (nummer, zeitstempel, punkte)."""
        with self._lock:
            return [h for h in self.history if h[0] > seq]

    @staticmethod
    def now():
        return time.monotonic()

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1)
        try:
            self.stop()
        finally:
            self.ser.close()


class ReplaySource:
    """Spielt eine Aufnahme von rplidar_capture.py ab; verhaelt sich fuer cmd_plot wie RPLidarC1.

    Die Zeit laeuft auf der Uhr der Aufnahme, d.h. alle Zeitkonstanten (Verblassen usw.) stimmen
    auch bei --speed != 1.
    """

    def __init__(self, path, speed=1.0):
        import bisect
        import numpy as np
        from rplidar_capture import iter_revolutions, load_capture

        self._bisect = bisect
        self.path = path
        self.revs = [(rev, float(t[-1]), np.c_[a, d, q])
                     for rev, t, a, d, q in iter_revolutions(load_capture(path)) if len(t)]
        if not self.revs:
            raise SystemExit(f"{path}: keine vollstaendigen Umdrehungen enthalten")
        self._nums = [r[0] for r in self.revs]
        self._times = [r[1] for r in self.revs]
        self.t_first, self.t_last = self._times[0], self._times[-1]
        self.speed = speed
        self.paused = False
        self.restart()

    def restart(self):
        self._pos = self.t_first - 0.01
        self._mono = time.monotonic()

    def now(self):
        if self.paused:
            return self._pos
        return min(self._pos + (time.monotonic() - self._mono) * self.speed, self.t_last)

    def toggle_pause(self):
        self._pos = self.now()
        self._mono = time.monotonic()
        self.paused = not self.paused

    def position(self):
        """(abgespielte Sekunden, Gesamtdauer)"""
        return self.now() - self.t_first, self.t_last - self.t_first

    def get_since(self, seq):
        lo = self._bisect.bisect_right(self._nums, seq)
        hi = self._bisect.bisect_right(self._times, self.now())
        return self.revs[lo:hi] if hi > lo else []

    def start_scan(self):
        pass

    def close(self):
        pass


def latest_capture(folder="captures"):
    from rplidar_capture import latest_capture as _latest

    return _latest(folder)


def cmd_info(lidar):
    print("Info:  ", lidar.get_info())
    status, err = lidar.get_health()
    print(f"Health: {status} (Fehlercode {err})")
    lidar.start_scan()
    t0 = time.time()
    while lidar.get_scan()[1] < 12 and time.time() - t0 < 8:
        time.sleep(0.05)
    scan, n = lidar.get_scan()
    dt = time.time() - t0
    if not scan:
        print("Keine Scandaten empfangen.")
        return 1
    d = sorted(p[1] for p in scan)
    print(f"{n} Umdrehungen in {dt:.1f}s (~{n / dt:.1f} Hz), letzte Umdrehung: {len(scan)} Punkte")
    print(f"Distanz min/median/max: {d[0]:.0f} / {d[len(d) // 2]:.0f} / {d[-1]:.0f} mm")
    front = [p[1] for p in scan if p[0] < 5 or p[0] > 355]
    if front:
        print(f"Abstand nach vorne (0 Grad +/-5): {min(front):.0f} mm")
    return 0


# --- Dauerhafte Karte mit Bewegungs- und Freiraum-Erkennung -------------------
NEW_AGE = 0.5      # s, Treffer juenger als das = "neu"
OLD_AGE = 1.0      # s, Zelle(n) aelter als das = "alt"
GONE_SPAN = 1.5    # s, so lange belegt -> stationaer; kuerzer und nicht mehr getroffen -> Spur (blau)
ANG_TOL = 0.5      # Grad, so nah muss ein Strahl an einer Zelle vorbeigehen, um sie zu "durchschauen"
MISS_NEEDED = 3    # so viele Umdrehungen in Folge durchschaut -> ungueltig
RED_FADE = 1.5     # s, so lange wird eine ungueltige Zelle rot ausgeblendet, dann geloescht
MAX_WEIGHT = 30    # Positionsmittel ueber hoechstens so viele Treffer (gleitend)

GREEN = (0.2, 1.0, 0.3)
RED = (1.0, 0.25, 0.2)
BLUE = (0.3, 0.55, 1.0)


def _margin(r):
    """Wie viel weiter hinten (m) das Echo liegen muss, damit eine Zelle als durchschaut gilt."""
    return 0.08 + 0.02 * r


class LiveMap:
    """Belegungskarte in Zellen um den (stillstehenden!) Lidar im Ursprung.

    Zellen verschwinden nie durch Zeitablauf, sondern nur, wenn spaetere Strahlen in derselben
    Richtung ein Echo deutlich *hinter* ihnen liefern (Freiraum). Verdeckung (Echo davor) oder
    fehlendes Echo lassen eine Zelle unangetastet; sie verblasst dann nur bis auf `floor`.
    """

    def __init__(self, cell=0.05, extent=16.0, persist=5.0, floor=0.2, gone_span=GONE_SPAN):
        import numpy as np

        self.np = np
        self.cell, self.persist, self.floor, self.gone_span = cell, persist, floor, gone_span
        self.n = int(np.ceil(2 * extent / cell))
        self.off = self.n // 2
        shape = (self.n, self.n)
        self.cnt = np.zeros(shape)               # Gewicht der Treffer (fuer das Positionsmittel)
        self.sx = np.zeros(shape)
        self.sy = np.zeros(shape)
        self.first = np.full(shape, np.nan)      # erster Treffer
        self.last = np.full(shape, np.nan)       # letzter Treffer
        self.miss = np.zeros(shape, np.int16)    # Umdrehungen in Folge durchschaut
        self.inval = np.full(shape, np.nan)      # Zeitpunkt der Invalidierung (rot), sonst NaN

    def _reset(self, idx):
        self.cnt[idx] = 0
        self.sx[idx] = 0
        self.sy[idx] = 0
        self.first[idx] = self.np.nan
        self.last[idx] = self.np.nan
        self.miss[idx] = 0
        self.inval[idx] = self.np.nan

    def add_revolution(self, t, ang_deg, dist_m, pose=None):
        """Eine Umdrehung eintragen. pose = (x, y, theta) des Sensors in der Karte
        (theta mathematisch positiv, rad); ohne pose steht der Sensor im Ursprung."""
        np = self.np
        if len(ang_deg) == 0:
            return
        th = np.radians(ang_deg)
        x, y = dist_m * np.sin(th), dist_m * np.cos(th)
        px, py, pth = pose if pose is not None else (0.0, 0.0, 0.0)
        pc, ps = np.cos(pth), np.sin(pth)

        # 1) Freiraum: bestehende gueltige Zellen, durch die ein Strahl hindurch weiter hinten trifft
        ci, cj = np.nonzero((self.cnt > 0) & np.isnan(self.inval))
        if len(ci):
            w = self.cnt[ci, cj]
            mx, my = self.sx[ci, cj] / w - px, self.sy[ci, cj] / w - py
            mx, my = pc * mx + ps * my, -ps * mx + pc * my   # Zellen in den Sensorrahmen drehen
            r = np.hypot(mx, my)
            a = np.degrees(np.arctan2(mx, my)) % 360.0
            order = np.argsort(ang_deg)
            A, D = ang_deg[order], dist_m[order]
            k = np.searchsorted(A, a)
            k0, k1 = (k - 1) % len(A), k % len(A)
            d0 = np.abs((a - A[k0] + 180.0) % 360.0 - 180.0)
            d1 = np.abs((a - A[k1] + 180.0) % 360.0 - 180.0)
            kk = np.where(d1 < d0, k1, k0)
            through = (np.minimum(d0, d1) <= ANG_TOL) & (D[kk] > r + _margin(r))
            ti, tj = ci[through], cj[through]
            self.miss[ti, tj] += 1
            dead = self.miss[ti, tj] >= MISS_NEEDED
            self.inval[ti[dead], tj[dead]] = t

        # 2) Treffer eintragen (setzt miss zurueck, belebt rote Zellen als neues Objekt wieder)
        x, y = pc * x - ps * y + px, ps * x + pc * y + py   # Sensor -> Karte
        i = np.floor(x / self.cell).astype(np.int64) + self.off
        j = np.floor(y / self.cell).astype(np.int64) + self.off
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        i, j, x, y = i[ok], j[ok], x[ok], y[ok]
        fresh = (self.cnt[i, j] == 0) | ~np.isnan(self.inval[i, j])
        self._reset((i[fresh], j[fresh]))
        self.first[i[fresh], j[fresh]] = t
        np.add.at(self.cnt, (i, j), 1.0)
        np.add.at(self.sx, (i, j), x)
        np.add.at(self.sy, (i, j), y)
        self.last[i, j] = t
        self.miss[i, j] = 0
        # gleitendes Mittel: Gewicht deckeln, damit die Position Verschiebungen folgen kann
        big = self.cnt[i, j] > MAX_WEIGHT
        bi, bj = i[big], j[big]
        f = MAX_WEIGHT / self.cnt[bi, bj]
        self.sx[bi, bj] *= f
        self.sy[bi, bj] *= f
        self.cnt[bi, bj] = MAX_WEIGHT

    def render(self, now):
        """Gibt (xy, rgba, anzahl_gueltig, anzahl_rot) zum Zeichnen zurueck."""
        np = self.np
        # ausgeblendete rote Zellen endgueltig loeschen
        with np.errstate(invalid="ignore"):
            self._reset(np.nonzero(now - self.inval > RED_FADE))

        occ = self.cnt > 0
        valid = occ & np.isnan(self.inval)
        red = occ & ~valid

        vi, vj = np.nonzero(valid)
        ri, rj = np.nonzero(red)
        if len(vi):
            # 3x3-Nachbarschaft: juengster Treffer / aeltester Erstkontakt unter den gueltigen Zellen,
            # nur im belegten Ausschnitt (+1 Zelle Rand) gerechnet
            r0, r1 = max(vi.min() - 1, 0), min(vi.max() + 2, self.n)
            c0, c1 = max(vj.min() - 1, 0), min(vj.max() + 2, self.n)
            win = (slice(r0, r1), slice(c0, c1))
            L = np.where(valid[win], self.last[win], -np.inf)
            F = np.where(valid[win], self.first[win], np.inf)
            Lmax, Fmin = L.copy(), F.copy()
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    if di or dj:
                        np.maximum(Lmax, np.roll(L, (di, dj), (0, 1)), out=Lmax)
                        np.minimum(Fmin, np.roll(F, (di, dj), (0, 1)), out=Fmin)
            Ln, Fn = Lmax[vi - r0, vj - c0], Fmin[vi - r0, vj - c0]
        else:
            Ln = Fn = np.zeros(0)
        has_new = now - Ln < NEW_AGE
        has_old = now - Fn > OLD_AGE
        span = Ln - Fn
        # gruen: neu+alt bestaetigen sich, oder lange belegt und gerade nur verdeckt / ohne Echo
        green = (has_new & has_old) | (~has_new & (span >= self.gone_span))
        rgb = np.where(green[:, None], GREEN, BLUE)
        fade = np.clip(1.0 - (now - self.last[vi, vj]) / self.persist, 0.0, 1.0)
        bright = self.floor + (1.0 - self.floor) * fade

        r_bright = np.clip(1.0 - (now - self.inval[ri, rj]) / RED_FADE, 0.0, 1.0)
        # rot nur fuer weggenommene stationaere Objekte; durchschaute Bewegungsspuren blenden blau aus
        was_static = (self.last[ri, rj] - self.first[ri, rj]) >= self.gone_span
        r_rgb = np.where(was_static[:, None], RED, BLUE)

        # Reihenfolge: blasse zuerst, frische obenauf, rote ganz oben
        o = np.argsort(bright)
        vi, vj, rgb, bright = vi[o], vj[o], rgb[o], bright[o]
        ii, jj = np.r_[vi, ri], np.r_[vj, rj]
        w = self.cnt[ii, jj]
        xy = np.c_[self.sx[ii, jj] / w, self.sy[ii, jj] / w]
        col = np.r_[rgb * bright[:, None], r_rgb * r_bright[:, None]]
        return xy, np.c_[col, np.ones(len(col))], len(vi), len(ri)


def cmd_plot(lidar, max_mm, persist, floor, cell, point_size, show_walls=True):
    import numpy as np
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.lines import Line2D

    plt.style.use("dark_background")  # verblassen = Richtung Schwarz
    r = max_mm / 1000.0
    fig, ax = plt.subplots(num="RPLIDAR C1", figsize=(8, 8))
    ax.set_aspect("equal")
    ax.set_xlim(-r, r)
    ax.set_ylim(-r, r)
    ax.set_xlabel("x [m]  (rechts)")
    ax.set_ylabel("y [m]  (vorne)")
    ax.grid(True, alpha=0.15)
    ax.plot(0, 0, marker="^", color="white", markersize=10, zorder=3)  # Lidar, Spitze = 0 Grad
    sc = ax.scatter(np.empty(0), np.empty(0), s=point_size, linewidths=0)
    ax.legend(
        handles=[
            Line2D([], [], ls="", marker="o", color=GREEN, label="stationaer"),
            Line2D([], [], ls="", marker="o", color=BLUE, label="Bewegung / neu"),
            Line2D([], [], ls="", marker="o", color=RED, label="verschwunden (durchschaut)"),
        ],
        loc="upper right",
        framealpha=0.6,
    )
    title = ax.set_title("")

    st = {"live": LiveMap(cell=cell, persist=persist, floor=floor, gone_span=GONE_SPAN), "seq": 0}
    replay = isinstance(lidar, ReplaySource)
    walls = None
    if show_walls:  # erkannte Waende als Linien ueber die Karte legen (braucht scipy)
        try:
            from floorplan import WallOverlay
            walls = WallOverlay(ax)
            old = ax.get_legend()
            old_handles = getattr(old, "legend_handles", None) or old.legendHandles  # Name je nach matplotlib-Version
            ax.legend(handles=walls.handles() + list(old_handles), loc="upper right", framealpha=0.6)
        except ImportError as e:
            print(f"Wand-Erkennung nicht verfuegbar ({e})")

    def on_key(event):  # nur Wiedergabe: Leertaste = Pause, r = von vorn
        if not replay:
            return
        if event.key == " ":
            lidar.toggle_pause()
        elif event.key == "r":
            lidar.restart()
            st["live"] = LiveMap(cell=cell, persist=persist, floor=floor, gone_span=GONE_SPAN)
            st["seq"] = 0
            if walls:
                walls.clear()

    fig.canvas.mpl_connect("key_press_event", on_key)
    lidar.start_scan()

    def update(_):
        live = st["live"]
        for seq, t, pts in lidar.get_since(st["seq"]):
            st["seq"] = seq
            if len(pts):
                a = np.asarray(pts, dtype=float)
                live.add_revolution(t, a[:, 0], a[:, 1] / 1000.0)
        xy, rgba, n_ok, n_red = live.render(lidar.now())
        sc.set_offsets(xy if len(xy) else np.empty((0, 2)))
        sc.set_facecolors(rgba)
        text = f"{n_ok} Zellen, {n_red} verschwinden - Umdrehung #{st['seq']}"
        if walls:
            walls.update(xy[:n_ok], lidar.now())
            if walls.fp is not None:
                text += f" - {int(walls.fp.is_wall.sum())} Waende ({walls.fp.wall_length:.0f} m)"
        if replay:
            pos, total = lidar.position()
            state = "PAUSE" if lidar.paused else ("ENDE" if pos >= total else f"x{lidar.speed:g}")
            text = f"Wiedergabe {pos:5.1f} / {total:.1f} s [{state}] (Leertaste, r)\n" + text
        title.set_text(text)
        return sc, title

    _anim = FuncAnimation(fig, update, interval=100, blit=False, cache_frame_data=False)
    plt.show()


def main():
    global GONE_SPAN, MISS_NEEDED
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", nargs="?", default="plot", choices=["plot", "info"])
    ap.add_argument("--port", default=None, help="serieller Port, z.B. COM5 oder /dev/ttyUSB0 (Standard: automatisch)")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--max", type=float, default=4000, help="Plot-Reichweite in mm")
    ap.add_argument("--persist", type=float, default=5.0, help="Sekunden, bis ein nicht mehr getroffener Punkt auf --floor verblasst ist")
    ap.add_argument("--floor", type=float, default=0.2, help="Mindesthelligkeit alter Punkte (0-1)")
    ap.add_argument("--cell", type=float, default=0.05, help="Zellgroesse der Karte in m")
    ap.add_argument("--size", type=float, default=6, help="Punktgroesse")
    ap.add_argument("--gone", type=float, default=GONE_SPAN,
                    help="s: so lange belegt -> stationaer (gruen) statt Spur (blau)")
    ap.add_argument("--miss", type=int, default=MISS_NEEDED,
                    help="so viele Umdrehungen in Folge durchschaut -> Punkt ungueltig (rot)")
    ap.add_argument("--replay", nargs="?", const="latest", metavar="CSV",
                    help="Aufnahme von rplidar_capture.py abspielen statt live zu messen (ohne Pfad: neueste)")
    ap.add_argument("--speed", type=float, default=1.0, help="Wiedergabegeschwindigkeit, z.B. 0.5 oder 2")
    ap.add_argument("--no-walls", action="store_true", help="erkannte Waende nicht als Linien einzeichnen")
    args = ap.parse_args()

    GONE_SPAN, MISS_NEEDED = args.gone, max(1, args.miss)
    if args.replay:
        if args.mode == "info":
            ap.error("'info' geht nur live, nicht mit --replay")
        path = latest_capture() if args.replay == "latest" else args.replay
        print(f"Wiedergabe: {path}")
        lidar = ReplaySource(path, max(args.speed, 0.05))
    else:
        lidar = RPLidarC1(args.port, args.baud)
    try:
        if args.mode == "info":
            return cmd_info(lidar)
        cmd_plot(lidar, args.max, max(args.persist, 0.5), min(max(args.floor, 0.0), 1.0), args.cell, args.size,
                 show_walls=not args.no_walls)
    except KeyboardInterrupt:
        pass
    finally:
        lidar.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
