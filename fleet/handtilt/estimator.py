"""Kippwinkel eines von Hand gekippten Lidars je Umdrehung aus den Scandaten selbst schaetzen (nur numpy).

Aufbau (HAND3D.md): Lidar auf einem Brett, Scharnier z.B. an der Tischkante, gekippt wird um die
Lidar-x-Achse ("Nase hoch", Gelenk 2 der Halterung two_axis ["z","x"], Gelenk 1 = 0). Kein Motor, kein
Zusatzsensor - der Winkel kommt nur aus der Geometrie.

Verfahren
---------
1. Startphase: Lidar liegt waagrecht (phi = 0) still, start_time s. Die Punkte dieser Umdrehungen (nur
   Zellen, die in >= 30 % der Umdrehungen getroffen wurden -> laufende Personen fallen heraus) bilden den
   2D-Querschnitt des Raums auf Sensorhoehe. Daraus ein abgeschnittenes Distanzfeld (1 cm Raster,
   exakte separierbare Distanztransformation bis TAU).
   Bewegt sich der Querschnitt in der Startphase (Median der Abstandsaenderung > 3 cm), beginnt sie neu.
2. Raummodell: diese Waende senkrecht unbegrenzt extrudiert + Boden z = 0 + Decke z = H.
   Restfehler eines Punkts q (Koerperrahmen, fleet.kinematics.body_points mit Gelenken (0, phi)):
       r = min(|q_z|, |q_z - H|, Distanzfeld(q_x, q_y))
   Kosten einer Umdrehung = Mittel der Geman-McClure-Kosten r^2 / (r^2 + s^2) (beschraenkt, glatt).
3. Je Umdrehung: phi linear in der Zeit (phi_i = phi + omega * (t_i - t_mitte), wie der Server zwischen
   joints0/joints1 interpoliert). Grobsuche ueber -10..190 Grad (1 Grad, s = 8 cm), Auswahl im Fenster
   um die Vorhersage aus den letzten Umdrehungen (schwache quadratische Vorhersage-Strafe), dann zwei
   feine Gitter in (phi, omega) (s = 3 cm), Restschritt per Parabel.
4. Deckenhoehe H: Startwert (--ceiling oder 2,5 m), danach Histogramm-Gipfel der Punkte oberhalb des
   Sensors fern von Waenden aus sicheren Umdrehungen (nur wenn --ceiling nicht fest). Drehpunkthoehe h:
   vom Nutzer; der Schaetzer meldet zusaetzlich, wo der Boden tatsaechlich liegt (Hinweis "Hoehe pruefen").
5. Qualitaet je Umdrehung: Anteil erklaerter Punkte (r < 5 cm), Restfehler, Eindeutigkeit = Kosten des
   besten Minimums ausserhalb +-8 Grad minus Kosten des gewaehlten (Grobsuche). Nur sichere Umdrehungen
   werden gesendet - lieber Luecken als falsche Punkte. Ist ein anderes Minimum zweimal in Folge
   deutlich besser, springt die Verfolgung dorthin (Wiederfinden), ebenso nach > LOST_AFTER s ohne
   sichere Umdrehung (globale Suche 0..180).

Eindeutigkeit: phi und 180 - phi unterscheiden sich nur an den Waenden (Spiegelung an der Scharnierachse);
Boden und Decke sehen gleich aus. In spiegelsymmetrischen Raeumen (Flur quer zur Kippachse) entscheidet
die Vorhersage; die Punktwolke ist dort fuer beide Loesungen fast gleich.
Bei phi ~ 0 und ~ 180 haengen die Wandpunkte nur quadratisch vom Winkel ab (Boden/Decke ausser Sicht):
dort ist der Winkel unschaerfer, verschiebt aber auch nur Punkte entlang senkrechter Waende.

    est = HandTiltEstimator(mount_height=0.78, lidar_offset=(0, -0.03, 0.045))
    for t_end, period, angle_deg, dist_mm in revs:
        r = est.process(t_end, period, angle_deg, dist_mm)
        if r["send"]: joints0 = (0, r["phi0"]); joints1 = (0, r["phi1"])
"""
import math
from collections import deque

import numpy as np

from fleet.protocol import point_times

MIN_R, MAX_R = 0.30, 12.0      # m, naeher = Hand/Brett/Kabel, weiter = C1-Grenze (min_range einstellbar)
TAU = 0.25                     # m, Distanzfeld abgeschnitten
RES = 0.01                     # m, Raster des Distanzfelds (bei sehr grossen Raeumen 2 cm)
MAX_CELLS = 6_000_000
S_COARSE, S_FINE = 0.08, 0.03  # m, Skala der Geman-McClure-Kosten
INLIER = 0.05                  # m, Punkt gilt als erklaert
GRID_PHI = np.arange(-100.0, 190.01, 1.0)
PHI_MIN, PHI_MAX = -100.0, 190.0   # Anzeige-Raster; gesucht wird in [phi_min, phi_max]
OMEGA_MAX = 250.0              # Grad/s, Suchgrenze
OMEGA_WARN = 100.0             # Grad/s, darueber "langsamer kippen"
W_PRIOR = 0.004                # Gewicht der Vorhersage-Strafe ((phi - phi_vorh) / sigma)^2
W_OMEGA = 0.003                # dto. fuer omega
SIG_OMEGA = 40.0               # Grad/s
ACC_HAND = 600.0               # Grad/s^2, so schnell aendert eine Hand ihr Tempo hoechstens
MIRROR_EXCL = 8.0              # Grad, Abstand fuer "anderes Minimum"
MIN_INLIER_SEND = 0.50
MIN_MARGIN_SEND = 0.05
MIN_INLIER_TRACK = 0.30
MIN_INLIER_SEND_V = 0.15       # senkrechter Start ohne Waende im Modell
MAX_SD_PHI_FREE = 0.5          # Grad, Unsicherheit von phi bei freier Decke: darunter auch ohne bekannte Decke bestimmt
MAX_SD_PHI = 1.0               # dto. bei bekannter Decke
MIN_FLOOR_FREE = 25             # Bodenpunkte, die eine Umdrehung bei unbekannter Decke mindestens braucht
SIG_PT = 0.015                 # m, angenommene Streuung eines Punkts um seine Flaeche (Gauss-Newton)
SIG_WOBBLE = 1.5               # Grad, Vorwissen Wackeln um die anderen Achsen
GN_ITERS = 6
SIG_H = 0.08                   # m, Vorwissen Hoehenaenderung je Umdrehung (senkrechter Start, Freihand)
HS_FREE = np.arange(2.0, 4.51, 0.05)   # m, Deckenhoehen-Profil solange H unbekannt
ZONE = 12.0                    # Grad, um 90 +- ZONE wird zurueckgehalten (phi / 180 - phi kaum unterscheidbar)
ZONE_V = 4.0                   # Grad, gefaltete Bahn so nah an 90 -> Durchgang
ZONE_MERGE = 0.3               # s, Durchgaenge naeher beieinander zaehlen einfach
ZONE_NOSEND = 5.0              # Grad, naeher an 90 nicht senden
ZONE_EXIT_MARGIN = 0.06         # Eindeutigkeit, die das Verlassen der Zone braucht
TABLE_W, TABLE_D = 1.5, 1.0     # m, Tisch (Aufbau HAND3D.md): halbe Breite, Tiefe hinter der Kante
H_BIAS = 0.03                  # m, interner Aufschlag auf die angegebene Drehpunkthoehe (siehe __init__)
H_LEARN_WIN = 20.0             # Grad um 90, in denen h und H gelernt werden
V_PHI_LIM = 90.5               # Grad, senkrechter Start: Suchbereich +-V_PHI_LIM (sonst Spiegel phi <-> -180-phi um -90)
V_FLAT = 15.0                  # Grad, flacher: Eindeutigkeit nicht aus der Stetigkeit, sondern aus den Daten
W_PRIOR_V = 0.02               # senkrechter Start: Stetigkeit staerker gewichten (langsames Kippen)
ACC_HAND_V = 200.0             # Grad/s^2
LOST_AFTER_V = 4.0             # s
WALL_LEARN_MIN = 999.0         # Grad: Waende aus steilen Umdrehungen lernen - AUS (in der Sim mit Moebeln eher schaedlich; 20 = an)          # Grad: Waende nur aus Umdrehungen steiler als das lernen
WALL_REBUILD = 1.0 
PLANE_LEARN_MIN = 25.0         # Grad: Moebelflaechen nur aus Umdrehungen steiler als das
            # s
GAP_PHI = 25.0                 # Grad, senkrechter Start: so nah an der Waagrechten wird interpoliert
GAP_MAX = 6.0                  # s, laengere Luecken nicht ueberbruecken
HOLD_MAX = 5.0                 # s, laenger nicht zurueckhalten (dann verwerfen)
SWITCH_DELTA = 0.02            # anderes Minimum um so viel besser -> Wechselkandidat
LOST_AFTER = 1.5               # s ohne sichere Umdrehung -> globale Suche
COVER_BIN = 5.0                # Grad, Raster der Abdeckungsanzeige
START_STILL_MED = 0.03         # m, Startphase: Median der Abstandsaenderung je Grad
START_STILL_MED_V = 0.10       # m, dto. beim senkrechten Freihand-Start
START_STILL_FRAC = 0.25        # hoechstens so viel Anteil Winkel mit > 15 cm Aenderung
START_KEEP = 0.30              # Zelle muss in so viel Anteil der Startumdrehungen getroffen sein


# --- Raummodell -------------------------------------------------------------------------------
def _edt_trunc(occ, rmax):
    """Exakte euklidische Distanz (in Zellen) jeder Zelle zur naechsten belegten, abgeschnitten bei rmax.
    Separierbar: erst je Zeile (kumulative Indizes), dann Minimum ueber +-rmax Zeilen (nur numpy)."""
    nx, ny = occ.shape
    j = np.arange(ny)
    big = 1 << 30
    last = np.maximum.accumulate(np.where(occ, j[None, :], -big), axis=1)
    nxt = np.minimum.accumulate(np.where(occ, j[None, :], big)[:, ::-1], axis=1)[:, ::-1]
    g = np.minimum(j[None, :] - last, nxt - j[None, :])
    g = np.minimum(g, rmax + 1).astype(np.float32)
    g2 = g * g
    d2 = g2.copy()
    for dx in range(1, rmax + 1):
        v = np.float32(dx * dx)
        np.minimum(d2[dx:], g2[:-dx] + v, out=d2[dx:])
        np.minimum(d2[:-dx], g2[dx:] + v, out=d2[:-dx])
    return np.sqrt(d2)


class RoomModel:
    """2D-Querschnitt (Koerper-xy auf Sensorhoehe) als abgeschnittenes Distanzfeld mit bilinearer Abfrage."""

    def __init__(self, xy, tau=TAU, res=RES):
        xy = np.asarray(xy, float).reshape(-1, 2)
        if len(xy) < 50:
            raise ValueError("zu wenige Punkte fuer das Raummodell")
        self.tau = float(tau)
        self.points = xy
        lo = xy.min(0) - tau - 0.05
        hi = xy.max(0) + tau + 0.05
        res = float(res)
        while np.prod(np.ceil((hi - lo) / res)) > MAX_CELLS:
            res *= 2.0
        self.res = res
        self.x0, self.y0 = float(lo[0]), float(lo[1])
        nx, ny = (np.ceil((hi - lo) / res).astype(int) + 1).tolist()
        self.nx, self.ny = nx, ny
        occ = np.zeros((nx, ny), bool)
        ij = np.floor((xy - lo) / res + 0.5).astype(int)
        occ[ij[:, 0], ij[:, 1]] = True
        rmax = int(math.ceil(tau / res))
        d = _edt_trunc(occ, rmax) * np.float32(res)
        self.df = np.minimum(d, np.float32(tau)).ravel()

    def dist(self, x, y):
        """Abstand (m, <= tau) zur naechsten Wand des Querschnitts; x, y broadcastbar."""
        x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
        fx = (x - self.x0) / self.res
        fy = (y - self.y0) / self.res
        ix = np.floor(fx)
        iy = np.floor(fy)
        ok = (ix >= 0) & (ix < self.nx - 1) & (iy >= 0) & (iy < self.ny - 1)
        wx = (fx - ix).astype(np.float32)
        wy = (fy - iy).astype(np.float32)
        idx = (np.where(ok, ix, 0).astype(np.int64) * self.ny + np.where(ok, iy, 0).astype(np.int64))
        D = self.df
        v = ((D[idx] * (1 - wy) + D[idx + 1] * wy) * (1 - wx)
             + (D[idx + self.ny] * (1 - wy) + D[idx + self.ny + 1] * wy) * wx)
        return np.where(ok, v, np.float32(self.tau))

    def dist_grad(self, x, y):
        """Abstand und Gradient (bilinear) -> (d, dd/dx, dd/dy); ausserhalb: tau, 0, 0."""
        fx = (np.asarray(x, float) - self.x0) / self.res
        fy = (np.asarray(y, float) - self.y0) / self.res
        ix, iy = np.floor(fx), np.floor(fy)
        ok = (ix >= 0) & (ix < self.nx - 1) & (iy >= 0) & (iy < self.ny - 1)
        wx, wy = fx - ix, fy - iy
        idx = np.where(ok, ix, 0).astype(np.int64) * self.ny + np.where(ok, iy, 0).astype(np.int64)
        D = self.df
        d00, d01, d10, d11 = D[idx], D[idx + 1], D[idx + self.ny], D[idx + self.ny + 1]
        d = (d00 * (1 - wy) + d01 * wy) * (1 - wx) + (d10 * (1 - wy) + d11 * wy) * wx
        gx = ((d10 - d00) * (1 - wy) + (d11 - d01) * wy) / self.res
        gy = ((d01 - d00) * (1 - wx) + (d11 - d10) * wx) / self.res
        return np.where(ok, d, self.tau), np.where(ok, gx, 0.0), np.where(ok, gy, 0.0)


class EmptyModel:
    """Raummodell ohne Waende (senkrechter Start: anfangs nur Boden und Decke bekannt)."""
    tau = TAU

    def dist(self, x, y):
        return np.full(np.broadcast(np.asarray(x), np.asarray(y)).shape, self.tau)

    def dist_grad(self, x, y):
        sh = np.broadcast(np.asarray(x), np.asarray(y)).shape
        return np.full(sh, self.tau), np.zeros(sh), np.zeros(sh)


def _pair_at(xy, a):
    """Paar paralleler Geraden mit Normalen-Lidar-Winkel a: (d_plus, n_plus, d_minus, n_minus)."""
    n = np.array([math.sin(math.radians(a)), math.cos(math.radians(a))])
    sd = xy @ n
    res = []
    for sg in (1, -1):
        v = sg * sd[sg * sd > 0.3]
        if len(v) < 20:
            res += [np.nan, 0]
            continue
        hist, e = np.histogram(v, np.arange(0.3, 12.0, 0.02))
        h3 = np.convolve(hist, [1, 1, 1], mode="same")
        k = int(np.argmax(h3))
        c = 0.5 * (e[k] + e[k + 1])
        near = v[np.abs(v - c) < 0.04]
        res += [float(np.median(near)) if len(near) else c, int(h3[k])]
    return res[0], res[1], res[2], res[3]


def find_parallel_lines(xy, step=1.0):
    """Senkrechte Messebene: zwei parallele Geraden (Boden, Decke) in den Punkten (N,2) suchen.
    -> (alpha Grad = Lidar-Winkel der Normalen zur Geraden auf der +Seite, d_plus, n_plus, d_minus, n_minus, Guete)
    Lidar-Winkel wie ueberall: Richtung (sin a, cos a)."""
    xy = np.asarray(xy, float)
    best = None
    for fine in (False, True):
        al = (np.arange(0.0, 180.0, step) if not fine else best[0] + np.arange(-1.5, 1.51, 0.1))
        for a in al:
            n = np.array([math.sin(math.radians(a)), math.cos(math.radians(a))])
            sd = xy @ n
            res = []
            for sg in (1, -1):
                v = sg * sd[sg * sd > 0.3]
                if len(v) < 20:
                    res.append((0, np.nan))
                    continue
                hist, e = np.histogram(v, np.arange(0.3, 12.0, 0.02))
                h3 = np.convolve(hist, [1, 1, 1], mode="same")
                k = int(np.argmax(h3))
                c = 0.5 * (e[k] + e[k + 1])
                near = v[np.abs(v - c) < 0.04]
                res.append((int(h3[k]), float(np.median(near)) if len(near) else c))
            score = res[0][0] + res[1][0]
            if best is None or score > best[5]:
                best = (float(a) % 360.0, res[0][1], res[0][0], res[1][1], res[1][0], score)
    return best


def consistent_points(revs_xy, cell=0.05, keep=START_KEEP):
    """Punkte mehrerer Umdrehungen (Liste (N,2)) -> nur Punkte in Zellen, die (3x3-Nachbarschaft) in
    >= keep Anteil der Umdrehungen getroffen wurden (bewegte Personen fallen heraus)."""
    allp = np.concatenate(revs_xy)
    lo = allp.min(0) - 2 * cell
    n = np.ceil((allp.max(0) + 2 * cell - lo) / cell).astype(int) + 1
    cnt = np.zeros(n, np.int32)
    for p in revs_xy:
        ij = np.floor((p - lo) / cell).astype(int)
        k = np.unique(ij[:, 0] * n[1] + ij[:, 1])
        cnt.ravel()[k] += 1
    c3 = np.zeros_like(cnt)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            c3 += np.roll(np.roll(cnt, dx, 0), dy, 1)
    ij = np.floor((allp - lo) / cell).astype(int)
    thr = max(2, keep * len(revs_xy))
    return allp[c3[ij[:, 0], ij[:, 1]] >= thr]


def range_profile(angle_deg, dist_m):
    """Mittlere Distanz je 1-Grad-Sektor (360,), nan = leer (fuer die Stillstandspruefung)."""
    b = np.floor(np.asarray(angle_deg, float)).astype(int) % 360
    s = np.bincount(b, weights=dist_m, minlength=360)
    c = np.bincount(b, minlength=360)
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(c > 0, s / np.maximum(c, 1), np.nan)


# --- Schaetzer ---------------------------------------------------------------------------------
def _mirror(r):
    """Spiegel-Loesung phi -> 180 - phi (omega dreht das Vorzeichen)."""
    r = dict(r)
    for k in ("phi", "phi0", "phi1"):
        if r.get(k) is not None:
            r[k] = 180.0 - r[k]
    if r.get("omega") is not None:
        r["omega"] = -r["omega"]
    return r


class HandTiltEstimator:
    """Kippwinkel je Umdrehung, nur numpy, ohne Hardware testbar.

    process(t_end, period, angle_deg, dist_mm, key=None) -> Liste fertig entschiedener Ergebnisse (dict,
    je mit "key"), in Eingangsreihenfolge. Meist genau das Ergebnis dieser Umdrehung; im Bereich um
    90 Grad werden Umdrehungen zurueckgehalten, bis klar ist, auf welcher Seite die Bewegung den Bereich
    verlaesst (phi und 180 - phi sehen dort fast gleich aus), und dann gemeinsam freigegeben.
    flush() gibt Zurueckgehaltenes am Ende als nicht gesendet zurueck."""

    def __init__(self, mount_height=0.78, lidar_offset=(0.0, 0.0, 0.0), ceiling=None, start_time=2.5,
                 fixed_ceiling=None, fixed_height=False, h_bias=H_BIAS, min_start_revs=12, phi_min=-3.0, phi_max=182.0, table=False, min_range=MIN_R, zone=ZONE, hold_max=HOLD_MAX,
                 start="horizontal", down="auto", h_prior=None):
        # Ist h zu KLEIN angegeben, schiebt der Boden phi um 90 Grad weg (sin phi' = sin phi * h / h_wahr) und
        # nichts verraet den Fehler; ist h zu GROSS, liegen die Bodenpunkte nahe 90 Grad sichtbar ueber z = 0
        # und h wird korrigiert. Darum intern mit h + H_BIAS beginnen (bis ~3 cm zu klein angegeben wird so
        # noch gefunden); bis zur Bestaetigung nahe 90 Grad wird nichts gesendet.
        self.h_user = float(mount_height)
        self.fix_h = bool(fixed_height)
        self.h = self.h_user + (0.0 if self.fix_h else float(h_bias))
        self.h_known = self.fix_h
        self.off = np.asarray(lidar_offset, float).reshape(3)
        self.H = float(ceiling) if ceiling is not None else 2.5
        self.fix_H = (ceiling is not None) if fixed_ceiling is None else bool(fixed_ceiling)
        self.H_known = self.fix_H
        self.phi_min, self.phi_max = float(phi_min), float(phi_max)
        self.start_time = float(start_time)
        self.min_start_revs = int(min_start_revs)
        self.zone_deg, self.hold_max = float(zone), float(hold_max)
        self.table = bool(table)
        self.min_range = float(min_range)
        self.model = None
        self.phase = "start"
        # Startart: "horizontal" (waagrecht still, Waende als Modell) oder "vertical" (Nase senkrecht nach unten,
        # Boden- und Deckenlinie liefern h, H und die Lage der Kippachse; phi -100..100)
        self.start_mode = str(start)
        self.down = str(down)
        self.h_prior = h_prior        # senkrechter Start: ungefaehre Hoehe (waehlt Boden-Linie), None = naehere
        self.angle_offset = 0.0       # Grad, wird von allen Winkeln abgezogen (senkrechter Start: Bodenrichtung -> 0)
        self._vstart = []             # senkrechter Start: zurueckgehaltene Startumdrehungen (Ergebnisse)
        self._gap = []                # senkrechter Start: zurueckgehalten um die Waagrechte (Boden ausser Sicht)
        self._good = None             # letzte sichere Umdrehung (t, phi, omega)
        self.vinfo = None
        self.w_prior = W_PRIOR
        self._wall_pts = deque(maxlen=60000)
        self.planes = np.zeros(0)     # gelernte waagrechte Moebelflaechen (z, m), senkrechter Start
        self._plane_z = deque(maxlen=40000)
        self._wall_t = None
        if self.start_mode == "vertical":
            self.w_prior = W_PRIOR_V
            self.phi_min, self.phi_max = -V_PHI_LIM, V_PHI_LIM
            self.zone_deg = 0.0
            self.table = False
        self._start = []              # [(t_end, xy (N,2))]
        self._ref_prof = None
        self._start_restarts = 0
        self.n_revs = self.n_sent = self.n_unsure = 0
        self.track = None             # dict(t, phi, omega) der letzten verfolgten Umdrehung
        self._switch = None           # (phi, Anzahl) Wechselkandidat
        self._side = None             # -1/+1: Seite von 90 Grad der letzten sicheren Umdrehung ausserhalb der Zone
        self._held = []               # zurueckgehaltene Ergebnisse (Zone um 90 Grad)
        self._zone = None             # dict(entry, t0) solange zurueckgehalten wird
        self.last = {}
        self.cover = np.zeros(int(round((PHI_MAX - PHI_MIN) / COVER_BIN)), bool)
        self._ceil_z = deque(maxlen=6000)
        self._hfloor = deque(maxlen=3000)
        self._hfloor_revs = 0
        self._hmid = deque(maxlen=3000)
        self._ceil_revs = 0
        self.floor_offset = None      # m, Lage des Bodens bei der angegebenen Hoehe (erste Messung, Diagnose)
        self.message = ""
        self.n_zone_drop = 0

    # -- Geometrie und Kosten -----------------------------------------------------------------
    def _prep(self, t_end, period, angle_deg, dist_mm):
        a = np.asarray(angle_deg, float)
        if self.angle_offset:
            a = (a - self.angle_offset) % 360.0
        d = np.asarray(dist_mm, float) / 1000.0
        period = float(period) if period and period > 0 else 0.1
        t = point_times(a, float(t_end), period) if len(a) else np.zeros(0)
        k = (d >= self.min_range) & (d <= MAX_R)
        a, d, t = a[k], d[k], t[k]
        ar = np.radians(a)
        px = d * np.sin(ar) + self.off[0]
        pyo = d * np.cos(ar) + self.off[1]
        tm = float(t_end) - period / 2.0
        return {"a": a, "d": d, "px": px, "pyo": pyo, "dt": t - tm, "t_mid": tm, "period": period,
                "t_end": float(t_end)}

    def _geom(self, P, phi, om, sub=None):
        """Koerperpunkte fuer Kandidaten phi (K,) Grad / om (K,) Grad/s -> qy, qz, Wandabstand (je (K,N))."""
        px, pyo, dt = P["px"], P["pyo"], P["dt"]
        if sub is not None:
            px, pyo, dt = px[sub], pyo[sub], dt[sub]
        ph = np.radians(np.asarray(phi, float))[:, None] + np.radians(np.asarray(om, float))[:, None] * dt[None, :]
        c, s = np.cos(ph), np.sin(ph)
        oz = self.off[2]
        qy = pyo * c - oz * s
        qz = pyo * s + oz * c + self.h
        return qy, qz, self.model.dist(px[None, :], qy)

    @staticmethod
    def _gm(r, s):
        r2 = r * r
        return r2 / (r2 + s * s)

    def _flat(self, z):
        """Vorzeichenbehafteter Abstand zur naechsten waagrechten Flaeche unten: Boden z = 0 und gelernte
        Moebelflaechen (self.planes, senkrechter Start)."""
        if not len(self.planes):
            return z
        zz = np.asarray(z)[..., None] - np.r_[0.0, self.planes]
        k = np.argmin(np.abs(zz), axis=-1)
        return np.take_along_axis(zz, k[..., None], axis=-1)[..., 0]

    def _table(self, x, y, z):
        """Bekannter Tisch des Aufbaus (Scharnier an der Tischkante, Koerper y = 0): Vorderkante als senkrechte
        Flaeche y = 0 unterhalb der Achse, Platte z = h - 1 cm fuer y > 0. Liegt beides unter der Messebene
        der Startphase, fehlt es sonst im Modell. -> (|Rest| (inf = nicht zustaendig), Vorderkante?, Platte?)"""
        if not self.table:
            return np.full(np.broadcast(x, y, z).shape, np.inf), None, None
        near = np.abs(x) < TABLE_W
        front = near & (np.abs(y) < 0.15) & (z < self.h - 0.03)
        top = near & (y > 0.03) & (y < TABLE_D) & (np.abs(z - (self.h - 0.01)) < 0.15)
        rt = np.minimum(np.where(front, np.abs(y), np.inf), np.where(top, np.abs(z - (self.h - 0.01)), np.inf))
        return rt, front, top

    def _cost(self, P, phi, om, s, sub=None, mode="fixed", Hc=None):
        """Mittlere Kosten je Kandidat -> (K,), beste Deckenhoehe je Kandidat (K,) oder None.
        mode "fixed": Decke bei self.H; "free": Decke je Kandidat frei (Profil ueber Hc, Standard HS_FREE)."""
        qy, qz, rw = self._geom(P, phi, om, sub)
        r0 = np.minimum(np.minimum(np.abs(self._flat(qz)), rw), self._table((P["px"] if sub is None else P["px"][sub])[None, :], qy, qz)[0])
        if mode == "fixed":
            return self._gm(np.minimum(r0, np.abs(qz - self.H)), s).mean(1), None
        Hs = HS_FREE if Hc is None else np.asarray(Hc, float)
        c = self._gm(np.minimum(r0[:, :, None], np.abs(qz[:, :, None] - Hs[None, None, :])), s).mean(1)
        j = np.argmin(c, axis=1)
        return c[np.arange(len(c)), j], Hs[j]

    # -- Startphase ---------------------------------------------------------------------------
    def _startphase(self, t_end, P):
        ok_pts = len(P["d"]) >= 50
        prof = range_profile(P["a"], P["d"])
        if self._ref_prof is not None and ok_pts:
            both = np.isfinite(prof) & np.isfinite(self._ref_prof)
            if both.sum() > 60:
                diff = np.abs(prof[both] - self._ref_prof[both])
                if np.median(diff) > START_STILL_MED or np.mean(diff > 0.15) > START_STILL_FRAC:
                    self._start = []
                    self._ref_prof = None
                    self._start_restarts += 1
                    self.message = "Bewegung erkannt - Startphase neu"
        if not ok_pts:
            return
        if self._ref_prof is None:
            self._ref_prof = prof
        self._start.append((float(t_end), np.c_[P["px"], P["pyo"]]))
        if self._start[-1][0] - self._start[0][0] >= self.start_time and len(self._start) >= self.min_start_revs:
            try:
                self.model = RoomModel(consistent_points([p for _, p in self._start]))
            except ValueError:
                self._start = self._start[len(self._start) // 2:]
                return
            self.phase = "kippen"
            self.message = "Startphase fertig - jetzt langsam kippen"
            self.track = {"t": P["t_mid"], "phi": 0.0, "omega": 0.0}
            self._side = -1

    def _vertical_start(self, t_end, P, base):
        """Senkrechter Start: Nase senkrecht nach unten still. Boden- und Deckenlinie (zwei parallele Geraden)
        -> Kippachse (parallel zu den Geraden), Bodenseite, h = Abstand Boden, H = h + Abstand Decke.
        Kleine Schraeglage eps verfaelscht die Abstaende nur um 1/cos(eps) (10 Grad -> 1,5 %)."""
        res = dict(base, phase="start", send=True, phi0=-90.0, phi1=-90.0, phi=-90.0, omega=0.0,
                   inlier=None, rms=None, margin=None, curv=None, note="")
        if len(P["d"]) >= 50:
            prof = range_profile(P["a"], P["d"])
            if self._ref_prof is not None:
                both = np.isfinite(prof) & np.isfinite(self._ref_prof)
                if both.sum() > 60:
                    diff = np.abs(prof[both] - self._ref_prof[both])
                    # Freihand: einige cm Wandern sind normal, die Linien werden trotzdem gefunden
                    if np.median(diff) > START_STILL_MED_V or np.mean(diff > 0.3) > START_STILL_FRAC:
                        out = [self._finish(dict(r, send=False, note="Startphase: Bewegung")) for r in self._vstart]
                        self._vstart, self._start, self._ref_prof = [], [], None
                        self._start_restarts += 1
                        self.message = "Bewegung erkannt - Startphase neu"
                        self._vstart.append(res)
                        self._start.append((float(t_end), np.c_[P["px"], P["pyo"]]))
                        self._ref_prof = prof
                        return out
            if self._ref_prof is None:
                self._ref_prof = prof
            self._start.append((float(t_end), np.c_[P["px"], P["pyo"]]))
        self._vstart.append(res)
        if not self._start or self._start[-1][0] - self._start[0][0] < self.start_time \
                or len(self._start) < self.min_start_revs:
            return []
        xy = np.concatenate([p for _, p in self._start])
        a, _, _, _, _, _ = find_parallel_lines(xy)
        n_rev = len(self._start)
        # Kandidaten: bestes Geradenpaar und das dazu senkrechte (Boden/Decke vs. linke/rechte Wand), je zwei Seiten
        cands = []
        for aa in (a, (a + 90.0) % 360.0):
            dp, npl, dm, nmi = _pair_at(xy, aa)
            for side, other in (((aa, dp, npl), ((aa + 180.0) % 360.0, dm, nmi)),
                                (((aa + 180.0) % 360.0, dm, nmi), (aa, dp, npl))):
                if side[2] < 8 * n_rev or not np.isfinite(side[1]):
                    continue
                if self.down == "front" and min(side[0], 360.0 - side[0]) > 90.0:
                    continue
                if self.down == "back" and abs(side[0] - 180.0) > 90.0:
                    continue
                room = side[1] + other[1] if np.isfinite(other[1]) and other[2] >= 4 * n_rev else None
                cost = 0.0
                if room is None or not (2.0 <= room <= 6.0):
                    cost += 2.0                           # kein plausibler Raum (Boden + Decke)
                if self.h_prior is not None:
                    cost += abs(side[1] - self.h_prior)
                elif room is not None:
                    cost += max(0.0, side[1] - other[1])  # ohne Vorgabe: Boden = naehere Linie
                cost -= 1e-5 * (side[2] + other[2])       # Gleichstand: mehr Punkte
                cands.append((cost, side, other))
        if not cands:                             # keine deutliche Bodenlinie: weiter sammeln
            self._start = self._start[len(self._start) // 2:]
            self.message = "keine Bodenlinie - Nase senkrecht nach unten, ueber freiem Boden"
            return []
        _, fl, ce = min(cands, key=lambda c: c[0])

        self.angle_offset = float(fl[0])
        self.h = self.h_user = float(fl[1])
        self.h_known = True
        if ce[2] >= 4 * n_rev and np.isfinite(ce[1]):
            self.H = float(fl[1] + ce[1])
            self.H_known = self.fix_H = True
        self.vinfo = {"axis_deg": self.angle_offset, "h": self.h, "H": self.H if self.H_known else None,
                      "n_floor": int(fl[2]), "n_ceil": int(ce[2])}
        self.model = EmptyModel()
        self.phase = "kippen"
        self.track = {"t": P["t_mid"], "phi": -90.0, "omega": 0.0}
        self._good = (P["t_mid"], -90.0, 0.0)
        self.message = (f"Start: Boden {self.h:.2f} m bei Lidar-Winkel {self.angle_offset:.0f}"
                        + (f", Decke {self.H:.2f} m" if self.H_known else ", keine Decke"))
        out = [self._finish(dict(r, angle_offset=self.angle_offset)) for r in self._vstart]
        self._vstart = []
        return out

    def _learn_walls(self, P, est, phi):
        """Senkrechter Start: Waende/Moebel aus sicheren Umdrehungen (Boden + Decke legen phi fest) als
        2D-Querschnitt sammeln und das Distanzfeld hoechstens jede WALL_REBUILD s neu bauen. Damit haengt die
        Schaetzung nahe der Waagrechten (Boden ausser Sicht) nicht mehr nur an Boden und Decke."""
        if abs(phi) < WALL_LEARN_MIN or est["n_floor"] < MIN_FLOOR_FREE:
            return
        th = [phi, est["omega"], est["wy"], est["wz"]]
        x, y, z = self._points(P, th, h=est.get("h_rev"))
        if abs(phi) >= PLANE_LEARN_MIN:   # steil: Hoehen sicher -> Kandidaten fuer waagrechte Moebelflaechen
            rw0 = self.model.dist(x, y)
            cz = z[(z > 0.3) & (z < self.h - 0.1) & (rw0 > 0.1) & (np.hypot(x, y) > 0.5)]
            self._plane_z.extend(cz.tolist())
        sel = (z > 0.15) & (z < self.H - 0.15) & (np.hypot(x, y) < 8.0) & (np.hypot(x, y) > 0.5)
        if self.model is not None and not isinstance(self.model, EmptyModel):
            sel &= self.model.dist(x, y) > 0.03          # schon bekannt
        self._wall_pts.extend(np.c_[x[sel], y[sel]].tolist())
        t = P["t_end"]
        if len(self._wall_pts) >= 300 and (self._wall_t is None or t - self._wall_t >= WALL_REBUILD):
            self._wall_t = t
            self._update_planes()
            pts = np.asarray(self._wall_pts)
            if self.model is not None and not isinstance(self.model, EmptyModel):
                pts = np.r_[self.model.points, pts]
                self._wall_pts.clear()
            try:
                self.model = RoomModel(pts, res=0.02)
            except ValueError:
                pass

    def _update_planes(self):
        """Gipfel im Hoehen-Histogramm unterhalb des Sensors (Tisch, Bett, Sofa ...) als waagrechte Flaechen."""
        if len(self._plane_z) < 200:
            return
        z = np.asarray(self._plane_z)
        hist, e = np.histogram(z, np.arange(0.1, max(self.h - 0.1, 0.2) + 0.02, 0.02))
        h3 = np.convolve(hist, [1, 1, 1], mode="same")
        thr = max(80, 0.04 * len(z))
        peaks = [0.5 * (e[i] + e[i + 1]) for i in range(1, len(h3) - 1)
                 if h3[i] >= thr and h3[i] >= h3[i - 1] and h3[i] >= h3[i + 1]]
        out = []
        for pz in sorted(peaks, key=lambda v: -h3[int((v - 0.1) / 0.02)]):
            if all(abs(pz - q) > 0.08 for q in out):
                out.append(float(np.median(z[np.abs(z - pz) < 0.03])))
        self.planes = np.array(out[:4])

    def _release_gap(self, cur):
        """Senkrechter Start: um die Waagrechte (Boden und Decke ausser Sicht) zurueckgehaltene Umdrehungen
        zeitlich zwischen der letzten und dieser sicheren Umdrehung interpolieren."""
        gap, self._gap = self._gap, []
        if not gap:
            return []
        out = []
        ok = cur is not None and self._good is not None
        if ok:
            ta, pa, _ = self._good
            tb, pb = cur["t_end"] - cur["period"] / 2.0, cur["phi"]
            ok = tb - ta <= GAP_MAX and max(abs(pa), abs(pb)) <= GAP_PHI + 15.0
        for r in gap:
            if not ok:
                out.append(self._finish(dict(r, send=False, note="Luecke an der Waagrechten")))
                continue
            tm = r["t_end"] - r["period"] / 2.0
            om = (pb - pa) / max(tb - ta, 1e-3)
            ph = pa + om * (tm - ta)
            out.append(self._finish(dict(r, send=True, phi=ph, omega=om, phi0=ph - om * r["period"] / 2,
                                         phi1=ph + om * r["period"] / 2, note="interpoliert",
                                         angle_offset=self.angle_offset)))
        return out

    # -- Verfolgung ---------------------------------------------------------------------------
    def _predict(self, t_mid):
        tr = self.track
        vert = self.start_mode == "vertical"
        if tr is None or t_mid - tr["t"] > (LOST_AFTER_V if vert else LOST_AFTER):
            return None
        dt = t_mid - tr["t"]
        acc = ACC_HAND_V if vert else ACC_HAND
        return tr["phi"] + tr["omega"] * dt, tr["omega"], 2.0 + 0.5 * acc * dt * dt + 10.0 * dt

    def _points(self, P, th, H=None, h=None):
        """Koerperpunkte fuer einen Parametersatz th = (phi, omega, wy, wz) -> x, y, z (je (N,)).
        Rotation Rz(wz) Ry(wy) Rx(phi + omega dt): Kippen + kleines Wackeln um die anderen Achsen."""
        ph = np.radians(th[0] + th[1] * P["dt"])
        c, s = np.cos(ph), np.sin(ph)
        oz = self.off[2]
        x0, y0, z0 = P["px"], P["pyo"] * c - oz * s, P["pyo"] * s + oz * c
        cy, sy = math.cos(math.radians(th[2])), math.sin(math.radians(th[2]))
        x1, z1 = x0 * cy + z0 * sy, -x0 * sy + z0 * cy
        cz, sz = math.cos(math.radians(th[3])), math.sin(math.radians(th[3]))
        return x1 * cz - y0 * sz, x1 * sz + y0 * cz, z1 + (self.h if h is None else h)

    def _gauss_newton(self, P, th0, H0, free_H, pred, iters=GN_ITERS, free_h=False):
        """Robuste Gauss-Newton-Anpassung (Geman-McClure-Gewichte) von phi, omega, Wackeln wy/wz
        (und bei unbekannter Decke H). Jeder Punkt gehoert zur naechsten Flaeche (Boden, Decke, Wand).
        free_h (senkrechter Start, Decke bekannt): Drehpunkthoehe h je Umdrehung mitschaetzen (Freihand:
        Boden + Decke legen h und phi zusammen fest).
        -> th (4,), H, Standardabweichung von phi (Grad, aus der Normalengleichung), h"""
        th0 = np.array(th0, float)
        th = th0.copy()
        H = float(H0)
        hh = self.h
        free_h = free_h and not free_H
        mu = np.array([pred[0] if pred else th[0], pred[1] if pred else th[1], 0.0, 0.0])
        sig = np.array([max(10.0, 3 * pred[2]) if pred else 30.0, 1.5 * SIG_OMEGA if pred else 300.0,
                        SIG_WOBBLE, SIG_WOBBLE])
        half = P["period"] / 2.0
        eps = np.array([0.01, 0.5, 0.01, 0.01])
        npar = 5 if (free_H or free_h) else 4
        sd_phi = 99.0
        for _ in range(iters):
            x, y, z = self._points(P, th, h=hh)
            d, gx, gy = self.model.dist_grad(x, y)
            rf, rc = self._flat(z), z - H
            _, fr, tp = self._table(x, y, z)
            rfr = np.where(fr, y, np.inf) if fr is not None else np.full(len(z), np.inf)
            rtp = np.where(tp, z - (self.h - 0.01), np.inf) if tp is not None else np.full(len(z), np.inf)
            k = np.argmin(np.c_[np.abs(rf), np.abs(rc), d, np.abs(rfr), np.abs(rtp)], axis=1)
            r = np.choose(k, [rf, rc, d, np.where(k == 3, rfr, 0.0), np.where(k == 4, rtp, 0.0)])
            J = np.zeros((len(r), npar))
            for j in range(4):
                e = np.zeros(4)
                e[j] = eps[j]
                x2, y2, z2 = self._points(P, th + e, h=hh)
                J[:, j] = np.where(k == 2, gx * (x2 - x) + gy * (y2 - y), np.where(k == 3, y2 - y, z2 - z)) / eps[j]
            if free_H:
                J[:, 4] = np.where(k == 1, -1.0, 0.0)
            elif free_h:
                J[:, 4] = np.where(k <= 1, 1.0, 0.0)
            w = 1.0 / (1.0 + (r / S_FINE) ** 2) ** 2
            w[(k == 2) & (d >= self.model.tau - 1e-6)] = 0.0
            Jw = J * w[:, None]
            A = Jw.T @ J / SIG_PT ** 2
            g = Jw.T @ r / SIG_PT ** 2
            prior_s = np.r_[sig, SIG_H if free_h else 1.0][:npar]
            prior_m = np.r_[mu, self.h if free_h else H0][:npar]
            cur = np.r_[th, hh if free_h else H][:npar]
            A[np.diag_indices(npar)] += 1.0 / prior_s ** 2
            g += (cur - prior_m) / prior_s ** 2
            try:
                delta = -np.linalg.solve(A, g)
                cov = np.linalg.inv(A)
            except np.linalg.LinAlgError:
                break
            sd_phi = float(math.sqrt(max(cov[0, 0], 0.0)))
            lim = np.array([0.5, 20.0, 0.5, 0.5, 0.05])[:npar]
            delta = np.clip(delta, -lim, lim)
            f0 = self._obj(P, th, H, mu, sig, hh)
            for _ls in range(4):                        # nur Schritte annehmen, die die Kosten senken
                th1 = th + delta[:4]
                H1 = float(np.clip(H + delta[4], HS_FREE[0], HS_FREE[-1])) if free_H else H
                h1 = float(np.clip(hh + delta[4], 0.05, 3.0)) if free_h else hh
                th1[0] = np.clip(th1[0], th0[0] - 1.5, th0[0] + 1.5)        # Gitter hat schon auf 0,25 Grad
                th1[1] = np.clip(th1[1], th0[1] - 45.0, th0[1] + 45.0)      # eingegrenzt
                lo = min(th1[0] - th1[1] * half, th1[0] + th1[1] * half)
                if lo < self.phi_min:                   # Brett liegt bei phi_min auf
                    th1[0] += self.phi_min - lo
                hi = max(th1[0] - th1[1] * half, th1[0] + th1[1] * half)
                if hi > self.phi_max:
                    th1[0] -= hi - self.phi_max
                if self._obj(P, th1, H1, mu, sig, h1) < f0:
                    break
                delta = delta * 0.5
            else:
                break
            th, H, hh = th1, H1, h1
            if np.all(np.abs(delta[:4]) < np.array([0.005, 0.3, 0.005, 0.005])):
                break
        return th, H, sd_phi, hh

    def _obj(self, P, th, H, mu, sig, h=None):
        """Zielfunktion des Gauss-Newton: Summe Geman-McClure (in SIG_PT-Einheiten) + Vorwissen."""
        x, y, z = self._points(P, th, h=h)
        r = np.minimum(np.minimum(np.minimum(np.abs(self._flat(z)), np.abs(z - H)), self.model.dist(x, y)),
                       self._table(x, y, z)[0])
        rho = S_FINE ** 2 * (r * r / (r * r + S_FINE ** 2))
        ph = ((h - self.h) / SIG_H) ** 2 if h is not None else 0.0
        return float(rho.sum() / SIG_PT ** 2 + (((th - mu) / sig) ** 2).sum() + ph)

    def _refine(self, P, phi_c, om_c, pred, mode, H_c):
        """Feinsuche um phi_c: Gitter (phi, omega), dann Gauss-Newton mit Wackeln. -> th, sd_phi, H"""
        half = P["period"] / 2.0
        Hc = None if mode == "fixed" else np.clip(H_c + np.arange(-0.15, 0.151, 0.01), HS_FREE[0], HS_FREE[-1])
        phis = np.clip(phi_c + 0.25 * np.arange(-6, 7), self.phi_min, self.phi_max)
        oms = np.clip(om_c + 15.0 * np.arange(-4, 5), -OMEGA_MAX, OMEGA_MAX)
        PH, OM = np.meshgrid(phis, oms, indexing="ij")
        PH, OM = PH.ravel(), OM.ravel()
        c, Hb = self._cost(P, PH, OM, S_FINE, None, mode, Hc)
        c = c + np.where((np.minimum(PH - OM * half, PH + OM * half) < self.phi_min - 0.5)
                         | (np.maximum(PH - OM * half, PH + OM * half) > self.phi_max + 0.5), 10.0, 0.0)
        if pred is not None:
            c = c + self.w_prior * ((PH - pred[0]) / pred[2]) ** 2 + W_OMEGA * ((OM - pred[1]) / SIG_OMEGA) ** 2
        k = int(np.argmin(c))
        H0 = float(Hb[k]) if Hb is not None else self.H
        free_h = False
        if self.start_mode == "vertical" and self.H_known:
            # h nur mitschaetzen, wenn Boden UND Decke zu sehen sind (sonst tauscht h gegen phi)
            _, z0, _ = self._geom(P, [PH[k]], [OM[k]])
            free_h = (np.count_nonzero(np.abs(z0) < 0.15) >= MIN_FLOOR_FREE
                      and np.count_nonzero(np.abs(z0 - self.H) < 0.15) >= MIN_FLOOR_FREE)
        th, H, sd, h = self._gauss_newton(P, [PH[k], OM[k], 0.0, 0.0], H0, mode == "free", pred, free_h=free_h)
        return th, sd, H, h

    def _estimate(self, P):
        n = len(P["d"])
        pred = pred0 = self._predict(P["t_mid"])
        sub = np.arange(0, n, 2) if n > 300 else None
        om_pred = pred[1] if pred else 0.0
        mode = "fixed" if self.H_known else "free"
        grid = GRID_PHI[(GRID_PHI >= self.phi_min - 1e-9) & (GRID_PHI <= self.phi_max + 1e-9)]
        # Grobsuche mit drei Tempi: Vorhersage, gespiegelt (die Spiegel-Loesung 180 - phi dreht omega), Stillstand
        oms = [om_pred] if abs(om_pred) < 5.0 else [om_pred, -om_pred, 0.0]
        res = [self._cost(P, grid, np.full(len(grid), o), S_COARSE, sub, mode) for o in oms]
        Cm = np.stack([c for c, _ in res])
        Cg = Cm.min(0)
        om_of = np.asarray(oms)[Cm.argmin(0)]
        H_of = (np.stack([h for _, h in res])[Cm.argmin(0), np.arange(len(grid))] if mode == "free"
                else np.full(len(grid), self.H))
        if pred is not None:
            pphi, _, sig = pred
            win = max(10.0, 4.0 * sig)
            inwin = np.abs(grid - np.clip(pphi, grid[0], grid[-1])) <= win
            # lokal nur mit dem vorhergesagten Tempo oder Stillstand (die Hand haelt oft an);
            # das gespiegelte Tempo nur global (Wechsel/Eindeutigkeit)
            loc = Cm[[0, -1]] if len(oms) > 1 else Cm[:1]
            om_loc = np.asarray([oms[0], oms[-1]])[loc.argmin(0)] if len(oms) > 1 else np.full(len(grid), oms[0])
            score = loc.min(0) + self.w_prior * ((grid - pphi) / sig) ** 2
            i_loc = int(np.argmin(np.where(inwin, score, np.inf)))
        else:
            i_loc = int(np.argmin(Cg))
        i_glob = int(np.argmin(Cg))
        switched = False
        if abs(grid[i_glob] - grid[i_loc]) > MIRROR_EXCL and Cg[i_glob] < Cg[i_loc] - SWITCH_DELTA:
            # anderes Minimum deutlich besser: erst wechseln, wenn es in der naechsten Umdrehung dort
            # wieder auftaucht, wo seine eigene Bewegung es hinfuehrt
            sw, g, og, t = self._switch, float(grid[i_glob]), float(om_of[i_glob]), P["t_mid"]
            if sw is not None and abs(sw[0] + sw[1] * (t - sw[2]) - g) < 8.0 and t - sw[2] < 0.35:
                self._switch = (g, og, t, sw[3] + 1)
            else:
                self._switch = (g, og, t, 1)
            if self._switch[3] >= 2:
                i_loc, switched, pred = i_glob, True, None
                self._switch = None
        else:
            self._switch = None
        phi_c = float(grid[i_loc])
        far = np.abs(grid - phi_c) > MIRROR_EXCL
        margin = float(Cg[far].min() - Cg[i_loc]) if far.any() else 1.0
        om_c = float(om_of[i_loc]) if switched or pred is None else float(om_loc[i_loc])
        th, sd_phi, H_rev, h_rev = self._refine(P, phi_c, om_c, pred, mode, float(H_of[i_loc]))
        phi, om = float(th[0]), float(th[1])
        qx, qy, qz = self._points(P, th, h=h_rev)
        rw = self.model.dist(qx, qy)
        r = np.minimum(np.minimum(np.minimum(np.abs(self._flat(qz)), rw), np.abs(qz - H_rev)), self._table(qx, qy, qz)[0])
        inl = r < INLIER
        n_floor = int(np.count_nonzero((np.abs(qz) < 0.15) & (rw > 0.15)))     # Boden sichtbar (auch bei h etwas falsch)
        n_ceil = int(np.count_nonzero((np.abs(qz - H_rev) < 0.15) & (rw > 0.15)))
        return {"phi": phi, "omega": om, "wy": float(th[2]), "wz": float(th[3]), "sd_phi": sd_phi, "n_floor": n_floor,
                "h_rev": h_rev, "n_ceil": n_ceil, "pred": pred0,
                "margin": margin, "switched": switched, "curv": sd_phi, "H_rev": H_rev,
                "inlier": float(inl.mean()) if n else 0.0,
                "rms": float(np.sqrt(np.mean(r[inl] ** 2))) if inl.any() else float("nan"),
                "pending_switch": self._switch is not None, "qz": qz, "rw": rw}

    def _learn_heights(self, est):
        """Drehpunkthoehe h und Deckenhoehe H aus Umdrehungen nahe 90 Grad: dort haengt die Hoehe der Boden-
        und Deckenpunkte kaum vom Winkel ab (Fehler (H - h) * (1 - cos dphi): 5 Grad -> < 1 cm) und auch nicht
        von der Spiegel-Loesung. h: Median der Bodenpunkte muss bei z = 0 liegen (Startwert vom Nutzer);
        H: Histogramm-Gipfel der Punkte oberhalb des Sensors fern von Waenden."""
        phi, qz, rw = est["phi"], est["qz"], est["rw"]
        free = rw > 0.2
        d90 = abs(phi - 90.0)
        if not self.fix_h and not self.h_known and 50.0 <= d90 <= 75.0:
            # schraeg: Waende halten phi teilweise fest, die Bodenpunkte zeigen dann einen Teil des
            # Hoehenfehlers -> gedaempft nachfuehren, bis Umdrehungen nahe 90 Grad die Hoehe bestaetigen
            fl = qz[free & (np.abs(qz) < 0.15)]
            if len(fl) >= 20:
                self._hmid.extend(fl.tolist())
            if len(self._hmid) >= 150:
                dz = float(np.median(self._hmid))
                self._hmid.clear()
                if abs(dz) > 0.004 and abs(self.h - dz - self.h_user) < 0.3:
                    self._shift_h(-0.7 * dz)
        if d90 <= H_LEARN_WIN:
            fl = qz[free & (np.abs(qz) < 0.15)]
            if len(fl) >= 20:
                self._hfloor.extend(fl.tolist())
                self._hfloor_revs += 1
            if len(self._hfloor) >= 120 and self._hfloor_revs >= 3:
                dz = float(np.median(self._hfloor))
                self.floor_offset = dz if self.floor_offset is None else self.floor_offset
                if not self.fix_h and abs(dz) > 0.003:
                    # Nahe 90 Grad zeigt sich nur ein Teil des Fehlers (phi gleicht den Rest aus) -> nach
                    # jeder Korrektur mit frischen Punkten weitermessen (konvergiert schrittweise)
                    self._shift_h(-dz)
                    self._hfloor.clear()
                if not self.h_known:
                    self.h_known = True
                    if abs(self.h - self.h_user) > 0.02:
                        self.message = f"Drehpunkthoehe korrigiert: {self.h:.2f} m (angegeben {self.h_user:.2f})"
        if self.fix_H or d90 > H_LEARN_WIN:
            return
        up = qz[free & (qz > self.h + 0.5)]
        if len(up) >= 15:
            self._ceil_z.extend(up.tolist())
            self._ceil_revs += 1
        if len(self._ceil_z) < 150 or self._ceil_revs < 3:
            return
        z = np.asarray(self._ceil_z)
        bins = np.arange(self.h + 0.5, min(z.max(), 15.0) + 0.04, 0.02)
        if len(bins) < 3:
            return
        hist, edges = np.histogram(z, bins)
        hs = np.convolve(hist, [1, 2, 1], mode="same")
        k = int(np.argmax(hs))
        if hs[k] < 60:
            return
        near = z[np.abs(z - 0.5 * (edges[k] + edges[k + 1])) < 0.05]
        if len(near) >= 40 and len(near) >= 0.3 * len(z):
            self.H = float(np.median(near))
            if not self.H_known:
                self.H_known = True
                self.message = f"Deckenhoehe {self.H:.2f} m gefunden"

    def _shift_h(self, delta):
        """Drehpunkthoehe um delta aendern: alle z verschieben sich mit (auch gelernte Decke und Puffer)."""
        self.h += delta
        if self.H_known and not self.fix_H:
            self.H += delta
        for buf in (self._ceil_z, self._hfloor, self._hmid):
            vals = [v + delta for v in buf]
            buf.clear()
            buf.extend(vals)

    # -- Zone um 90 Grad ----------------------------------------------------------------------
    def _resolve_zone(self, exit_side):
        """Zurueckgehaltene Umdrehungen der richtigen Seite zuordnen. Beobachtbar ist um 90 Grad nur die
        gefaltete Bahn u = |phi - 90|. Ein Durchgang zeigt sich als "V" bis nahe u = 0 (innerhalb einer
        Umdrehung: Anfang und Ende auf verschiedenen Seiten, oder an der Grenze zweier Umdrehungen),
        eine Umkehr davor als flaches Minimum. Nach jedem Durchgang wechselt die Seite; die Anzahl muss zu
        Ein- und Austrittsseite passen, sonst wird verworfen. Umdrehungen mit u < ZONE_NOSEND bleiben
        ungesendet (dort ist auch phi selbst schlecht bestimmt: sin(phi) ~ 1)."""
        held, self._held, zone, self._zone = self._held, [], self._zone, None
        if not held:
            return []
        ok_idx = [k for k, r in enumerate(held) if r.get("phi") is not None]
        ev_at = {}                       # Index der Umdrehung -> Durchgang dort (bzw. an ihrem Anfang)
        last_t = -1e9
        prev = None
        for k in ok_idx:
            r = held[k]
            u0, u1, um = abs(r["phi0"] - 90.0), abs(r["phi1"] - 90.0), abs(r["phi"] - 90.0)
            straddle = (r["phi0"] - 90.0) * (r["phi1"] - 90.0) < 0
            boundary = prev is not None and abs(held[prev]["phi1"] - 90.0) + u0 < ZONE_V
            if straddle or um < ZONE_V / 2 or boundary:
                if r["t_end"] - last_t > ZONE_MERGE:
                    ev_at[k] = True
                last_t = r["t_end"]
            prev = k
        n_ev = len(ev_at)
        entry = zone["entry"]
        if entry is None:
            entry = exit_side * (-1) ** n_ev
        ok = entry * (-1) ** n_ev == exit_side
        out, side = [], entry
        for k, r in enumerate(held):
            if r.get("phi") is None:
                out.append(r)
                continue
            if k in ev_at:
                side = -side
            if not ok:
                r = dict(r, send=False, note="Mehrdeutigkeit um 90 Grad nicht aufgeloest")
                self.n_zone_drop += 1
            else:
                if (r["phi"] - 90.0) * side < 0:
                    r = _mirror(r)
                if abs(r["phi"] - 90.0) < ZONE_NOSEND and r.get("send"):
                    r = dict(r, send=False, note="zu nah an 90 Grad")
            out.append(r)
        return out

    def _finish(self, r):
        """Zaehler und Abdeckung fuer ein endgueltiges Ergebnis."""
        if r.get("send"):
            self.n_sent += 1
            if r["phase"] == "kippen":
                lo, hi = sorted((r["phi0"], r["phi1"]))
                b0 = int(np.clip((lo - PHI_MIN) // COVER_BIN, 0, len(self.cover) - 1))
                b1 = int(np.clip((hi - PHI_MIN) // COVER_BIN, 0, len(self.cover) - 1))
                self.cover[b0:b1 + 1] = True
        else:
            self.n_unsure += 1
        return r

    def flush(self):
        """Ende: noch zurueckgehaltene Umdrehungen als nicht gesendet."""
        held, self._held, self._zone = self._held + self._gap + self._vstart, [], None
        self._gap, self._vstart = [], []
        return [self._finish(dict(r, send=False, note="Mehrdeutigkeit um 90 Grad (Ende)")) for r in held]

    # -- Hauptschritt -------------------------------------------------------------------------
    def process(self, t_end, period, angle_deg, dist_mm, key=None):
        """Eine Umdrehung -> Liste endgueltiger Ergebnisse (dict), je:
            key    wie uebergeben
            phase  "start" (waagrecht still, phi = 0) / "kippen"
            send   True = Winkel sicher genug zum Senden
            phi0, phi1   Grad am Anfang/Ende der Umdrehung (phi -+ omega * period / 2)
            phi, omega   Grad (Mitte), Grad/s
            inlier, rms, margin, curv   Qualitaet (Anteil erklaerter Punkte, m, Eindeutigkeit, Bestimmtheit)
            note   Grund, warum nicht gesendet"""
        self.n_revs += 1
        P = self._prep(t_end, period, angle_deg, dist_mm)
        T = P["period"]
        base = {"key": key, "t_end": float(t_end), "period": T}
        if self.phase == "start" and self.start_mode == "vertical":
            return self._vertical_start(t_end, P, base)
        if self.phase == "start":
            self._startphase(t_end, P)
            res = dict(base, phase="start", send=True, phi0=0.0, phi1=0.0, phi=0.0, omega=0.0,
                       inlier=None, rms=None, margin=None, curv=None, note="")
            self.last = res
            return [self._finish(res)]
        if len(P["d"]) < 60:
            res = dict(base, phase="kippen", send=False, phi0=None, phi1=None, phi=None, omega=None,
                       inlier=0.0, rms=None, margin=None, curv=None, note="zu wenige Punkte")
            self.last = res
            if self._zone is not None:
                self._held.append(res)
                return []
            return [self._finish(res)]
        est = self._estimate(P)
        phi, om = est["phi"], est["omega"]
        note = ""
        unique = est["margin"] >= MIN_MARGIN_SEND
        pr = est.get("pred")
        if self.start_mode == "vertical" and pr is not None and not est["switched"] \
                and abs(phi - pr[0]) <= max(8.0, 3.0 * pr[2]) and abs(phi) > V_FLAT:
            unique = True      # senkrechter Start: Stetigkeit vom bekannten Startwinkel entscheidet (z.B. h ~ H/2)
        if self.H_known:
            determined = est["sd_phi"] <= MAX_SD_PHI
        else:   # Decke unbekannt: nur Umdrehungen, die der Boden (bekannte Hoehe h) festlegt
            determined = est["sd_phi"] <= MAX_SD_PHI_FREE and est["n_floor"] >= MIN_FLOOR_FREE
        u = abs(phi - 90.0)
        in_zone = u < self.zone_deg
        min_inl = MIN_INLIER_SEND
        if self.start_mode == "vertical":
            # nur Boden + Decke im Modell: Wandpunkte bleiben unerklaert -> Anteil kleiner, dafuer Boden noetig
            min_inl = MIN_INLIER_SEND_V
            if est["n_floor"] < MIN_FLOOR_FREE and est["n_ceil"] < MIN_FLOOR_FREE:
                determined = False
        if est["pending_switch"]:
            note = "anderes Minimum besser"
        elif est["inlier"] < min_inl:
            note = "Modell passt schlecht"
        elif not unique and not in_zone:
            note = "mehrdeutig"
        elif not determined:
            note = "Decke unbekannt" if not self.H_known else "Winkel unbestimmt"
        track_ok = est["inlier"] >= min(MIN_INLIER_TRACK, min_inl) and not est["pending_switch"]
        if self.start_mode == "vertical":
            track_ok = track_ok and note == ""   # um die Waagrechte nur aus der Vorhersage weiter (Luecke)
        if track_ok:
            self.track = {"t": P["t_mid"], "phi": phi, "omega": om}
        if track_ok and est["inlier"] >= MIN_INLIER_SEND and (unique or in_zone) and (
                self.H_known or est["n_floor"] >= MIN_FLOOR_FREE):
            self._learn_heights(est)
        if note == "" and not self.h_known:
            note = "Hoehe unbekannt"
        if note == "" and self.start_mode == "vertical" and est.get("h_rev") is not None \
                and est["n_floor"] >= MIN_FLOOR_FREE and est["n_ceil"] >= MIN_FLOOR_FREE:
            self.h += 0.3 * (est["h_rev"] - self.h)      # Freihand: Hoehe langsam nachfuehren
        res = dict(base, phase="kippen", send=note == "", phi0=phi - om * T / 2.0, phi1=phi + om * T / 2.0,
                   phi=phi, omega=om, wy=est["wy"], wz=est["wz"], sd_phi=est["sd_phi"], n_floor=est["n_floor"], inlier=est["inlier"], rms=est["rms"], margin=est["margin"],
                   curv=est["curv"], note=note, switched=est["switched"], angle_offset=self.angle_offset)
        self.last = res
        out = []
        if self.start_mode == "vertical":
            if res["send"]:
                self._learn_walls(P, est, phi)
                out += self._release_gap(res)
                self._good = (P["t_mid"], phi, om)
                out.append(self._finish(res))
                return out
            pp = self._predict(P["t_mid"])
            near = abs(pp[0] if pp else phi) < GAP_PHI
            if self._good is not None and near and P["t_mid"] - self._good[0] < GAP_MAX:
                self._gap.append(res)
                return out
            out += self._release_gap(None)
            out.append(self._finish(res))
            return out
        if self._zone is not None:
            confident_out = (not in_zone) and note == "" and est["margin"] >= ZONE_EXIT_MARGIN
            if confident_out:
                out += [self._finish(r) for r in self._resolve_zone(1 if phi > 90.0 else -1)]
            elif P["t_end"] - self._zone["t0"] > self.hold_max:
                for r in self._held:
                    self.n_zone_drop += 1
                    out.append(self._finish(dict(r, send=False, note="Mehrdeutigkeit um 90 Grad (zu lange)")))
                self._held, self._zone = [], None
                self._side = None
            else:
                self._held.append(res)
                return out
        if in_zone and track_ok:
            self._zone = {"entry": self._side, "t0": P["t_end"]}
            self._held.append(res)
            return out
        if res["send"]:
            self._side = 1 if phi > 90.0 else -1
        out.append(self._finish(res))
        return out

    # -- Anzeige ------------------------------------------------------------------------------
    def coverage_ranges(self):
        """Erfasste Winkelbereiche [(lo, hi), ...] in Grad (Raster COVER_BIN)."""
        out, start = [], None
        for i, c in enumerate(list(self.cover) + [False]):
            if c and start is None:
                start = i
            elif not c and start is not None:
                out.append((PHI_MIN + start * COVER_BIN, PHI_MIN + i * COVER_BIN))
                start = None
        lo_c, hi_c = (self.phi_min, self.phi_max) if self.start_mode == "vertical" else (0.0, 180.0)
        return [(max(lo, lo_c), min(hi, hi_c)) for lo, hi in out if hi > lo_c and lo < hi_c]

    def status_text(self):
        """Kurze Statuszeile (fleet_client.py kuerzt die ganze Zeile auf 170 Zeichen)."""
        if self.phase == "start":
            left = self.start_time - (self._start[-1][0] - self._start[0][0]) if self._start else self.start_time
            msg = " (Bewegung - neu)" if self._start_restarts else ""
            if self.start_mode == "vertical":
                return f"Startphase: Nase senkrecht nach UNTEN still {max(0.0, left):.1f}s{msg}"
            return f"Startphase: still halten {max(0.0, left):.1f}s{msg}"
        r = self.last or {}
        parts = []
        if r.get("phi") is not None:
            parts.append(f"{r['phi']:5.1f}G {r['omega']:+4.0f}G/s")
            if abs(r["omega"]) > OMEGA_WARN:
                parts.append("LANGSAMER KIPPEN")
        if r.get("inlier") is not None:
            q = f"Q{100 * r['inlier']:.0f}"
            if self._zone is not None:
                q += " wartet(90G)"
            elif not r.get("send"):
                q += " unsicher:" + SHORT.get(r.get("note", ""), r.get("note", ""))
            parts.append(q)
        cov = self.coverage_ranges()
        parts.append("erfasst " + (",".join(f"{lo:.0f}-{hi:.0f}" for lo, hi in cov) if cov else "-"))
        if not self.fix_H:
            parts.append(f"Decke {self.H:.2f}" if self.H_known else "Decke? >90G kippen")
        if not self.h_known:
            parts.append("Hoehe?")
        elif abs(self.h - self.h_user) > 0.02:
            parts.append(f"Hoehe {self.h:.2f} (angeg. {self.h_user:.2f})")
        return " ".join(parts)


SHORT = {"anderes Minimum besser": "Sprung?", "Modell passt schlecht": "Modell", "mehrdeutig": "mehrdeutig",
         "Decke unbekannt": "Decke?", "Hoehe unbekannt": "Hoehe?", "Winkel unbestimmt": "unbestimmt", "zu wenige Punkte": "Punkte"}


def run_offline(revs, **kw):
    """Folge (t_end, period, angle_deg, dist_mm) durch einen neuen Schaetzer -> (Schaetzer, Ergebnisse je
    Umdrehung in Eingangsreihenfolge, key = Index)."""
    est = HandTiltEstimator(**kw)
    out = []
    for i, r in enumerate(revs):
        out += est.process(*r, key=i)
    out += est.flush()
    out.sort(key=lambda r: r["key"])
    return est, out


def capture_revolutions(path):
    """Aufnahme von rplidar_capture.py -> Liste (t_end, period, angle_deg, dist_mm) (braucht numpy)."""
    from rplidar_capture import iter_revolutions, load_capture

    revs = [(float(t[-1]), a, d) for _, t, a, d, _ in iter_revolutions(load_capture(path)) if len(t) > 10]
    out = []
    for i, (t, a, d) in enumerate(revs):
        p = (t - revs[i - 1][0]) if i > 0 else ((revs[1][0] - t) if len(revs) > 1 else 0.1)
        out.append((t, float(np.clip(p, 0.05, 0.2)), a, d))
    return out
