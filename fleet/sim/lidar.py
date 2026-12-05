"""Messmodell des RPLIDAR C1 (nur numpy), kalibriert an echten Aufnahmen.

Kalibrierung (captures/scan_20261204_211110.csv = Laufaufnahme, scan_20261204_210651.csv = Tisch):
  Punkte/Umdrehung   504.7 +- 22 (Kern 500..520; selten < 450 bei Uebertragungsluecken)
  Umlauf             25.07 s / 253 Umdrehungen = 99 ms (~10.1 Hz), ~5100 Messungen/s;
                     Schwankung der Punktzahl je Umdrehung ~1 % (Kern), daraus Umlauf-Std ~1.5 ms
  Winkelschritt      Median 0.703 Grad (45/64), 1..99 %: 0.64..0.94 Grad, Winkel in 1/64 Grad
  Startwinkel        erste Messung einer Umdrehung bei 355.9..359.4 Grad (Median 357.9), dann ueber 360 -> 0
  ohne Echo          18..21 % aller Messungen (dist = 0), Folgen ohne Echo: Median 1, Mittel 1.6..2.3,
                     95 % <= 4..8 -> raeumlich gehaeuft (dunkle/glaenzende Flaechen, Kanten, Ferne)
  Distanzrauschen    zeitlich je Winkel (Tisch, ruhend): robust 1.3..3.3 mm bis 5 m, ~12 mm bei 12..16 m;
                     benachbarte Punkte an glatter Wand (2. Differenz): 0.6..6 mm; dazu seltene Ausreisser
  Aufloesung         0.25 mm; Echo bis ~15 m (hier max_range 12 m, Datenblatt)
  Traeger            Laufaufnahme: 19 % der Punkte 0.22..0.45 m in einem ~75-Grad-Sektor (Koerper der
                     tragenden Person) -> carrier_occlusion()
"""
import numpy as np

SAMPLE_RATE = 5100.0           # Messungen/s
PERIOD_MEAN = 0.099            # s
PERIOD_STD = 0.0015            # s, langsam schwankend (AR(1))
PERIOD_RHO = 0.9               # Korrelation des Umlaufs von Umdrehung zu Umdrehung
PERIOD_GLITCH = 0.01           # Anteil Umdrehungen mit Uebertragungsluecke (fehlende Messungen)
START_ANGLE = (355.9, 359.4)   # Grad, Lage der ersten Messung einer Umdrehung
ANGLE_Q = 1.0 / 64.0           # Grad, Aufloesung des Winkels
ANGLE_JITTER = 0.02            # Grad, Streuung je Schritt
MIN_RANGE, MAX_RANGE = 0.05, 12.0
DIST_Q = 0.25                  # mm
NOISE_MM = (2.0, 0.6)          # sigma = a + b * d[m]  (mm)
OUTLIER_P, OUTLIER_MM = 0.015, 25.0
DROP_BASE = 0.09               # Grundwahrscheinlichkeit kein Echo
DROP_RHO = 0.6                 # Haeufung der Ausfaelle entlang der Messreihenfolge
DROP_FAR = (7.0, 0.05)         # ab 7 m je Meter +5 % Ausfall
DROP_FLAT = 0.30               # unter diesem |cos| (flacher als ~17 Grad) steigt der Ausfall bis 85 %
MIXED_P = 0.2                  # Mischpixel an Tiefenspruengen (> 0.3 m): Wert zwischen Vorder- und Hintergrund


def _phi(z):
    """Normalverteilung (logistische Naeherung, Fehler < 0.01)."""
    return 1.0 / (1.0 + np.exp(-1.702 * z))


class C1Model:
    """RPLIDAR C1: ~10 Hz, ~505 Punkte/Umdrehung, 0.05..12 m.

    noise_scale skaliert Distanzrauschen und Ausreisser, drop_scale die Ausfallwahrscheinlichkeit
    (0 = immer Echo, solange innerhalb der Reichweite). Zustand (Umlauf) haengt von Umdrehung zu
    Umdrehung zusammen wie beim echten Motor.
    """

    def __init__(self, noise_scale=1.0, drop_scale=1.0, max_range=MAX_RANGE):
        self.noise_scale = float(noise_scale)
        self.drop_scale = float(drop_scale)
        self.max_range = float(max_range)
        self._dev = 0.0           # Abweichung des Umlaufs (AR(1))
        self.period = PERIOD_MEAN  # Umlauf der zuletzt erzeugten Umdrehung

    def next_period(self, rng):
        self._dev = PERIOD_RHO * self._dev + np.sqrt(1 - PERIOD_RHO ** 2) * rng.normal(0.0, PERIOD_STD)
        return float(np.clip(PERIOD_MEAN + self._dev, 0.09, 0.11))

    def revolution_angles(self, rng):
        """Grad in Messreihenfolge fuer die naechste Umdrehung (beginnt bei ~358, laeuft ueber 360 -> 0).
        Der Umlauf dieser Umdrehung steht danach in self.period."""
        period = self.next_period(rng)
        n = int(round(period * SAMPLE_RATE))
        steps = 360.0 / n + rng.normal(0.0, ANGLE_JITTER, n - 1)
        a = rng.uniform(*START_ANGLE) + np.r_[0.0, np.cumsum(steps)]
        if rng.random() < PERIOD_GLITCH:          # Uebertragungsluecke: ein Block Messungen fehlt
            k = int(rng.integers(0, n - 60))
            a = np.r_[a[:k], a[k + int(rng.integers(20, 120)):]]
        a = np.round(a / ANGLE_Q) * ANGLE_Q
        self.period = period
        return a % 360.0

    def measure(self, true_dist_m, rng, incidence_cos=None, reflectivity=None):
        """Wahre Distanz je Strahl (m, inf = nichts) in Messreihenfolge -> Messwert in mm, 0 = kein Echo.
        incidence_cos: |cos| zwischen Strahl und Flaechennormale (1 = senkrecht), reflectivity 0..1."""
        d = np.asarray(true_dist_m, float).copy()
        n = len(d)
        if n == 0:
            return np.zeros(0)
        valid = np.isfinite(d) & (d >= MIN_RANGE) & (d <= self.max_range)
        # Mischpixel: an Tiefenspruengen liegt der Wert manchmal zwischen Vorder- und Hintergrund
        if n > 1 and MIXED_P > 0:
            dn = np.r_[d[1:], d[-1]]
            gap = np.where(valid & np.isfinite(dn), dn - np.where(valid, d, 0.0), 0.0)
            jump = (gap > 0.3) & (rng.random(n) < MIXED_P * self.noise_scale)
            d = np.where(jump, d + rng.uniform(0.05, 0.6, n) * gap, d)
        # Ausfallwahrscheinlichkeit
        p = np.full(n, DROP_BASE)
        p += np.clip(np.where(valid, d, 0.0) - DROP_FAR[0], 0.0, None) * DROP_FAR[1]
        if incidence_cos is not None:
            c = np.asarray(incidence_cos, float)
            p += np.clip((DROP_FLAT - c) / DROP_FLAT, 0.0, 1.0) * 0.7
        if reflectivity is not None:
            p += (1.0 - np.asarray(reflectivity, float)) * 0.35
        p = np.clip(p * self.drop_scale, 0.0, 0.97)
        # gehaeufte Ausfaelle: Schwelle auf korreliertem Rauschen (AR(1) entlang der Messreihenfolge)
        e = rng.normal(0.0, 1.0, n)
        z = np.empty(n)
        z[0] = e[0]
        s = np.sqrt(1 - DROP_RHO ** 2)
        for i in range(1, n):
            z[i] = DROP_RHO * z[i - 1] + s * e[i]
        echo = valid & (_phi(z) >= p)
        # Distanzrauschen
        sig = (NOISE_MM[0] + NOISE_MM[1] * np.where(valid, d, 0.0)) * self.noise_scale
        mm = d * 1000.0 + rng.normal(0.0, 1.0, n) * sig
        out = rng.random(n) < OUTLIER_P * min(self.noise_scale, 1.0 / OUTLIER_P)
        mm = mm + out * rng.normal(0.0, OUTLIER_MM * self.noise_scale, n)
        mm = np.round(mm / DIST_Q) * DIST_Q
        return np.where(echo & (mm >= MIN_RANGE * 1000.0), mm, 0.0)


def carrier_occlusion(angle_deg, true_dist_m, rng, center_deg=180.0, width_deg=75.0, near=(0.22, 0.45)):
    """Koerper der tragenden Person verdeckt einen Sektor (Lidar-Winkel, 0 = vorne, im Uhrzeigersinn):
    dort misst der Lidar 0.22..0.45 m (der Server verwirft < 0.5 m ohnehin). width_deg = 0 -> aus."""
    if width_deg <= 0:
        return true_dist_m
    a = (np.asarray(angle_deg, float) - center_deg + 180.0) % 360.0 - 180.0
    inside = np.abs(a) <= width_deg / 2
    # Rand des Koerpers weiter weg, Mitte nah (Rumpf)
    body = near[0] + (near[1] - near[0]) * (np.abs(a) / max(width_deg / 2, 1e-6)) ** 2
    body = body + rng.normal(0.0, 0.01, len(a))
    return np.where(inside, np.minimum(true_dist_m, body), true_dist_m)
