"""Nachrichtenformat Sender -> Server und gemeinsame Datentypen.

Sender-Seite braucht nur die Standardbibliothek (Revolution, revolution_to_json).
Server-Seite (parse_scans, Scan) braucht numpy.

POST /api/scan (Erweiterung des bisherigen Formats, alte Sender bleiben gueltig):
{
  "agent": "A", "session": "3f9a1c0b22de",
  "kind": "scan2d",            # optional, Standard "scan2d"; "scan3d" = Lidar auf Zwei-Motor-Halterung
  "source": "live",            # optional, Name der Quelle (nur Anzeige): live / replay / sim / live3d ...
  "sim": false,                # optional, true = simulierte Daten
  "world": "office",           # optional, nur Simulation: Name der Welt (Anzeige)
  "mount": {...},              # nur scan3d: Halterung, siehe fleet.kinematics
  "scans": [{
      "seq": 1234, "t": 1796415081.532, "period": 0.0914, "sent": 1796415081.540,
      "angle": [...], "dist": [...],             # wie bisher (Grad / mm, nur Punkte mit Echo)
      "joints0": [pan, tilt], "joints1": [pan, tilt],   # nur scan3d: Gelenkwinkel (Grad) am Anfang/Ende der Umdrehung
      "truth": [x, y, theta]                     # optional, nur Simulation: wahre Pose (Weltrahmen der Simulation) bei t
  }]
}
"""
KINDS = ("scan2d", "scan3d")
NAME_OK = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-.")
MAX_POINTS = 5000


class Revolution:
    """Eine Lidar-Umdrehung, wie eine Quelle sie liefert (Sender-Seite, nur Standardbibliothek).

    seq      Umdrehungsnummer (int, steigend)
    t_end    s, Ende der Umdrehung auf der Uhr der Quelle (beliebige Epoche, streng steigend)
    period   s, Dauer der Umdrehung
    angle_deg, dist_mm   Folgen gleicher Laenge, Messreihenfolge, nur Punkte mit Echo
    joints0, joints1     nur scan3d: (j1, j2) Grad am Anfang / Ende der Umdrehung
    truth    nur Simulation: wahre Pose (x, y, theta) bei t_end, Weltrahmen der Simulation
    """
    __slots__ = ("seq", "t_end", "period", "angle_deg", "dist_mm", "joints0", "joints1", "truth")

    def __init__(self, seq, t_end, period, angle_deg, dist_mm, joints0=None, joints1=None, truth=None):
        self.seq, self.t_end, self.period = int(seq), float(t_end), float(period)
        self.angle_deg, self.dist_mm = angle_deg, dist_mm
        self.joints0, self.joints1, self.truth = joints0, joints1, truth


def revolution_to_json(rev):
    """Revolution -> dict fuer "scans" (ohne "sent", das setzt der Sender beim Absenden)."""
    d = {"seq": rev.seq, "t": round(rev.t_end, 6), "period": round(rev.period, 6),
         "angle": [round(float(a), 3) for a in rev.angle_deg],
         "dist": [round(float(v), 1) for v in rev.dist_mm]}
    if rev.joints0 is not None:
        d["joints0"] = [round(float(v), 3) for v in rev.joints0]
        d["joints1"] = [round(float(v), 3) for v in (rev.joints1 if rev.joints1 is not None else rev.joints0)]
    if rev.truth is not None:
        d["truth"] = [round(float(rev.truth[0]), 4), round(float(rev.truth[1]), 4), round(float(rev.truth[2]), 5)]
    return d


def check_name(name):
    return isinstance(name, str) and 1 <= len(name) <= 32 and set(name) <= NAME_OK


# --- Server-Seite --------------------------------------------------------------------------
class Scan:
    """Eine Umdrehung auf Server-Seite, so wie Engines sie bekommen (numpy-Felder).

    agent, kind, seq
    t_end, period       Serveruhr (Sitzungs-Offset schon angewendet)
    angle_deg, dist_mm  np.ndarray, Rohwerte in Messreihenfolge
    t_pts               np.ndarray, Zeit je Punkt (Serveruhr), aus dem Winkel: t_end - Restwinkel/360*period
    joints              np.ndarray (N,2) Grad je Punkt oder None (nur scan3d)
    mount               normalisiertes mount-dict oder None (nur scan3d)
    truth               (x, y, theta) wahre Pose im Sim-Weltrahmen oder None
    pose_hint           (x, y, theta) Pose dieser Einsatzkraft aus der Primaer-Engine (vom Server gesetzt,
                        bevor nachrangige Engines den Scan bekommen) oder None
    """
    __slots__ = ("agent", "kind", "seq", "t_end", "period", "angle_deg", "dist_mm", "t_pts",
                 "joints", "mount", "truth", "pose_hint")

    def __init__(self, agent, kind, seq, t_end, period, angle_deg, dist_mm, joints0=None, joints1=None,
                 mount=None, truth=None):
        import numpy as np

        self.agent, self.kind, self.seq = agent, kind, seq
        self.t_end, self.period = float(t_end), float(period)
        self.angle_deg = np.asarray(angle_deg, float)
        self.dist_mm = np.asarray(dist_mm, float)
        self.t_pts = point_times(self.angle_deg, self.t_end, self.period)
        self.mount, self.truth, self.pose_hint = mount, truth, None
        self.joints = None
        if kind == "scan3d" and joints0 is not None:
            from fleet.kinematics import interpolate_joints

            frac = 1.0 - (self.t_end - self.t_pts) / self.period if self.period > 0 else np.ones(len(self.t_pts))
            self.joints = interpolate_joints(joints0, joints1 if joints1 is not None else joints0, frac)

    def xy_filtered(self, min_r=0.5, max_r=12.0, min_points=30):
        """Fuer 2D-Engines: (t_pts, pts (N,2)) nach Entfernungsfilter, None bei zu wenig Punkten.
        Gleiche Rechnung wie frueher fleet_engine.umdrehung_zu_scan."""
        import numpy as np

        from rplidar_odometry import polar_to_xy

        d = self.dist_mm / 1000.0
        if len(d) < min_points:
            return None
        keep = (d >= min_r) & (d <= max_r)
        if keep.sum() < min_points:
            return None
        return self.t_pts[keep], polar_to_xy(self.angle_deg[keep], d[keep])


def point_times(angle_deg, t_end, period):
    """Zeit je Punkt aus dem Winkel (der C1 dreht gleichmaessig); Winkel ueber 360 -> 0 abgewickelt,
    der letzte Punkt bekommt genau t_end, Winkelrauschen laesst die Zeit nie rueckwaerts laufen."""
    import numpy as np

    a = np.asarray(angle_deg, float)
    if len(a) == 0:
        return np.zeros(0)
    au = a + 360.0 * np.r_[0, np.cumsum(np.diff(a) < -180.0)]
    au = np.maximum.accumulate(au)
    return t_end - (au[-1] - au) / 360.0 * period


def parse_message(msg):
    """Kopf einer POST-/api/scan-Nachricht pruefen.
    -> dict(agent, session, kind, source, sim, world, mount) oder wirft ValueError (Text fuer HTTP 400)."""
    from fleet.kinematics import normalize_mount

    name = msg.get("agent")
    if not check_name(name):
        raise ValueError("agent: 1-32 Zeichen aus A-Z a-z 0-9 _ - .")
    kind = msg.get("kind") or "scan2d"
    if kind not in KINDS:
        raise ValueError(f"kind: eines von {', '.join(KINDS)}")
    mount = normalize_mount(msg.get("mount")) if kind == "scan3d" else None
    scans = msg.get("scans")
    if not isinstance(scans, list) or not scans:
        raise ValueError("scans: nicht-leere Liste erwartet")
    return {"agent": name, "session": str(msg.get("session", ""))[:64], "kind": kind,
            "source": str(msg.get("source") or ("live3d" if kind == "scan3d" else "live"))[:32],
            "sim": bool(msg.get("sim", False)), "world": (str(msg["world"])[:64] if msg.get("world") else None),
            "mount": mount}


def parse_scan_entry(s, kind):
    """Ein Eintrag aus "scans" -> dict mit numpy-Feldern (noch Senderuhr). Wirft ValueError/KeyError/TypeError."""
    import math

    import numpy as np

    t_in = float(s["t"])
    ang, dist = s["angle"], s["dist"]
    if not math.isfinite(t_in) or len(ang) != len(dist) or len(ang) > MAX_POINTS:
        raise ValueError("t/angle/dist")
    period = min(max(float(s.get("period") or 0.1), 0.02), 0.5)
    sent = s.get("sent")
    j0 = j1 = None
    if kind == "scan3d":
        j0 = [float(v) for v in s["joints0"]]
        j1 = [float(v) for v in s.get("joints1", j0)]
        if len(j0) != 2 or len(j1) != 2 or not all(math.isfinite(v) for v in j0 + j1):
            raise ValueError("joints0/joints1: je zwei Zahlen (Grad)")
    truth = s.get("truth")
    if truth is not None:
        truth = tuple(float(v) for v in truth)
        if len(truth) != 3 or not all(math.isfinite(v) for v in truth):
            raise ValueError("truth: [x, y, theta]")
    return {"t": t_in, "period": period, "seq": s.get("seq"),
            "sent": float(sent) if sent is not None else None,
            "angle": np.asarray(ang, float), "dist": np.asarray(dist, float),
            "joints0": j0, "joints1": j1, "truth": truth}
