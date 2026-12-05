"""Zwei-Motor-Halterung fuer den Lidar: Rohmessung + Gelenkwinkel -> 3D-Punkte.

Gemeinsam benutzt von Sender (Simulation) und Server (3D-Engine). Nur numpy.

Koordinatensysteme (alle rechtshaendig, Meter):
    Lidar   x rechts, y vorne, z oben. Messebene z = 0. Winkel 0 Grad = vorne (+y), im Uhrzeigersinn
            (wie rplidar_odometry.polar_to_xy): x = d*sin(a), y = d*cos(a).
    Koerper Fusspunkt der Einsatzkraft/des Geraets am Boden, x rechts, y vorne (Blickrichtung), z oben.
    Welt    Kartenrahmen. Pose (x, y, theta), theta mathematisch positiv um z:
            p_welt = Rz(theta) @ p_koerper + (x, y, 0).

Halterung (mount-Beschreibung, wird vom Sender in jeder scan3d-Nachricht mitgeschickt):
    {"type": "two_axis",
     "axes": ["z", "x"],          # Drehachse von Gelenk 1 (aussen) und Gelenk 2 (innen), je "x"/"y"/"z"
     "lidar_offset": [0, 0, 0],   # m, optisches Zentrum im Rahmen nach beiden Gelenken
     "height": 1.2}               # m, Hoehe des Drehpunkts ueber dem Boden
    p_koerper = R1(j1) @ R2(j2) @ (p_lidar + lidar_offset) + (0, 0, height)
    Rx(a): positiv hebt +y nach +z ("Nase hoch"); Rz(a): positiv = gegen den Uhrzeigersinn von oben.
    Standard ["z", "x"]: Gelenk 1 = Schwenken (pan), Gelenk 2 = Kippen (tilt) der Messebene.
    Kippen 0..180 Grad deckt allein schon die ganze Kugel ab (Achse x bleibt immer in der Ebene).
"""
import numpy as np

DEFAULT_MOUNT = {"type": "two_axis", "axes": ["z", "x"], "lidar_offset": [0.0, 0.0, 0.0], "height": 1.2}
HORIZONTAL_TOL_DEG = 3.0   # Messebene gilt als waagrecht, wenn ihre Normale so nah an z liegt


def normalize_mount(m):
    """mount-dict pruefen und mit Standardwerten auffuellen. Wirft ValueError."""
    m = dict(DEFAULT_MOUNT, **(m or {}))
    if m.get("type") != "two_axis":
        raise ValueError(f"mount.type '{m.get('type')}' unbekannt (nur two_axis)")
    axes = list(m["axes"])
    if len(axes) != 2 or any(a not in ("x", "y", "z") for a in axes):
        raise ValueError("mount.axes: zwei aus x/y/z")
    off = [float(v) for v in m["lidar_offset"]]
    if len(off) != 3:
        raise ValueError("mount.lidar_offset: drei Zahlen")
    h = float(m["height"])
    if not (0.0 <= h <= 5.0):
        raise ValueError("mount.height: 0..5 m")
    return {"type": "two_axis", "axes": axes, "lidar_offset": off, "height": h}


def rot(axis, a_rad):
    """Rotationsmatrizen um eine Achse; a_rad Skalar -> (3,3), Feld (N,) -> (N,3,3)."""
    a = np.asarray(a_rad, float)
    c, s = np.cos(a), np.sin(a)
    o, z = np.ones_like(a), np.zeros_like(a)
    if axis == "x":
        m = [[o, z, z], [z, c, -s], [z, s, c]]
    elif axis == "y":
        m = [[c, z, s], [z, o, z], [-s, z, c]]
    elif axis == "z":
        m = [[c, -s, z], [s, c, z], [z, z, o]]
    else:
        raise ValueError(axis)
    return np.moveaxis(np.array(m, float), (0, 1), (-2, -1))


def lidar_points(angle_deg, dist_m):
    """Rohmessung -> (N,3) im Lidar-Rahmen (z = 0)."""
    a = np.radians(np.asarray(angle_deg, float))
    d = np.asarray(dist_m, float)
    return np.c_[d * np.sin(a), d * np.cos(a), np.zeros_like(d)]


def mount_rotation(mount, j1_deg, j2_deg):
    """Rotation Lidar -> Koerper fuer Gelenkwinkel (Skalar oder je Punkt)."""
    m = mount
    return rot(m["axes"][0], np.radians(j1_deg)) @ rot(m["axes"][1], np.radians(j2_deg))


def body_points(mount, angle_deg, dist_m, j1_deg, j2_deg):
    """Rohmessung + Gelenkwinkel (Skalar oder je Punkt, Grad) -> (N,3) im Koerperrahmen."""
    p = lidar_points(angle_deg, dist_m) + np.asarray(mount["lidar_offset"], float)
    R = mount_rotation(mount, j1_deg, j2_deg)
    if R.ndim == 2:
        q = p @ R.T
    else:
        q = np.einsum("nij,nj->ni", R, p)
    q[:, 2] += mount["height"]
    return q


def world_points(pose, body):
    """(N,3) Koerper -> Welt mit Pose (x, y, theta). Pose je Punkt (N,3) ist ebenfalls erlaubt."""
    pose = np.asarray(pose, float)
    if pose.ndim == 1:
        R = rot("z", pose[2])
        out = body @ R.T
        out[:, :2] += pose[:2]
        return out
    R = rot("z", pose[:, 2])
    out = np.einsum("nij,nj->ni", R, body)
    out[:, :2] += pose[:, :2]
    return out


def interpolate_joints(joints0, joints1, frac):
    """Gelenkwinkel je Punkt: linear zwischen Anfang (frac=0) und Ende (frac=1) der Umdrehung -> (N,2)."""
    j0, j1 = np.asarray(joints0, float), np.asarray(joints1, float)
    f = np.clip(np.asarray(frac, float), 0.0, 1.0)[:, None]
    return j0[None, :] + f * (j1 - j0)[None, :]


def is_horizontal(mount, j1_deg, j2_deg, tol_deg=HORIZONTAL_TOL_DEG):
    """True, wenn die Messebene bei diesen Gelenkwinkeln waagrecht liegt (Normale ~ +z oder -z)."""
    n = mount_rotation(mount, j1_deg, j2_deg) @ np.array([0.0, 0.0, 1.0])
    return abs(n[2]) >= np.cos(np.radians(tol_deg))


def horizontal_angles(mount, angle_deg, j1_deg, j2_deg):
    """Fuer eine waagrechte Messebene: Lidar-Winkel -> gleichwertige Winkel einer waagrecht
    montierten Lidar-Konvention (0 = Koerper vorne, im Uhrzeigersinn). Damit kann die 2D-Engine
    waagrechte Umdrehungen einer 3D-Halterung wie normale 2D-Scans benutzen."""
    p = lidar_points(angle_deg, np.ones(len(np.atleast_1d(angle_deg))))
    q = p @ mount_rotation(mount, j1_deg, j2_deg).T
    return np.degrees(np.arctan2(q[:, 0], q[:, 1])) % 360.0
