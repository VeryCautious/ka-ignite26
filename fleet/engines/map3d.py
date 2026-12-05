"""Engine "3d": gemeinsame 3D-Punktwolke (Voxel) aus scan3d-Umdrehungen.

Je Umdrehung:
    Rohmessung (Winkel, mm) + Gelenkwinkel je Punkt (scan.joints, vom Server linear zwischen
    joints0/joints1 interpoliert) --fleet.kinematics.body_points--> Koerperrahmen
    --world_points(Pose)--> Kartenrahmen --> Voxel (Trefferzaehler + Summe der Trefferlagen).
Pose: scan.pose_hint (Pose der Primaer-Engine "2d" bei t_end), sonst letzte bekannte Pose dieser
Einsatzkraft, sonst (0, 0, 0). Die Pose gilt fuer die ganze Umdrehung (~0,1 s): Bewegungsverzerrung
wird ignoriert (bei 1 m/s Gehen bis ~10 cm Versatz innerhalb einer Umdrehung). Die 2D-Engine
ordnet scan3d-Umdrehungen nur ein, solange die Messebene ungefaehr waagrecht liegt; dazwischen
liefert sie ihre zuletzt geschaetzte bzw. vorhergesagte Pose.

Filter: Entfernung 0,15..12 m; Punkte im Zylinder self_radius um die eigene Hochachse unterhalb
des Drehpunkts (Traeger, Stativ) werden verworfen.
Ausgabe: Schwerpunkte aller Voxel mit >= min_hits Treffern, hoechstens max_points (die meistgetroffenen).
Keine Freiraum-Loeschung: was sich bewegt (Personen, Tueren), bleibt als Spur in der Wolke.

Erweiterung (z.B. Flaechen-/Mesh-Rekonstruktion, eigene Posenschaetzung): Unterklasse und
pose_for() / body_points() / add_points() / on_points(scan, pose, pts) ueberschreiben;
voxel_arrays(min_hits) liefert Schwerpunkte + Trefferzahl aller Voxel, Map3DJob.cnt/.sums die Kopie.

Optionen (Engine(**options)): voxel=0.05, min_hits=2, max_points=300000, max_voxels=4000000,
min_range=0.15, max_range=12.0, self_radius=0.3.
"""
import time

import numpy as np

from fleet import kinematics as kin
from fleet.engines.base import Engine, MapJob

VOXEL = 0.05
MIN_HITS = 2
MAX_POINTS = 300_000
MAX_VOXELS = 4_000_000
MIN_RANGE, MAX_RANGE = 0.15, 12.0
SELF_RADIUS = 0.3
_OFF = 1 << 20          # Voxelindex-Versatz: 21 Bit je Achse -> +-52 km bei 5 cm


def voxel_keys(pts, voxel):
    """(N,3) m -> (N,) int64-Schluessel der Voxel."""
    ijk = np.floor(pts / voxel).astype(np.int64) + _OFF
    np.clip(ijk, 0, (1 << 21) - 1, out=ijk)
    return (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2]


class Map3DEngine(Engine):
    name = "3d"
    title = "3D-Raum"
    kinds = ("scan3d",)
    view = "3d"

    def __init__(self, **options):
        super().__init__(**options)
        o = options
        self.voxel = float(o.get("voxel", VOXEL))
        self.min_hits = int(o.get("min_hits", MIN_HITS))
        self.max_points = int(o.get("max_points", MAX_POINTS))
        self.max_voxels = int(o.get("max_voxels", MAX_VOXELS))
        self.min_range = float(o.get("min_range", MIN_RANGE))
        self.max_range = float(o.get("max_range", MAX_RANGE))
        self.self_radius = float(o.get("self_radius", SELF_RADIUS))
        self._index = {}                                  # Schluessel -> Zeile
        self._cnt = np.zeros(1 << 16, np.int32)
        self._sum = np.zeros((1 << 16, 3), np.float64)
        self._n = 0
        self._agents = {}
        self._events = []
        self._version = 0
        self.scans = 0
        self.points_in = 0
        self.proc_ms = 0.0                                # gleitendes Mittel der Rechenzeit je Umdrehung
        self._full = False

    # --- Verarbeitung (in Einzelschritte zerlegt, damit Unterklassen z.B. die Posenschaetzung ersetzen) ---
    def process(self, scan):
        if scan.kind != "scan3d" or scan.joints is None or scan.mount is None:
            return
        t0 = time.perf_counter()
        ag = self._agent(scan)
        pose, src = self.pose_for(scan, ag)
        ag.update(pose=pose, pose_src=src, height=scan.mount["height"], joints=scan.joints[-1].tolist() if len(scan.joints) else ag["joints"])
        ag["scans"] += 1
        self.scans += 1
        body = self.body_points(scan)
        if len(body):
            pts = kin.world_points(pose, body)
            self.add_points(pts)
            ag["points"] += len(pts)
            self.on_points(scan, pose, pts)
        dt = (time.perf_counter() - t0) * 1000.0
        self.proc_ms = dt if self.scans == 1 else 0.98 * self.proc_ms + 0.02 * dt

    def _agent(self, scan):
        ag = self._agents.get(scan.agent)
        if ag is None:
            ag = self._agents[scan.agent] = {"pose": None, "pose_src": None, "scans": 0, "points": 0,
                                             "height": scan.mount["height"], "joints": None}
            self._events.append((time.time(), f"{scan.agent}: erste 3D-Umdrehung"))
        return ag

    def pose_for(self, scan, ag):
        """Pose (x, y, theta) fuer diese Umdrehung und ihre Herkunft ("2d" / "alt" / "null")."""
        if scan.pose_hint is not None:
            return tuple(float(v) for v in scan.pose_hint[:3]), "2d"
        if ag["pose"] is not None:
            return ag["pose"], "alt"
        return (0.0, 0.0, 0.0), "null"

    def body_points(self, scan):
        """Gefilterte Punkte der Umdrehung im Koerperrahmen (N,3)."""
        d = scan.dist_mm / 1000.0
        keep = (d >= self.min_range) & (d <= self.max_range)
        if not keep.any():
            return np.zeros((0, 3))
        jt = scan.joints[keep]
        body = kin.body_points(scan.mount, scan.angle_deg[keep], d[keep], jt[:, 0], jt[:, 1])
        if self.self_radius > 0:
            own = ((body[:, 0] ** 2 + body[:, 1] ** 2 < self.self_radius ** 2)
                   & (body[:, 2] < scan.mount["height"] + 0.1))
            body = body[~own]
        return body

    def on_points(self, scan, pose, pts):
        """Haken fuer Unterklassen/Erweiterungen: Weltpunkte (N,3) einer Umdrehung nach dem Eintragen."""

    # --- Zugriff auf die Karte (Engine-Thread) ----------------------------------------------
    def voxel_arrays(self, min_hits=1):
        """-> (Schwerpunkte (V,3) m, Trefferzahl (V,) int) aller Voxel mit >= min_hits Treffern (Kopien)."""
        c = self._cnt[:self._n]
        sel = np.flatnonzero(c >= min_hits)
        return self._sum[sel] / c[sel, None], c[sel].copy()

    def voxel_count(self):
        return self._n

    def add_points(self, pts):
        """Weltpunkte (N,3) in die Voxelkarte eintragen."""
        keys = voxel_keys(pts, self.voxel)
        uk, inv = np.unique(keys, return_inverse=True)
        cnt = np.bincount(inv, minlength=len(uk))
        sums = np.stack([np.bincount(inv, weights=pts[:, k], minlength=len(uk)) for k in range(3)], 1)
        idx, n, cap = self._index, self._n, self.max_voxels
        rows = np.empty(len(uk), np.int64)
        for i, k in enumerate(uk.tolist()):
            r = idx.get(k)
            if r is None:
                if n >= cap:
                    r = -1
                else:
                    r = idx[k] = n
                    n += 1
            rows[i] = r
        if n > len(self._cnt):
            size = min(max(2 * len(self._cnt), n), cap)
            self._cnt = np.concatenate([self._cnt, np.zeros(size - len(self._cnt), np.int32)])
            self._sum = np.concatenate([self._sum, np.zeros((size - len(self._sum), 3))])
        self._n = n
        ok = rows >= 0
        if not ok.all():
            if not self._full:
                self._full = True
                self._events.append((time.time(), f"3D-Karte voll ({cap} Voxel) - neue Bereiche werden nicht mehr aufgenommen"))
            rows, cnt, sums = rows[ok], cnt[ok], sums[ok]
        self._cnt[rows] += cnt.astype(np.int32)     # rows eindeutig -> einfaches += genuegt
        self._sum[rows] += sums
        self.points_in += len(pts)
        self._version += 1

    # --- Schnittstelle ----------------------------------------------------------------------
    def reset_agent(self, name):
        self._agents.pop(name, None)

    def agent_states(self):
        out = {}
        for name, a in self._agents.items():
            p = a["pose"]
            state = {"2d": "3D", "alt": "3D-POSE-ALT", "null": "3D-OHNE-POSE"}.get(a["pose_src"], "3D")
            out[name] = {"pose": list(p) if p is not None else None, "state": state, "scans": a["scans"],
                         "points": a["points"], "height": a["height"], "joints": a["joints"]}
        return out

    def new_events(self):
        ev, self._events = self._events, []
        return ev

    def map_version(self):
        return self._version

    def map_copy(self):
        n = self._n
        c = self._cnt[:n]
        sel = np.flatnonzero(c >= self.min_hits)
        agents = {name: {"pose": [round(v, 4) for v in a["pose"]] if a["pose"] is not None else None,
                         "height": a["height"], "scans": a["scans"]} for name, a in self._agents.items()}
        return Map3DJob(self._version, self.voxel, c[sel], self._sum[sel], n, agents,
                        self.max_points, self.scans, self.points_in, self.proc_ms)


class Map3DJob(MapJob):
    def __init__(self, version, voxel, cnt, sums, voxels, agents, max_points, scans, points_in, proc_ms):
        self.version, self.voxel, self.cnt, self.sums = version, voxel, cnt, sums
        self.voxels, self.agents, self.max_points = voxels, agents, max_points
        self.scans, self.points_in, self.proc_ms = scans, points_in, proc_ms

    def build(self):
        t0 = time.perf_counter()
        c, s = self.cnt, self.sums
        if len(c) > self.max_points:
            top = np.argpartition(-c, self.max_points - 1)[:self.max_points]
            c, s = c[top], s[top]
        pts = (s / np.maximum(c, 1)[:, None]).astype("<f4")
        if len(pts):
            lo, hi = pts.min(0), pts.max(0)
            bounds = [round(float(v), 3) for v in (*lo, *hi)]
        else:
            bounds = [0.0] * 6
        data = pts.tobytes()
        count = int(len(pts))
        build_ms = (time.perf_counter() - t0) * 1000.0
        js = {"voxel": self.voxel, "count": count, "bounds": bounds,
              "points": {"url": "{base}/points.bin?v={version}", "format": "float32-xyz-le", "count": count},
              "agents": self.agents}
        meta = {"count": count, "voxels": int(self.voxels), "scans": int(self.scans),
                "points_in": int(self.points_in), "voxel": self.voxel, "bounds": bounds,
                "bytes": len(data), "build_ms": round(build_ms, 1), "process_ms": round(self.proc_ms, 2)}
        return {"json": js, "files": {"points.bin": (data, "application/octet-stream")}, "meta": meta}
