"""Engine "recon3d": 3D-Modell aus scan3d mit eigener Posenschaetzung und Freiraum-Loeschung.

Unterschiede zur Engine "3d" (fleet/engines/map3d.py, von der sie erbt):
  Pose      eigene Schaetzung je Umdrehung (fleet.recon3d.localize.ICP3D: Punkt-zu-Ebene-ICP jeder gekippten
            Umdrehung gegen die bisherige 3D-Karte, Pose + Geschwindigkeit, Filter mit ehrlicher Unsicherheit).
            Start und Kartenrahmen aus der 2D-Engine (scan.pose_hint), damit beide Karten zusammenpassen.
  Karte     nur gut ausgerichtete Umdrehungen; Punkte mit der geschaetzten Geschwindigkeit entzerrt;
            Freiraum-Loeschung (Log-Odds, fleet.recon3d.voxels) gegen Geisterspuren von Personen/Tueren.
  Modell    in MapJob.build() (Karten-Thread): Boden/Decke, Waende, Durchgaenge mit Sturzhoehe, waagrechte
            Flaechen, Objekte (fleet.recon3d.model) -> JSON "model" + Dateien model.obj / model.ply.
JSON (GET /api/map?engine=recon3d) = 3D-Format aus ARCHITECTURE.md (voxel, count, bounds, points{url, format,
count}, agents) + "model": {"floor_z", "ceiling_z", "walls", "surfaces", "objects", "openings"},
"files": {"obj": url, "ply": url}. Wandhoehen z0/z1 absolut (Kartenrahmen), Flaechen/Objekte/Stuerze relativ
zum Boden.
Zustaende je Kraft (agent_states): VERFOLGT (sigma_pos <= 15 cm, frischer Abgleich), UNSICHER, VERLOREN,
WARTET (noch keine 2D-Pose zum Start); dazu "sigma_m" und "pose_src": "icp3d".

Optionen (zusaetzlich zu map3d): loc_voxel=0.1, carve=True, l_occ=5, map_period=3.0, max_model_points=250000.
"""
import time

import numpy as np

from fleet.engines.map3d import Map3DEngine, Map3DJob
from fleet.recon3d import localize as L
from fleet.recon3d.voxels import L_OCC, OccVoxels, free_samples


class Recon3DEngine(Map3DEngine):
    name = "recon3d"
    title = "3D-Modell"
    kinds = ("scan3d",)
    view = "3d"

    def __init__(self, **options):
        super().__init__(**options)
        o = options
        self.map_period = float(o.get("map_period", 3.0))      # Modell-Extraktion ist teurer als die Punktwolke
        self.carve = bool(o.get("carve", True))
        self.l_occ = int(o.get("l_occ", L_OCC))
        self.max_model_points = int(o.get("max_model_points", 250_000))
        self.loc = L.ICP3D(voxel=float(o.get("loc_voxel", 0.1)))
        self.occ = OccVoxels(self.voxel)
        self.n_integrated = 0

    def process(self, scan):
        if scan.kind != "scan3d" or scan.joints is None or scan.mount is None:
            return None
        t0 = time.perf_counter()
        ag = self._agent(scan)
        pack = L.scan_body(scan, min_range=self.min_range, max_range=self.max_range, self_radius=self.self_radius)
        e = self.loc.process(scan, pack)
        ag["scans"] += 1
        self.scans += 1
        ag["joints"] = scan.joints[-1].tolist() if len(scan.joints) else ag["joints"]
        ag["height"] = scan.mount["height"]
        ag["state3d"] = e.state
        if e.pose is not None:
            ag.update(pose=e.pose, pose_src="icp3d")
            tr = self.loc.tracks.get(scan.agent)
            w = getattr(tr, "world_pts", None)
            if e.good and w is not None and len(w):
                self.add_points(w)
                ag["points"] += len(w)
                if self.carve:
                    m = scan.mount
                    origin = (e.pose[0], e.pose[1], m["height"])
                    self.occ.update(w, free_samples(origin, w, self.voxel))
                self.n_integrated += 1
                self.on_points(scan, e.pose, w)
        dt = (time.perf_counter() - t0) * 1000.0
        self.proc_ms = dt if self.scans == 1 else 0.98 * self.proc_ms + 0.02 * dt
        return True

    def reset_agent(self, name):
        super().reset_agent(name)
        self.loc.reset_agent(name)

    def agent_states(self):
        out = {}
        for name, a in self._agents.items():
            p = a["pose"]
            tr = self.loc.tracks.get(name)
            sig = tr.sigma_pos() if tr is not None and tr.P is not None else None
            out[name] = {"pose": None if p is None else [round(float(v), 4) for v in p],
                         "state": a.get("state3d", "WARTET"), "pose_src": "icp3d",
                         "sigma_m": None if sig is None else round(sig, 3),
                         "scans": a["scans"], "points": a["points"], "height": a["height"], "joints": a["joints"]}
        return out

    def map_copy(self):
        n = self._n
        c = self._cnt[:n]
        sel = np.flatnonzero(c >= self.min_hits)
        agents = {name: {"pose": [round(v, 4) for v in a["pose"]] if a["pose"] is not None else None,
                         "height": a["height"], "scans": a["scans"], "state": a.get("state3d")}
                  for name, a in self._agents.items()}
        occ = self.occ.copy() if self.carve else None
        return Recon3DJob(self._version, self.voxel, c[sel].copy(), self._sum[sel].copy(), n, agents,
                          self.max_points, self.scans, self.points_in, self.proc_ms, occ, self.l_occ,
                          self.max_model_points)


class Recon3DJob(Map3DJob):
    def __init__(self, version, voxel, cnt, sums, voxels, agents, max_points, scans, points_in, proc_ms,
                 occ, l_occ, max_model_points):
        super().__init__(version, voxel, cnt, sums, voxels, agents, max_points, scans, points_in, proc_ms)
        self.occ, self.l_occ, self.max_model_points = occ, l_occ, max_model_points

    def build(self):
        from fleet.recon3d import model as M
        t0 = time.perf_counter()
        c, s = self.cnt, self.sums
        pts = s / np.maximum(c, 1)[:, None]
        if self.occ is not None and len(pts):
            keep = self.occ.value(pts) > self.l_occ
            pts, c = pts[keep], c[keep]
        if len(pts) > self.max_points:
            top = np.argpartition(-c, self.max_points - 1)[:self.max_points]
            pts, c = pts[top], c[top]
        is_free = None
        if self.occ is not None:
            occ = self.occ

            def is_free(xy):
                xy = np.atleast_2d(xy)
                zs = np.array([0.6, 1.0, 1.4])
                q = np.c_[np.repeat(xy, len(zs), 0), np.tile(zs, len(xy))]
                return (occ.value(q).reshape(len(xy), len(zs)) < 0).sum(1) >= 2
        mp = pts
        if len(mp) > self.max_model_points:
            mp = mp[np.argpartition(-c, self.max_model_points - 1)[:self.max_model_points]]
        t1 = time.perf_counter()
        try:
            model = M.extract(mp, is_free=is_free)
        except Exception as e:      # Modell darf die Punktwolke nie verhindern
            model = {"floor_z": None, "ceiling_z": None, "walls": [], "surfaces": [], "objects": [], "openings": [],
                     "error": f"{type(e).__name__}: {e}", "labels": None}
        t_model = (time.perf_counter() - t1) * 1000.0
        floor_pts = mp[model["labels"] == "floor"] if model.get("labels") is not None else None
        obj = M.to_obj(model, floor_pts).encode()
        ply = M.to_ply(mp, model.get("labels"))
        data = pts.astype("<f4").tobytes()
        count = int(len(pts))
        bounds = ([round(float(v), 3) for v in (*pts.min(0), *pts.max(0))] if count else [0.0] * 6)
        pub = M.public(model)
        js = {"voxel": self.voxel, "count": count, "bounds": bounds,
              "points": {"url": "{base}/points.bin?v={version}", "format": "float32-xyz-le", "count": count},
              "agents": self.agents, "model": pub,
              "files": {"obj": "{base}/model.obj?v={version}", "ply": "{base}/model.ply?v={version}"}}
        build_ms = (time.perf_counter() - t0) * 1000.0
        meta = {"count": count, "voxels": int(self.voxels), "scans": int(self.scans),
                "points_in": int(self.points_in), "voxel": self.voxel, "bounds": bounds, "bytes": len(data),
                "build_ms": round(build_ms, 1), "model_ms": round(t_model, 1), "process_ms": round(self.proc_ms, 2),
                "walls": len(pub["walls"]), "openings": len(pub["openings"]), "surfaces": len(pub["surfaces"]),
                "objects": len(pub["objects"]), "floor_z": pub["floor_z"], "ceiling_z": pub["ceiling_z"]}
        return {"json": js, "files": {"points.bin": (data, "application/octet-stream"),
                                      "model.obj": (obj, "text/plain"),
                                      "model.ply": (ply, "application/octet-stream")}, "meta": meta}
