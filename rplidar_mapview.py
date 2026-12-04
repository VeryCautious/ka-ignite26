#!/usr/bin/env python3
"""Karten-Viewer: spielt eine Aufnahme im festen Raum ab und zeigt, wie die Karte entsteht.

Die Sensor-Posen kommen aus rplidar_odometry.py; jede Umdrehung wird an ihrer Pose in die
Live-Karte aus rplidar_c1.py eingetragen (Verblassen auf 20 %, Loeschen nur durch Durchsehen,
gruen = stationaer, blau = Bewegung/neu, rot = verschwunden).

Aufruf:
    python3 rplidar_mapview.py                          # neueste Aufnahme, Fenster
    python3 rplidar_mapview.py captures/scan_X.csv --speed 0.5
    python3 rplidar_mapview.py captures/scan_X.csv --save   # GIF + Endbild statt Fenster

Im Fenster: Leertaste = Pause, r = von vorn.
"""
import argparse
import os
import sys
import time

import numpy as np

import rplidar_c1 as L
from rplidar_capture import capture_base, latest_capture
from rplidar_odometry import run_odometry, world_points


class Player:
    """Fuettert die Live-Karte zeitrichtig mit den Umdrehungen und ihren Posen."""

    def __init__(self, path, persist, floor, cell):
        self.out, self.scans, vox = run_odometry(path, verbose=False)
        a = np.array([o[:7] for o in self.out], dtype=float)
        self.t, self.xy, self.hdg = a[:, 0], a[:, 2:4], a[:, 4]
        self.t0, self.t1 = self.t[0], self.t[-1]
        self.walked = np.r_[0, np.cumsum(np.hypot(*np.diff(self.xy, axis=0).T))]
        wp = world_points(self.out, self.scans, vox, every=3)
        self.lo = np.minimum(np.percentile(wp, 0.5, axis=0), self.xy.min(0)) - 0.7
        self.hi = np.maximum(np.percentile(wp, 99.5, axis=0), self.xy.max(0)) + 0.7
        extent = max(16.0, float(np.abs(np.vstack([wp, self.xy])).max()) + 1.0)
        self._new_map = lambda: L.LiveMap(cell=cell, extent=extent, persist=persist, floor=floor,
                                          gone_span=L.GONE_SPAN)
        self.reset()

    def reset(self):
        self.map = self._new_map()
        self.k = 0

    def advance(self, now):
        while self.k < len(self.t) and self.t[self.k] <= now:
            p = self.scans[self.k]
            if len(p):
                ang = np.degrees(np.arctan2(p[:, 0], p[:, 1])) % 360.0
                pose = (self.xy[self.k, 0], self.xy[self.k, 1], -np.radians(self.hdg[self.k]))
                self.map.add_revolution(self.t[self.k], ang, np.hypot(p[:, 0], p[:, 1]), pose=pose)
            self.k += 1
        return self.map.render(now)


def build_figure(player, name, point_size):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    plt.style.use("dark_background")
    w, h = player.hi - player.lo
    fig, ax = plt.subplots(num=f"Karte - {name}", figsize=(9, 9 * h / w if w > h else 9), )
    ax.set_aspect("equal")
    ax.set_xlim(player.lo[0], player.hi[0])
    ax.set_ylim(player.lo[1], player.hi[1])
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True, alpha=0.12)
    sc = ax.scatter(np.empty(0), np.empty(0), s=point_size, linewidths=0, zorder=2)
    path_line, = ax.plot([], [], "-", color="#ffd54f", lw=2, alpha=0.9, zorder=4)
    ax.plot(*player.xy[0], "o", color="white", ms=7, zorder=5)
    arrow = ax.quiver([player.xy[0, 0]], [player.xy[0, 1]], [0.0], [0.6], angles="xy", scale_units="xy",
                      scale=1, color="white", width=0.006, zorder=6)
    ax.legend(
        handles=[
            Line2D([], [], ls="", marker="o", color=L.GREEN, label="stationaer"),
            Line2D([], [], ls="", marker="o", color=L.BLUE, label="Bewegung / neu"),
            Line2D([], [], ls="", marker="o", color=L.RED, label="verschwunden"),
            Line2D([], [], color="#ffd54f", lw=2, label="Pfad des Lidars"),
            Line2D([], [], ls="", marker=r"$\uparrow$", color="white", ms=12, label="Sensor 0 Grad"),
        ],
        loc="upper right", framealpha=0.6, fontsize=9,
    )
    title = ax.set_title("", fontsize=10)

    def draw(now, state=""):
        xy, rgba, n_ok, n_red = player.advance(now)
        sc.set_offsets(xy if len(xy) else np.empty((0, 2)))
        sc.set_facecolors(rgba)
        k = max(player.k - 1, 0)
        path_line.set_data(player.xy[:k + 1, 0], player.xy[:k + 1, 1])
        hd = np.radians(player.hdg[k])
        arrow.set_offsets([player.xy[k]])
        arrow.set_UVC([0.6 * np.sin(hd)], [0.6 * np.cos(hd)])
        title.set_text(f"{name}   t = {now - player.t0:5.1f} / {player.t1 - player.t0:.1f} s   "
                       f"Weg {player.walked[k]:5.1f} m   {n_ok} Zellen {state}")
        return sc, path_line, arrow, title

    return fig, draw


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture", nargs="?", help="CSV aus rplidar_capture.py (Standard: neueste)")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--persist", type=float, default=5.0)
    ap.add_argument("--floor", type=float, default=0.2)
    ap.add_argument("--cell", type=float, default=0.05)
    ap.add_argument("--size", type=float, default=4)
    ap.add_argument("--save", action="store_true", help="GIF + Endbild speichern statt Fenster zu oeffnen")
    ap.add_argument("--gif-step", type=float, default=0.2, help="s Aufnahmezeit pro GIF-Bild")
    args = ap.parse_args()

    path = args.capture or latest_capture()
    name = os.path.basename(capture_base(path))
    print(f"Aufnahme: {path} - berechne Pfad ...")
    player = Player(path, args.persist, args.floor, args.cell)

    if args.save:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.animation import PillowWriter

        fig, draw = build_figure(player, name, args.size)
        gif, png = capture_base(path) + "_map.gif", capture_base(path) + "_map.png"
        times = np.arange(player.t0, player.t1 + 1e-9, args.gif_step)
        writer = PillowWriter(fps=max(1, round(1 / args.gif_step * args.speed)))
        with writer.saving(fig, gif, dpi=70):
            for i, now in enumerate(times):
                draw(now)
                writer.grab_frame()
                print(f"\r  GIF-Bild {i + 1}/{len(times)}", end="", flush=True)
        draw(player.t1)
        fig.savefig(png, dpi=100)
        print(f"\nAnimation: {gif}\nEndbild:   {png}")
        return 0

    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, draw = build_figure(player, name, args.size)
    clk = {"pos": player.t0, "mono": time.monotonic(), "paused": False}

    def now():
        if clk["paused"]:
            return clk["pos"]
        return min(clk["pos"] + (time.monotonic() - clk["mono"]) * args.speed, player.t1)

    def on_key(event):
        if event.key == " ":
            clk["pos"], clk["mono"], clk["paused"] = now(), time.monotonic(), not clk["paused"]
        elif event.key == "r":
            player.reset()
            clk["pos"], clk["mono"] = player.t0, time.monotonic()

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        n = now()
        state = "[PAUSE]" if clk["paused"] else ("[ENDE]" if n >= player.t1 else "")
        return draw(n, state)

    _anim = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
