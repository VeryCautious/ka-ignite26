"""Bewegungsmodell einer Einsatzkraft, Autopilot und manuelle Steuerung (nur numpy).

Walker       Koerper mit Geschwindigkeits-/Drehraten-Grenzen, Kollision (Kreis r=0.25 m, gleitet an
             Waenden entlang), Gangwackeln des Sensors, Posen-Historie fuer pose_at(t)
NavGrid      Belegungsraster aus der Welt (Abstand zu Waenden, erreichbare Zellen, A*)
Autopilot    laeuft selbststaendig: zufaellige erreichbare Ziele, bevorzugt unerkundete Bereiche,
             A* + Glaettung, Verfolgung mit Vorausschaupunkt, Pausen/Umsehen an Zielen
ManualControl  Tastenbefehle -> Sollgeschwindigkeiten (Konzept siehe Klasse und SIM.md)

Pose (x, y, theta): theta mathematisch positiv, Blickrichtung = Koerper-y = (-sin theta, cos theta).
Befehle im Koerperrahmen: v vorwaerts (+y), vs seitwaerts (+x = rechts), w Drehrate (+ = links).
"""
import heapq
import math
from collections import deque

import numpy as np

RADIUS = 0.25


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def forward(theta):
    return -math.sin(theta), math.cos(theta)


def heading_to(dx, dy):
    """Posenwinkel theta, der in Richtung (dx, dy) blickt."""
    return math.atan2(-dx, dy)


# --- Koerper -----------------------------------------------------------------------------------
class Walker:
    V_MAX, V_BACK, V_SIDE = 2.2, 0.8, 0.8     # m/s
    ACC, DEC = 1.2, 2.5                        # m/s^2
    W_MAX, W_ACC = math.radians(120), math.radians(400)   # rad/s, rad/s^2

    def __init__(self, world, pose, rng, radius=RADIUS, wobble=True, history_s=3.0):
        self.world, self.rng, self.radius = world, rng, radius
        self.x, self.y, self.th = (float(v) for v in pose)
        self.v = self.vs = self.w = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.t = 0.0
        self.wobble_on = wobble
        self.phase = 0.0          # Gangphase
        self.jit = 0.0            # langsames Zittern der Hand (rad, Ornstein-Uhlenbeck)
        self.collisions = 0       # Zeitschritte, in denen eine Wand die Bewegung gebremst hat
        self.distance = 0.0       # zurueckgelegter Weg
        self.others = []          # [(x, y)] andere Kraefte, gegen die nicht gelaufen werden soll
        self.hist = deque(maxlen=int(history_s * 200) + 10)
        self.hist.append((self.t, *self.sensor_pose()))

    def set_command(self, v, vs, w):
        self.cmd = (float(v), float(vs), float(w))

    def _free(self, x, y):
        if not self.world.is_free((x, y), self.radius):
            return False
        return all((x - ox) ** 2 + (y - oy) ** 2 >= (2 * self.radius) ** 2 for ox, oy in self.others)

    def step(self, dt):
        cv, cs, cw = self.cmd
        cv = min(max(cv, -self.V_BACK), self.V_MAX)
        cs = min(max(cs, -self.V_SIDE), self.V_SIDE)
        cw = min(max(cw, -self.W_MAX), self.W_MAX)

        def ramp(cur, tgt, up, down):
            a = up if abs(tgt) > abs(cur) and tgt * cur >= 0 else down
            return cur + min(max(tgt - cur, -a * dt), a * dt)

        self.v = ramp(self.v, cv, self.ACC, self.DEC)
        self.vs = ramp(self.vs, cs, self.ACC, self.DEC)
        self.w = ramp(self.w, cw, self.W_ACC, self.W_ACC)
        self.th = wrap(self.th + self.w * dt)
        fx, fy = forward(self.th)                 # vorne
        rx, ry = fy, -fx                          # rechts
        dx = (self.v * fx + self.vs * rx) * dt
        dy = (self.v * fy + self.vs * ry) * dt
        if dx or dy:
            if self._free(self.x + dx, self.y + dy):
                self.x += dx
                self.y += dy
                self.distance += math.hypot(dx, dy)
            else:                                 # an der Wand entlang gleiten
                self.collisions += 1
                for ddx, ddy in ((dx, 0.0), (0.0, dy)):
                    if (ddx or ddy) and self._free(self.x + ddx, self.y + ddy):
                        self.x += ddx
                        self.y += ddy
                        self.distance += math.hypot(ddx, ddy)
                        break
                else:
                    self.v *= 0.5
                    self.vs *= 0.5
        # Gangwackeln: Schritt ~1.8 Hz, Oberkoerper dreht mit der halben Frequenz, Hand zittert
        speed = math.hypot(self.v, self.vs)
        self.phase = (self.phase + 2 * math.pi * (1.2 + 0.5 * min(speed, 1.6)) * 0.5 * dt) % (2 * math.pi)
        tau, sd = 0.4, math.radians(0.8)
        self.jit += -self.jit / tau * dt + sd * math.sqrt(2 * dt / tau) * self.rng.normal()
        self.t += dt
        self.hist.append((self.t, *self.sensor_pose()))

    def sensor_pose(self):
        """Wahre Pose des Sensors (Koerper + Wackeln)."""
        if not self.wobble_on:
            return self.x, self.y, self.th
        speed = min(math.hypot(self.v, self.vs), 1.6)
        amp_yaw = math.radians(2.5) * speed / 1.2
        amp_side = 0.02 * speed / 1.2
        yaw = amp_yaw * math.sin(self.phase) + self.jit
        side = amp_side * math.sin(self.phase + 0.5 * math.pi)
        fx, fy = forward(self.th)
        return self.x + side * fy, self.y - side * fx, wrap(self.th + yaw)

    def pose_at(self, t):
        """Sensorpose zur Zeit t (linear zwischen den Zeitschritten), t innerhalb der Historie."""
        h = self.hist
        if t >= h[-1][0]:
            return h[-1][1:]
        if t <= h[0][0]:
            return h[0][1:]
        return self.poses_at(np.array([t]))[0]

    def poses_at(self, ts):
        """(N,) Zeiten -> (N,3) Sensorposen (vektorisiert, Winkel abgewickelt interpoliert)."""
        H = np.array(self.hist)
        th = np.unwrap(H[:, 3])
        ts = np.asarray(ts, float)
        out = np.c_[np.interp(ts, H[:, 0], H[:, 1]), np.interp(ts, H[:, 0], H[:, 2]),
                    np.interp(ts, H[:, 0], th)]
        out[:, 2] = (out[:, 2] + np.pi) % (2 * np.pi) - np.pi
        return out


# --- Navigation ---------------------------------------------------------------------------------
class NavGrid:
    """Raster (res m) mit Wandabstand je Zelle; erreichbare Zellen ab einem Startpunkt; A*."""

    def __init__(self, world, start_xy, radius=RADIUS, res=0.1, margin=0.05):
        self.world, self.res = world, res
        b = world.bounds
        self.x0, self.y0 = b[0] - 0.5, b[1] - 0.5
        self.nx = int(math.ceil((b[2] - b[0] + 1.0) / res))
        self.ny = int(math.ceil((b[3] - b[1] + 1.0) / res))
        xs = self.x0 + (np.arange(self.nx) + 0.5) * res
        ys = self.y0 + (np.arange(self.ny) + 0.5) * res
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        self.clear = world.wall_distance(np.c_[X.ravel(), Y.ravel()]).reshape(self.nx, self.ny)
        self.need = radius + margin
        free = self.clear >= self.need
        # erreichbar ab Start (Flutfuellung, 8 Nachbarn)
        si, sj = self.cell(start_xy)
        if not (0 <= si < self.nx and 0 <= sj < self.ny) or not free[si, sj]:
            k = np.argmin(np.where(free, (X - start_xy[0]) ** 2 + (Y - start_xy[1]) ** 2, np.inf))
            si, sj = divmod(int(k), self.ny)
        reach = np.zeros_like(free)
        reach[si, sj] = True
        q = deque([(si, sj)])
        while q:
            i, j = q.popleft()
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                a, c = i + di, j + dj
                if 0 <= a < self.nx and 0 <= c < self.ny and free[a, c] and not reach[a, c]:
                    reach[a, c] = True
                    q.append((a, c))
        # Zellen ausserhalb des Gebaeudes (Grundriss mit Luecken) meiden: nur Zellen, die in den
        # meisten Richtungen von Waenden umschlossen sind, gelten als Ziel
        self.reach = reach
        self.free = free
        # Kosten: nah an Waenden teurer -> Pfade in der Flur-/Tuermitte
        self.cost = 1.0 + 2.0 * np.clip((0.8 - self.clear) / 0.8, 0.0, 1.0) ** 2

    def cell(self, xy):
        return int((xy[0] - self.x0) / self.res), int((xy[1] - self.y0) / self.res)

    def center(self, i, j):
        return self.x0 + (i + 0.5) * self.res, self.y0 + (j + 0.5) * self.res

    def clearance(self, xy):
        i, j = self.cell(xy)
        if 0 <= i < self.nx and 0 <= j < self.ny:
            return float(self.clear[i, j])
        return 0.0

    def astar(self, start_xy, goal_xy, max_expand=200000):
        """-> Liste von Punkten (Weltkoordinaten) oder None."""
        s, g = self.cell(start_xy), self.cell(goal_xy)
        if not (0 <= g[0] < self.nx and 0 <= g[1] < self.ny) or not self.reach[g]:
            return None
        if not (0 <= s[0] < self.nx and 0 <= s[1] < self.ny) or not self.free[s]:
            s = self._nearest_free(s)
            if s is None:
                return None
        nb = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        openq = [(0.0, 0.0, s)]
        came = {s: None}
        gcost = {s: 0.0}
        n = 0
        while openq:
            _, gc, cur = heapq.heappop(openq)
            if cur == g:
                break
            if gc > gcost.get(cur, math.inf):
                continue
            n += 1
            if n > max_expand:
                return None
            i, j = cur
            for di, dj, L in nb:
                a, c = i + di, j + dj
                if 0 <= a < self.nx and 0 <= c < self.ny and self.free[a, c]:
                    if di and dj and not (self.free[i + di, j] and self.free[i, j + dj]):
                        continue
                    ng = gc + L * self.cost[a, c]
                    if ng < gcost.get((a, c), math.inf):
                        gcost[(a, c)] = ng
                        came[(a, c)] = cur
                        h = math.hypot(a - g[0], c - g[1])
                        heapq.heappush(openq, (ng + h, ng, (a, c)))
        if g not in came:
            return None
        path = []
        cur = g
        while cur is not None:
            path.append(self.center(*cur))
            cur = came[cur]
        return path[::-1]

    def _nearest_free(self, s):
        best, bd = None, math.inf
        for i in range(max(0, s[0] - 10), min(self.nx, s[0] + 11)):
            for j in range(max(0, s[1] - 10), min(self.ny, s[1] + 11)):
                if self.free[i, j]:
                    d = (i - s[0]) ** 2 + (j - s[1]) ** 2
                    if d < bd:
                        best, bd = (i, j), d
        return best

    def line_ok(self, a, b, need):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(2, int(L / (self.res * 0.5)))
        for k in range(n + 1):
            f = k / n
            if self.clearance((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))) < need:
                return False
        return True

    def smooth(self, path):
        """Abkuerzen per Sichtlinie (mit Sicherheitsabstand), dann fein abtasten."""
        if not path or len(path) < 3:
            return path
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            # min. Abstand entlang des Originalpfads bis j als Massstab
            j_best = i + 1
            for j in range(len(path) - 1, i + 1, -1):
                seg = path[i:j + 1]
                need = min(self.need + 0.25, min(self.clearance(p) for p in seg) - 0.02)
                if self.line_ok(path[i], path[j], max(need, self.need)):
                    j_best = j
                    break
            out.append(path[j_best])
            i = j_best
        # gleichmaessig abtasten (0.1 m)
        dense = [out[0]]
        for a, b in zip(out[:-1], out[1:]):
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            n = max(1, int(L / 0.1))
            dense += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
        return dense


class Autopilot:
    """Laeuft selbststaendig durchs Gebaeude, bevorzugt Bereiche, die noch keiner gesehen hat."""

    def __init__(self, world, rng, start_xy, radius=RADIUS, speed=(1.0, 1.4), seen_res=1.0, seen_r=3.5):
        self.world, self.rng = world, rng
        self.nav = NavGrid(world, start_xy, radius)
        self.speed_range = speed
        self.path, self.k = None, 0
        self.state, self.until = "PLANEN", 0.0
        self.look = []                     # Folge von Zielwinkeln beim Umsehen
        self.v_cruise = rng.uniform(*speed)
        self.goal = None
        self.last_prog = (0.0, start_xy)
        b = world.bounds
        self.sres = seen_res
        self.sx0, self.sy0 = b[0], b[1]
        self.seen = np.zeros((int((b[2] - b[0]) / seen_res) + 2, int((b[3] - b[1]) / seen_res) + 2))
        self.seen_r = seen_r
        # Zielkandidaten: erreichbare Zellen mit etwas Platz
        ok = self.nav.reach & (self.nav.clear >= radius + 0.25)
        ii, jj = np.nonzero(ok if ok.any() else self.nav.reach)
        cands = np.c_[self.nav.x0 + (ii + 0.5) * self.nav.res, self.nav.y0 + (jj + 0.5) * self.nav.res]
        if len(cands) > 4000:
            cands = cands[rng.permutation(len(cands))[:4000]]
        # nur Ziele "im Gebaeude": in mindestens 7 von 8 Richtungen eine Wand in 12 m (Grundrisse aus
        # Aufnahmen haben Luecken, durch die die Flutfuellung nach draussen laeuft)
        ang = np.radians(np.arange(0, 360, 45) + 10.0)
        dirs = np.tile(np.c_[np.cos(ang), np.sin(ang)], (len(cands), 1))
        hits = np.isfinite(world.raycast(np.repeat(cands, 8, 0), dirs, 12.0)).reshape(-1, 8).sum(1)
        inside = hits >= 7
        self.cands = cands[inside] if inside.sum() >= 20 else cands
        self.goals_reached = 0
        self.mark_seen(start_xy)

    def mark_seen(self, xy):
        r = int(math.ceil(self.seen_r / self.sres))
        ci, cj = int((xy[0] - self.sx0) / self.sres), int((xy[1] - self.sy0) / self.sres)
        for i in range(max(0, ci - r), min(self.seen.shape[0], ci + r + 1)):
            for j in range(max(0, cj - r), min(self.seen.shape[1], cj + r + 1)):
                cx, cy = self.sx0 + (i + 0.5) * self.sres, self.sy0 + (j + 0.5) * self.sres
                if (cx - xy[0]) ** 2 + (cy - xy[1]) ** 2 <= self.seen_r ** 2:
                    self.seen[i, j] = min(self.seen[i, j] + 0.02, 1.0)

    def _novelty(self, pts):
        i = np.clip(((pts[:, 0] - self.sx0) / self.sres).astype(int), 0, self.seen.shape[0] - 1)
        j = np.clip(((pts[:, 1] - self.sy0) / self.sres).astype(int), 0, self.seen.shape[1] - 1)
        return 1.0 - self.seen[i, j]

    def pick_goal(self, xy):
        if len(self.cands) == 0:
            return None
        sel = self.cands[self.rng.integers(0, len(self.cands), min(300, len(self.cands)))]
        dist = np.hypot(sel[:, 0] - xy[0], sel[:, 1] - xy[1])
        score = 2.0 * self._novelty(sel) - 0.04 * dist + self.rng.uniform(0, 0.6, len(sel))
        score[dist < 2.5] = -9
        for k in np.argsort(-score)[:12]:
            path = self.nav.astar(xy, tuple(sel[k]))
            if path is not None and len(path) > 5:
                return self.nav.smooth(path)
        return None

    def control(self, walker, t):
        """-> (v, vs, w) Sollwerte fuer den Walker."""
        x, y, th = walker.x, walker.y, walker.th
        if int(t * 10) % 5 == 0:
            self.mark_seen((x, y))
        if self.state == "PLANEN":
            self.path = self.pick_goal((x, y))
            self.k = 0
            if self.path is None:
                self.state, self.until = "UMSEHEN", t + 2.0
                self.look = [wrap(th + self.rng.uniform(-2, 2))]
                return 0.0, 0.0, 0.0
            self.state = "GEHEN"
            self.v_cruise = self.rng.uniform(*self.speed_range)
            self.last_prog = (t, (x, y))
        if self.state == "GEHEN":
            return self._follow(walker, t)
        # Pause / Umsehen
        if self.look:
            err = wrap(self.look[0] - th)
            if abs(err) < math.radians(4):
                self.look.pop(0)
            return 0.0, 0.0, max(-1.0, min(1.0, 2.5 * err))
        if t >= self.until:
            self.state = "PLANEN"
        return 0.0, 0.0, 0.0

    def _follow(self, walker, t):
        x, y, th = walker.x, walker.y, walker.th
        P = self.path
        # naechster Pfadpunkt (nur vorwaerts suchen)
        k = self.k
        best = k
        bd = math.inf
        for i in range(k, min(len(P), k + 30)):
            d = (P[i][0] - x) ** 2 + (P[i][1] - y) ** 2
            if d < bd:
                best, bd = i, d
        self.k = best
        end = P[-1]
        dist_end = math.hypot(end[0] - x, end[1] - y)
        if dist_end < 0.3 or (self.k >= len(P) - 1 and dist_end < 0.6):
            self.goals_reached += 1
            self.state = "UMSEHEN"
            self.until = t + self.rng.uniform(0.5, 2.5)
            n = int(self.rng.integers(0, 3))
            self.look = [wrap(th + self.rng.choice([-1, 1]) * self.rng.uniform(0.6, 1.4) * (i % 2 * -2 + 1))
                         for i in range(n)]
            return 0.0, 0.0, 0.0
        # festgefahren?
        if t - self.last_prog[0] > 3.0:
            if math.hypot(x - self.last_prog[1][0], y - self.last_prog[1][1]) < 0.3:
                self.state = "PLANEN"
                return 0.0, 0.0, 0.0
            self.last_prog = (t, (x, y))
        # Vorausschaupunkt: kurz in Engstellen, sonst weiter
        clear = self.nav.clearance((x, y))
        look = 0.45 if clear < 0.6 else 0.8
        j = self.k
        while j < len(P) - 1 and math.hypot(P[j][0] - x, P[j][1] - y) < look:
            j += 1
        tx, ty = P[j]
        err = wrap(heading_to(tx - x, ty - y) - th)
        w = max(-walker.W_MAX, min(walker.W_MAX, 3.0 * err))
        # langsamer bei grossem Kurswinkel, in Engstellen und vor dem Ziel
        v = self.v_cruise * max(0.0, math.cos(err)) ** 2
        if abs(err) > math.radians(60):
            v = 0.0
        v = min(v, 0.5 + 1.5 * max(clear - 0.3, 0.0), 0.3 + 1.0 * dist_end)
        return v, 0.0, w


class ManualControl:
    """Tastatursteuerung im Terminal.

    Ein Terminal meldet nur Tastendruecke (beim Halten wiederholt, nach ~0.25..0.5 s Verzoegerung), kein
    Loslassen. Daher: Taste = Sollwert mit Haltezeit. W/S/Q/E setzen die Soll-Geschwindigkeit und halten
    sie HOLD s lang; die Tastenwiederholung beim Gedrueckthalten frischt das laufend auf. Danach rollt die
    Kraft weich aus (Sollwert klingt mit DECAY ab, der Koerper bremst begrenzt). A/D drehen je Druck um
    TURN_STEP Grad (Halten = fortlaufend drehen, hoechstens TURN_AHEAD voraus -> kein Nachlaufen).
    Grossbuchstabe (Shift) = schneller, +/- aendert das Grundtempo, Leertaste = sofort stehen.
    """
    HOLD, DECAY = 0.6, 0.35            # s
    TURN_STEP, TURN_AHEAD = math.radians(15), math.radians(25)
    SPEEDS = (0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.7, 2.0)

    def __init__(self, speed=1.2):
        self.level = min(range(len(self.SPEEDS)), key=lambda i: abs(self.SPEEDS[i] - speed))
        self.v = self.vs = 0.0
        self.t_v = self.t_s = -1e9
        self.th_goal = None
        self.message = ""

    @property
    def speed(self):
        return self.SPEEDS[self.level]

    def key(self, k, t, theta):
        """k: Zeichen ('w', 'W', ' ', '+', ...) oder 'UP'/'DOWN'/'LEFT'/'RIGHT'. -> True wenn verarbeitet."""
        fast = 1.6 if (len(k) == 1 and k.isupper()) else 1.0
        kl = k.lower() if len(k) == 1 else k
        if kl in ("w", "UP"):
            self.v, self.t_v = self.speed * fast, t
        elif kl in ("s", "DOWN"):
            self.v, self.t_v = -0.5 * self.speed * fast, t
        elif kl == "q":
            self.vs, self.t_s = -0.6 * fast, t
        elif kl == "e":
            self.vs, self.t_s = 0.6 * fast, t
        elif kl in ("a", "d", "LEFT", "RIGHT"):
            sign = 1.0 if kl in ("a", "LEFT") else -1.0
            base = theta if self.th_goal is None else self.th_goal
            off = wrap(base + sign * self.TURN_STEP * fast - theta)
            off = max(-self.TURN_AHEAD * fast, min(self.TURN_AHEAD * fast, off))
            self.th_goal = wrap(theta + off)
        elif k == " ":
            self.v = self.vs = 0.0
            self.t_v = self.t_s = -1e9
            self.th_goal = None
        elif k in ("+", "="):
            self.level = min(self.level + 1, len(self.SPEEDS) - 1)
            self.message = f"Tempo {self.speed:.1f} m/s"
        elif k in ("-", "_"):
            self.level = max(self.level - 1, 0)
            self.message = f"Tempo {self.speed:.1f} m/s"
        else:
            return False
        return True

    def stop(self):
        self.key(" ", 0.0, 0.0)

    def control(self, walker, t):
        def held(val, t0):
            age = t - t0
            if age <= self.HOLD:
                return val
            return val * math.exp(-(age - self.HOLD) / self.DECAY)

        v, vs = held(self.v, self.t_v), held(self.vs, self.t_s)
        w = 0.0
        if self.th_goal is not None:
            err = wrap(self.th_goal - walker.th)
            if abs(err) < math.radians(1):
                self.th_goal = None
            else:
                w = max(-walker.W_MAX, min(walker.W_MAX, 4.0 * err))
        return v, vs, w
