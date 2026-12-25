"""Lets the car map a floor by itself.

Again and again: find where the map ends (free floor next to "not seen yet"),
plan a way there that keeps off walls and furniture, and tell the car which
way to point. The car turns and steers on its own ("nav" in hold.h) and stops
by itself when something is close in front. When nothing is left to discover it
visits the corners it only saw from far away, then drives back to the start.

Works on 8 cm squares (2 x 2 map cells).

The LiDAR cannot see stairs going down: they look like free floor. Lines drawn
on the map ("lines") are never crossed and kept KEEP_LINE away from; closer
than STOP_LINE everything stops.
"""
import heapq
import math

import numpy as np

from slam import CELL, SIZE, wrap

G = 2 * CELL                 # m per planning square
N = SIZE // 2                # squares per side
KEEP = 3                     # squares: the middle of the car stays this far from a wall (0.24 m, no squeezing between chair legs)
TIGHT = 2                    # squares: only when nothing else is left, through a narrow place (0.16 m)
SOFT = 6                     # squares: closer than this costs extra
LOOK = 12                    # squares: near enough to see a place properly (0.96 m), no need to drive up to it
NEAR = 2.0                   # m: floor closer than this to the path counts as visited
KEEP_LINE = 6                # squares from a stairs line (0.48 m)
STOP_LINE = 0.36             # m from the car's middle: give up and stop
TOO_CLOSE = "离红线（楼梯或床）太近，已停。把车挪到空地中间再开始"
D8 = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
      (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]


def disc(r):
    k = int(r / G) + 1
    y, x = np.mgrid[-k:k + 1, -k:k + 1]
    m = x * x + y * y <= (r / G) ** 2
    return y[m], x[m]


def grow(m, n):
    """True squares plus everything up to n squares away (roughly round)."""
    m = m.copy()
    for i in range(n):
        o = m.copy()
        o[1:] |= m[:-1]
        o[:-1] |= m[1:]
        o[:, 1:] |= m[:, :-1]
        o[:, :-1] |= m[:, 1:]
        if i % 2:
            o[1:, 1:] |= m[:-1, :-1]
            o[:-1, :-1] |= m[1:, 1:]
            o[1:, :-1] |= m[:-1, 1:]
            o[:-1, 1:] |= m[1:, :-1]
        m = o
    return m


def clusters(m):
    """Connected groups of True squares -> list of (rows, cols)."""
    left = set(zip(*(a.tolist() for a in np.where(m))))
    out = []
    while left:
        s = left.pop()
        todo, got = [s], [s]
        while todo:
            r, c = todo.pop()
            for dr, dc, _ in D8:
                q = (r + dr, c + dc)
                if q in left:
                    left.remove(q)
                    todo.append(q)
                    got.append(q)
        a = np.array(got)
        out.append((a[:, 0], a[:, 1]))
    return out


def line_dist(line, x, y):
    x1, y1, x2, y2 = line
    dx, dy = x2 - x1, y2 - y1
    u = ((x - x1) * dx + (y - y1) * dy) / max(dx * dx + dy * dy, 1e-9)
    u = min(1.0, max(0.0, u))
    return math.hypot(x - x1 - u * dx, y - y1 - u * dy)


class Explorer:
    def __init__(self, slam, front, lines):
        self.slam, self.front, self.lines = slam, front, lines
        self.on = False
        self.msg = ""
        self.sure = True      # set by live_map: the place on the saved map is certain (stairs)
        self.stay = False     # drive to one place and stay there, do not come back
        self.tour, self.leg = None, 0
        self.clear()

    def clear(self):
        self.visited = np.zeros((N, N), bool)
        self.driven = np.zeros((N, N), bool)   # where the car has been: always a way back out
        self.done = np.zeros((N, N), bool)     # places that turned out to be not reachable / not solvable
        self.bumps = []                        # (row, col, until): something the LiDAR does not see
        self.path = []
        self.goal = None                       # (row, col, kind)
        self.home = None

    # ---- start / stop --------------------------------------------------------
    def start(self, speed, tour=None, leg=0, stay=False):
        self.tour = [tuple(p) for p in tour] if tour else None    # places to visit in order, on a known floor
        self.leg = leg
        self.stay = stay
        self.skipped = 0
        self.speed = int(min(255, max(170, speed)))
        self.on, self.msg = True, "正在看周围"
        self.path, self.goal = [], None
        self.asked = -9.0         # when "nav on" was last sent
        self.armed = False
        self.plan_t = self.goal_t = self.lost_t = -9.0
        self.track = []           # recent (t, x, y, h, wanted to drive)
        self.back_until = -9.0
        self.fails = 0
        self.first = None
        self.home_run = False
        self.keep = KEEP
        self.waits = 0            # times it waited to see whether a way becomes free
        self.wait_until = -9.0
        self.slam.eager = False
        self.stuck = []           # when it got stuck
        self.done[:] = False
        if self.home is None:
            self.home = tuple(self.slam.pose[:2])

    def stop(self, msg):
        if self.on:
            self.on, self.msg = False, msg
            self.path, self.goal = [], None
        return "nav off"

    # ---- stairs --------------------------------------------------------------
    def to_line(self, x, y):
        return min((line_dist(q, x, y) for q in self.lines), default=9.0)

    def heads_for_line(self, x, y, way, reach=0.7):
        """Would driving on in direction `way` bring it to a line?"""
        return any(self.to_line(x + d * math.cos(way), y + d * math.sin(way)) < 0.2 for d in np.arange(0, reach, 0.1)) \
            and self.to_line(x + 0.1 * math.cos(way), y + 0.1 * math.sin(way)) < self.to_line(x, y)

    def _line_squares(self, H, W):
        core = np.zeros((H, W), bool)
        for x1, y1, x2, y2 in self.lines:
            n = math.hypot(x2 - x1, y2 - y1)
            u = np.arange(-0.15, n + 0.15, 0.03) / max(n, 0.01)     # a bit past both ends
            r = np.floor((y1 + u * (y2 - y1)) / G + N / 2).astype(int) - self.r0
            c = np.floor((x1 + u * (x2 - x1)) / G + N / 2).astype(int) - self.c0
            k = (r >= 0) & (c >= 0) & (r < H) & (c < W)
            core[r[k], c[k]] = True
        return core, grow(core, KEEP_LINE)

    # ---- map -> squares ------------------------------------------------------
    @staticmethod
    def cell(x, y):
        return int(y / G + N / 2), int(x / G + N / 2)

    @staticmethod
    def xy(r, c):
        return (c + 0.5 - N / 2) * G, (r + 0.5 - N / 2) * G

    def squares(self, t):
        r0, r1, c0, c1 = self.slam.bounds(24)
        r0, c0 = r0 // 2 * 2, c0 // 2 * 2
        r1, c1 = min(SIZE, (r1 + 1) // 2 * 2), min(SIZE, (c1 + 1) // 2 * 2)
        q = self.slam.log[r0:r1, c0:c1]
        q = q.reshape(q.shape[0] // 2, 2, q.shape[1] // 2, 2)
        wall = q.max((1, 3)) > 0.5
        free = (q.min((1, 3)) < -0.3) & ~wall
        unknown = np.abs(q).max((1, 3)) < 0.3
        self.r0, self.c0 = r0 // 2, c0 // 2
        self.bumps = [b for b in self.bumps if b[2] > t]
        for r, c, _ in self.bumps:
            r, c = r - self.r0, c - self.c0
            if 0 <= r < wall.shape[0] and 0 <= c < wall.shape[1]:
                wall[max(0, r - 1):r + 2, max(0, c - 1):c + 2] = True
        return wall, free, unknown

    # ---- where next ----------------------------------------------------------
    def plan(self, t):
        wall, free, unknown = self.squares(t)
        H, W = wall.shape
        core, nogo = self._line_squares(H, W)
        wall |= core
        near = grow(wall, self.keep - 1)
        ok = free & ~near & ~nogo
        cost = np.ones((H, W), np.float32)
        ring = near
        for k in range(self.keep, SOFT):
            ring2 = grow(ring, 1)
            cost[ring2 & ~ring] += (SOFT - k) * 0.9
            ring = ring2
        x, y = self.slam.pose[:2]
        r, c = self.cell(x, y)
        r, c = r - self.r0, c - self.c0
        if not (0 <= r < H and 0 <= c < W):
            return False
        # it may stand closer to something than it would ever drive: let it out
        a, b = slice(max(0, r - 3), r + 4), slice(max(0, c - 3), c + 4)
        ok[a, b] |= ~wall[a, b] & ~unknown[a, b] & ~nogo[a, b]
        sub = np.s_[self.r0:self.r0 + H, self.c0:self.c0 + W]
        ok |= self.driven[sub] & ~wall & ~nogo
        cost[self.driven[sub] & near] += 4
        ok[r, c] = True
        ok[0] = ok[-1] = False
        ok[:, 0] = ok[:, -1] = False
        dist, prev = self._spread(ok, cost, r * W + c, W)
        reach = np.isfinite(dist)
        self.ok, self.shape = ok, (H, W)

        edge = np.zeros_like(free)
        edge[1:-1, 1:-1] = free[1:-1, 1:-1] & (unknown[:-2, 1:-1] | unknown[2:, 1:-1] | unknown[1:-1, :-2] | unknown[1:-1, 2:])
        edge &= ~self.done[sub] & ~grow(wall, 1) & ~nogo
        if self.tour is not None:
            return self._next_leg(t, dist, prev, reach, W)
        best = None
        behind = 0          # size of the largest unseen place it cannot get to
        for kind, m, least in (("new", edge, 4), ("near", reach & ~self.visited[sub] & ~self.done[sub], 14)):
            if self.home_run or (best and kind == "near"):
                break
            for rr, cc in clusters(m):
                if len(rr) < least:
                    continue
                if kind == "new":      # stand up to 0.5 m from it
                    at = self._views(rr, cc, reach & (dist * G > 0.3), wall, unknown)
                    if at is None:
                        at = np.zeros((H, W), bool)
                        at[rr, cc] = True
                        at = grow(at, 6) & reach
                    if not at.any():
                        behind = max(behind, len(rr))
                        continue
                    qr, qc = np.where(at)
                else:
                    qr, qc = rr, cc
                d = dist[qr, qc]
                i = int(d.argmin())
                value = d[i] * G - min(len(rr) * G, 2.5) * 0.6
                if best is None or value < best[0]:
                    best = (value, int(qr[i]), int(qc[i]), kind, rr, cc)
        if (best is None or best[3] == "near") and behind >= 6 and not self.home_run:
            # something is in the way: people move on, so look again; then try narrower
            if self.waits < 2:
                self.waits += 1
                self.wait_until = t + 2.5
                self.slam.eager = True       # draw every turn, so that whoever left disappears
                self.msg = "等一下，看看路空出来没有"
                self.path, self.goal = [], None
                return True
            if self.keep > TIGHT and behind >= 14:     # over a metre of unseen edge: worth squeezing for
                self.keep = TIGHT
                return self.plan(t)
        if best is None:
            if self.home_run or self.home is None:
                hr, hc = self.cell(*self.home)
            else:
                self.home_run = True
                hr, hc = self.cell(*self.home)
            hr, hc = hr - self.r0, hc - self.c0
            if not (0 <= hr < H and 0 <= hc < W) or not reach[hr, hc]:
                qr, qc = np.where(reach)
                if not len(qr):
                    return False
                i = int(((qr - hr) ** 2 + (qc - hc) ** 2).argmin())
                hr, hc = int(qr[i]), int(qc[i])
            best = (0, hr, hc, "home", None, None)
        return self._set_goal(t, best, prev, W)

    def _next_leg(self, t, dist, prev, reach, W):
        """Next place of the tour; one that cannot be reached is waited for once, then skipped."""
        qr, qc = np.where(reach)
        while True:
            last = self.leg >= len(self.tour)
            if last and self.stay:
                return False            # the one place it was sent to cannot be reached
            x, y = self.home if last else self.tour[self.leg]
            gr, gc = self.cell(x, y)
            d = (qr + self.r0 - gr) ** 2 + (qc + self.c0 - gc) ** 2
            i = int(d.argmin())
            if last or d[i] <= 25:      # within 0.4 m
                return self._set_goal(t, (0, int(qr[i]), int(qc[i]), "home" if last else "tour", None, None), prev, W)
            if self.keep > TIGHT:       # a narrow door or corner
                self.keep = TIGHT
                return self.plan(t)
            if self.waits < 1:
                self.waits, self.wait_until, self.slam.eager = 1, t + 2.5, True
                self.path, self.goal = [], None
                return True
            self.waits = 0
            self.missed = getattr(self, "missed", []) + [self.leg]
            self.leg += 1
            self.skipped += 1

    def _set_goal(self, t, best, prev, W):
        _, gr, gc, kind, rr, cc = best
        g = (gr + self.r0, gc + self.c0, kind)
        if self.goal is None or math.hypot(g[0] - self.goal[0], g[1] - self.goal[1]) > 6 or g[2] != self.goal[2]:
            self.goal_t = t
            self.fails = 0
        self.goal = g
        self.group = None if rr is None else (rr + self.r0, cc + self.c0)
        path, k = [], gr * W + gc
        while k >= 0:
            path.append((k // W + self.r0, k % W + self.c0))
            k = prev[k]
        self.path = path[::-1]
        self.msg = {"new": "去没看过的地方", "near": "把看得不细的地方补一遍", "home": "都看完了，回起点", "tour": "正在过去" if self.stay else "正在扫描"}[kind]
        return True

    def _views(self, rr, cc, reach, wall, unknown):
        """Places up to LOOK squares away with a free view of the middle of this edge."""
        k = int(((rr - rr.mean()) ** 2 + (cc - cc.mean()) ** 2).argmin())
        r0, c0 = int(rr[k]), int(cc[k])
        a, b = np.where(reach[max(0, r0 - LOOK):r0 + LOOK + 1, max(0, c0 - LOOK):c0 + LOOK + 1])
        a, b = a + max(0, r0 - LOOK), b + max(0, c0 - LOOK)
        near = (a - r0) ** 2 + (b - c0) ** 2 <= LOOK * LOOK
        a, b = a[near], b[near]
        if not len(a):
            return None
        u = np.linspace(0, 0.92, 16)[None, :]
        r = np.round(a[:, None] + (r0 - a[:, None]) * u).astype(int)
        c = np.round(b[:, None] + (c0 - b[:, None]) * u).astype(int)
        see = ~(wall[r, c] | unknown[r, c]).any(1)
        if not see.any():
            return None
        out = np.zeros_like(reach)
        out[a[see], b[see]] = True
        return out

    @staticmethod
    def _spread(ok, cost, start, W):
        """Cheapest way from start to every square."""
        okl, cl = ok.reshape(-1).tolist(), cost.reshape(-1).tolist()
        dist = [math.inf] * len(okl)
        prev = [-1] * len(okl)
        dist[start] = 0.0
        heap = [(0.0, start)]
        steps = [(dr * W + dc, w * 0.5) for dr, dc, w in D8]
        pop, push = heapq.heappop, heapq.heappush
        while heap:
            d, k = pop(heap)
            if d > dist[k]:
                continue
            ck = cl[k]
            for dk, w in steps:
                q = k + dk
                if okl[q]:
                    e = d + w * (ck + cl[q])
                    if e < dist[q]:
                        dist[q] = e
                        prev[q] = k
                        push(heap, (e, q))
        return np.array(dist, np.float32).reshape(ok.shape), prev

    def _clear_line(self, a, b):
        n = int(max(abs(a[0] - b[0]), abs(a[1] - b[1]))) * 2 + 1
        r = np.round(np.linspace(a[0], b[0], n)).astype(int) - self.r0
        c = np.round(np.linspace(a[1], b[1], n)).astype(int) - self.c0
        H, W = self.shape
        return bool(((r >= 0) & (c >= 0) & (r < H) & (c < W)).all() and self.ok[r, c].all())

    def give_up_goal(self):
        """Do not try this one again."""
        if self.goal is None:
            return
        if self.goal[2] == "tour":
            self.leg += 1
            self.waits, self.keep = 0, KEEP
            self.goal = None
            return
        spots = [self.goal[:2]] if self.group is None else list(zip(*(a.tolist() for a in self.group)))
        for r, c in spots:
            self.done[max(0, r - 2):r + 3, max(0, c - 2):c + 3] = True
        if self.goal[2] == "home":
            self.home = tuple(self.slam.pose[:2])
        self.goal = None

    # ---- one order per LiDAR turn -----------------------------------------------
    def tick(self, t, st, ok):
        """-> list of messages for the car. st = its status, ok = this turn fitted the map."""
        s = self.slam
        x, y, h = (float(v) for v in s.pose)
        heading = st.get("heading", 0.0)
        if ok:
            r, c = self.cell(x, y)
            dr, dc = disc(NEAR)
            r, c = np.clip(r + dr, 0, N - 1), np.clip(c + dc, 0, N - 1)
            self.visited[r, c] = True
            r, c = self.cell(x, y)
            self.driven[r - 1:r + 2, c - 1:c + 2] = True
        if not self.on:
            return []
        if self.first is None:
            self.first = t
        if not st.get("gyro"):
            return [self.stop("车上没有陀螺仪，不能自己跑")]
        # is the car listening?
        if not st.get("nav"):
            if self.armed:
                return [self.stop("你接手了，自动探索已停")]
            if t - self.asked > 1.0:
                if t - self.first > 6:
                    return [self.stop("车没有反应：要先烧录新程序")]
                self.asked = t
                return ["nav on"]
            return []
        self.armed = True
        stand = f"nav {heading:.1f} 0 {self.speed}"
        if self.lines and self.to_line(x, y) < STOP_LINE:
            return [self.stop(TOO_CLOSE)]
        if not ok or s.lost or (self.lines and not self.sure):   # not sure where it is: do not move
            if self.lost_t < 0:
                self.lost_t = t
            if t - self.lost_t > 12:
                return [self.stop("找不到自己在哪了，自动探索已停")]
            self.msg = "找位置中"
            return [stand]
        self.lost_t = -9.0
        if t - self.first < 1.5:
            return [stand]
        face = h + self.front + math.pi / 2         # where the car points, on the map
        behind = face + math.pi
        may_back = self.to_line(x + 0.35 * math.cos(behind), y + 0.35 * math.sin(behind)) > STOP_LINE + 0.1
        if t < self.back_until and may_back:
            return [f"nav {heading:.1f} -1 {self.speed}"]

        # stuck? wanted to drive but did not get anywhere
        self.track.append((t, x, y, h))
        self.track = [p for p in self.track if t - p[0] < 1.6]
        p = self.track[0]
        still = t - p[0] > 1.4 and math.hypot(x - p[1], y - p[2]) < 0.06 and abs(wrap(h - p[3])) < 0.25
        if still:
            self.track = []
            self.stuck = [q for q in self.stuck if t - q < 60] + [t]
            if len(self.stuck) > 10:
                return [self.stop("一直过不去，自动探索已停")]
            self.back_until = t + 0.45
            self.plan_t = -9.0
            self.fails += 1
            # remember it: the LiDAR may look over it
            self.bumps.append((*self.cell(x + 0.26 * math.cos(face), y + 0.26 * math.sin(face)), t + 90))
            if self.fails >= 3:
                self.give_up_goal()
                self.fails = 0
            self.msg = "前面过不去，换条路"
            return [f"nav {heading:.1f} -1 {self.speed}"] if may_back else [stand]

        if t < self.wait_until:
            self.track = []
            return [stand]
        if self.slam.eager:
            self.slam.eager = False
            self.plan_t = -9.0

        # arrived?
        if self.goal is not None:
            gx, gy = self.xy(*self.goal[:2])
            if math.hypot(gx - x, gy - y) < (0.3 if self.goal[2] == "tour" and not self.stay else 0.2):
                if self.goal[2] == "home":
                    return [self.stop("整层跑完了")]
                if self.stay:
                    return [self.stop("到了")]
                self.give_up_goal()         # seen from here; what is still open there cannot be solved
                self.plan_t = -9.0
                self.keep, self.waits = KEEP, min(self.waits, 1)
            elif t - self.goal_t > 60:   # one goal must not take for ever
                self.give_up_goal()
                self.plan_t = -9.0
        if t - self.plan_t > 2.0 or not self.path:
            self.plan_t = t
            if not self.plan(t):
                if self.to_line(x, y) < (KEEP_LINE + 1) * G:      # it stands where it would never drive
                    return [self.stop(TOO_CLOSE)]
                return [self.stop("那里开不过去" if self.stay else "找不到能走的路，自动探索已停")]
            if not self.path:
                return [stand]

        # look ahead on the path as far as the way is clear
        me = self.cell(x, y)
        d = [(r - me[0]) ** 2 + (c - me[1]) ** 2 for r, c in self.path]
        i = int(np.argmin(d))
        j = min(i + 2, len(self.path) - 1)
        for k in range(j, min(i + 14, len(self.path))):
            if self._clear_line(me, self.path[k]):
                j = k
        tx, ty = self.xy(*self.path[j])
        want = math.atan2(ty - y, tx - x)
        return [f"nav {heading + math.degrees(wrap(want - face)):.1f} 1 {self.speed}"]

    def state(self):
        path = [[round(v, 2) for v in self.xy(r, c)] for r, c in self.path[::3] + self.path[-1:]] if self.on else []
        return {"on": self.on, "msg": self.msg, "path": path, "stay": self.stay}
