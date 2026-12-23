"""Builds a room map from the car's LiDAR while it drives (numpy only).

Every LiDAR turn is (1) straightened with the turn rate, because the car moves
while the LiDAR spins once, (2) fitted onto the map drawn so far, starting from
where the gyro and the last speed say the car is, and (3) drawn into the map:
cells where a ray ends become "wall", cells it passed through become "free".

Frame: x right, y up, meters, angles counter-clockwise in radians. LD19 angles
run clockwise from its 0 mark, so a point is (d sin a, d cos a).
"""
import math

import numpy as np

CELL = 0.04          # m per map cell
SIZE = 1000          # cells per side: 40 x 40 m
HIT, MISS = 0.9, 0.35    # how much one ray adds to "wall" / to "free"
LO, HI = -3.0, 6.0       # limits, so the map can still change its mind
MAX_R = 7.0          # m, rays longer than this are not drawn
MIN_R = 0.18         # m, closer is the car itself


def rot(h):
    c, s = math.cos(h), math.sin(h)
    return np.array([[c, -s], [s, c]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Slam:
    def __init__(self):
        self.reset()

    def reset(self):
        self.log = np.zeros((SIZE, SIZE), np.float32)   # [row = y, col = x]
        self.field = None         # smoothed walls, what scans are fitted to
        self.base = None          # saved map: where it knows a place, scans are fitted to it only,
                                  # so a slip cannot redraw the map and then agree with itself
        self.pose = np.zeros(3)   # x, y, heading of the LiDAR
        self.vel = np.zeros(2)    # m/s, map frame
        self.t = None
        self.gyro = None
        self.key = None           # pose of the last scan drawn into the map
        self.key_t = 0
        self.turns = 0
        self.score = 1.0          # share of the scan that lies on known walls
        self.lost = 0             # turns in a row that did not fit
        self.eager = False        # draw every turn even when standing
        self.allowed = None       # cells where the car can be at all (not beyond the stairs)
        self.full = 0.0           # points in a normal turn
        self.version = 0          # goes up when the map picture changes

    # ---- map -> smooth field -------------------------------------------------
    def _refresh(self, box=None):
        """Walls blurred by ~1 cell: gives the fit a slope to follow."""
        if self.field is None:
            self.field = np.zeros_like(self.log)
            box = None
        r0, r1, c0, c1 = box or (0, SIZE, 0, SIZE)
        # work on a wider window than is written back: its rim is blurred wrongly
        a, b, c, d = max(0, r0 - 10), min(SIZE, r1 + 10), max(0, c0 - 10), min(SIZE, c1 + 10)
        w = self.log[a:b, c:d]
        if self.base is not None:
            z = self.base[a:b, c:d]
            w = np.where(np.abs(z) > 0.3, z, w)
        w = np.clip(w, 0, 2.0) / 2.0
        for _ in range(2):
            w = 0.5 * w + 0.25 * np.roll(w, 1, 0) + 0.25 * np.roll(w, -1, 0)
            w = 0.5 * w + 0.25 * np.roll(w, 1, 1) + 0.25 * np.roll(w, -1, 1)
        self.field[a + 3:b - 3, c + 3:d - 3] = np.minimum(w * 2.2, 1.0)[3:-3, 3:-3]

    def _sample(self, p):
        """Field value and slope (per m) at points p, bilinear."""
        g = p / CELL + SIZE / 2 - 0.5
        i = np.floor(g).astype(int)
        ok = (i[:, 0] >= 0) & (i[:, 1] >= 0) & (i[:, 0] < SIZE - 1) & (i[:, 1] < SIZE - 1)
        i = np.where(ok[:, None], i, 0)
        f = g - i
        x, y, fx, fy = i[:, 0], i[:, 1], f[:, 0], f[:, 1]
        F = self.field
        a, b, c, d = F[y, x], F[y, x + 1], F[y + 1, x], F[y + 1, x + 1]
        v = (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy
        dx = ((b - a) * (1 - fy) + (d - c) * fy) / CELL
        dy = ((c - a) * (1 - fx) + (d - b) * fx) / CELL
        return np.where(ok, v, 0), np.where(ok, dx, 0), np.where(ok, dy, 0)

    def _value(self, pose, p):
        return float(self._sample(p @ rot(pose[2]).T + pose[:2])[0].mean())

    def _fit(self, pose, p, steps=12):
        """Gauss-Newton: slide and turn the scan until its points sit on walls."""
        pose = pose.copy()
        for _ in range(steps):
            q = p @ rot(pose[2]).T
            v, dx, dy = self._sample(q + pose[:2])
            J = np.stack([dx, dy, -q[:, 1] * dx + q[:, 0] * dy], 1)
            H = J.T @ J + np.diag([1.0, 1.0, 1.0])
            step = np.linalg.solve(H, J.T @ (1 - v))
            step[:2] = np.clip(step[:2], -0.08, 0.08)
            step[2] = np.clip(step[2], -0.06, 0.06)
            pose += step
            if abs(step[0]) + abs(step[1]) < 0.0008 and abs(step[2]) < 0.0003:
                break
        return pose, self._value(pose, p)

    def _search(self, guess, p, reach, turn):
        """The fit slipped (WiFi gap, bump): try places around, then fit the best."""
        q = p[:: max(1, len(p) // 90)]
        grid = 0.08 if reach <= 0.4 else 0.12
        best = []
        for a in np.arange(-turn, turn + 1e-6, 0.07):
            r = q @ rot(guess[2] + a).T
            for x in np.arange(-reach, reach + 1e-6, grid):
                for y in np.arange(-reach, reach + 1e-6, grid):
                    v = self._sample(r + guess[:2] + (x, y))[0].mean()
                    best.append((v, x, y, a))
        best.sort(reverse=True)
        out = (guess, self._value(guess, p))
        for v, x, y, a in best[:6]:
            c = self._fit(guess + (x, y, a), p)
            if c[1] > out[1]:
                out = c
        return out

    # ---- find the place on a saved map -----------------------------------------
    def use_map(self, log):
        self.reset()
        self.log = log.astype(np.float32).copy()
        self.base = self.log.copy()
        self._refresh()
        self.version = 1

    def locate(self, ang_deg, dist):
        """Where on the map could this turn have been taken? Nothing known before.
        -> (pose, quality, quality of the best different place). Car standing still."""
        p, d = self.points(ang_deg, dist, 0.0, (0, 0))
        k = d < 8
        p, d = p[k], d[k]
        if len(p) < 80:
            return None, 0.0, 0.0
        # the saved map where it knows the place: a run that went astray has drawn nonsense into the other
        known = self.log if self.base is None else np.where(np.abs(self.base) > 0.3, self.base, self.log)
        wall = known > 0.8
        fat = wall.copy()                      # walls 3 cells wider: forgiving first look
        for _ in range(3):
            o = fat.copy()
            o[1:] |= fat[:-1]
            o[:-1] |= fat[1:]
            o[:, 1:] |= fat[:, :-1]
            o[:, :-1] |= fat[:, 1:]
            fat = o
        step = 4                               # try the free floor every 16 cm, every 5 degrees
        free = known[::step, ::step] < -0.5
        if self.allowed is not None:
            free &= self.allowed[::step, ::step]
        r, c = np.where(free)
        at = (np.stack([c, r], 1) * step + 0.5 - SIZE / 2) * CELL
        q = p[:: max(1, len(p) // 60)]
        flat = fat.reshape(-1)
        tops = []
        for a in np.arange(0, 2 * math.pi, math.radians(5)):
            w = q @ rot(a).T
            cx = np.floor((at[:, :1] + w[None, :, 0]) / CELL).astype(np.int32) + SIZE // 2
            cy = np.floor((at[:, 1:] + w[None, :, 1]) / CELL).astype(np.int32) + SIZE // 2
            np.clip(cx, 0, SIZE - 1, cx)
            np.clip(cy, 0, SIZE - 1, cy)
            v = flat[cy * SIZE + cx].mean(1)
            for i in np.argsort(v)[-6:]:
                tops.append((float(v[i]), at[i, 0], at[i, 1], a))
        tops.sort(reverse=True)
        fit = p[:: max(1, len(p) // 220)]
        fd = d[:: max(1, len(p) // 220)]
        found = []
        for v, x, y, a in tops[:60]:
            pose, score = self._fit(np.array([x, y, a]), fit, 20)
            if self.allowed is not None:
                cc = np.clip((pose[:2] / CELL + SIZE / 2).astype(int), 0, SIZE - 1)
                if not self.allowed[cc[1], cc[0]]:
                    continue
            if any(np.hypot(*(pose[:2] - f[1][:2])) < 0.2 and abs(wrap(pose[2] - f[1][2])) < 0.15 for f in found):
                continue
            # light does not go through walls: rays that would, count against it
            w = fit @ rot(pose[2]).T
            t = np.linspace(0.1, 0.9, 12)[None, :] * np.maximum(1 - 0.25 / np.maximum(fd, 0.3), 0)[:, None]
            cx = np.clip(np.floor((pose[0] + w[:, :1] * t) / CELL).astype(int) + SIZE // 2, 0, SIZE - 1)
            cy = np.clip(np.floor((pose[1] + w[:, 1:] * t) / CELL).astype(int) + SIZE // 2, 0, SIZE - 1)
            found.append((score - 0.8 * float(wall[cy, cx].any(1).mean()), pose))
        if not found:
            return None, 0.0, 0.0
        found.sort(key=lambda f: -f[0])
        return found[0][1], found[0][0], found[1][0] if len(found) > 1 else 0.0

    # ---- one LiDAR turn ------------------------------------------------------
    def points(self, ang_deg, dist, rate, speed_xy, spin=0.1):
        """Polar -> x/y in the frame of the end of the turn."""
        n = len(dist)
        k = (dist > MIN_R) & (dist < 11)
        fr = (np.arange(n) / max(n, 1) - 1)[k] * spin   # s before the end
        a, d = np.radians(ang_deg[k]), dist[k]
        x, y = d * np.sin(a), d * np.cos(a)
        c, s = np.cos(rate * fr), np.sin(rate * fr)
        return np.stack([c * x - s * y + speed_xy[0] * fr, s * x + c * y + speed_xy[1] * fr], 1), d

    def update(self, t, ang_deg, dist, gyro=None, spin=0.1):
        """gyro = heading in radians (any zero) or None. Returns True if it fitted."""
        dt = 0.1 if self.t is None else t - self.t
        dg = None if gyro is None or self.gyro is None else gyro - self.gyro
        rate = dg / dt if dg is not None and 0.03 < dt < 0.4 else 0.0
        if abs(rate) > 8:            # gyro restarted
            dg, rate = None, 0.0
        body = rot(-self.pose[2]) @ self.vel
        self.t, self.gyro = t, gyro
        # a cut-short turn (LiDAR just restarted): only follow the gyro
        if len(dist) < 0.6 * self.full:
            self.full *= 0.98
            self.pose[2] += dg or 0.0
            self.vel[:] = 0
            self.lost = max(self.lost, 1)
            return False
        self.full = 0.9 * self.full + 0.1 * len(dist)
        p, d = self.points(ang_deg, dist, rate, body, spin)
        if len(p) < 40:
            self.pose[2] += dg or 0.0
            return False
        self.turns += 1
        if self.turns == 1:
            self._draw(p, d)
            return True
        near = p[d < 9]
        fit = near[:: max(1, len(near) // 220)]
        guess = self.pose.copy()
        guess[:2] += self.vel * min(dt, 0.25)
        guess[2] += dg if dg is not None else 0.0
        pose, score = self._fit(guess, fit)
        far = np.hypot(*(pose[:2] - guess[:2])) > 0.25 or abs(wrap(pose[2] - guess[2])) > 0.2
        gap = dt > 0.5 or self.lost > 0     # it moved unseen: look further, trust less
        if (score < 0.42 or far or gap) and (self.lost < 12 or self.lost % 4 == 0):
            reach = min(0.4 + 0.08 * self.lost, 1.0) if gap else 0.24
            turn = 0.28 if gap or dg is None else 0.14
            if self.lost >= 12 and self.lost % 12 == 0:
                reach, turn = 0.4, math.pi     # lost for a second: look all the way round
            p2, s2 = self._search(guess, fit, reach, turn)
            if far or s2 > score:
                pose, score = p2, s2
        self.score = score
        ok = score > (0.55 if gap else 0.36) or self.turns < 15
        if not ok:
            self.lost += 1
            self.pose[2] = guess[2]     # keep the gyro, do not move, do not draw
            self.vel[:] = 0
            return False
        if 0.03 < dt < 0.4:
            self.vel = 0.5 * self.vel + 0.5 * (pose[:2] - self.pose[:2]) / dt
            sp = np.hypot(*self.vel)
            if sp > 1.0:
                self.vel /= sp
        else:
            self.vel[:] = 0
        self.lost = 0
        self.pose = pose
        moved = np.hypot(*(pose[:2] - self.key[:2])) > 0.05 or abs(wrap(pose[2] - self.key[2])) > 0.05
        # fast spins smear, so they are only used to follow the car
        if abs(rate) < 1.2 and (moved or t - self.key_t > (0.08 if self.eager else 1.0) or self.turns < 15):
            self._draw(p, d)
        return True

    def _draw(self, p, d):
        w = p @ rot(self.pose[2]).T + self.pose[:2]
        o = self.pose[:2]
        k = d < MAX_R
        w, d = w[k], d[k]
        n = max(2, int(math.ceil(MAX_R / CELL)))
        # free cells: walk every ray in one-cell steps, stop two cells before the end
        s = (np.arange(n) * CELL)[None, :]
        on = s < (d[:, None] - 2 * CELL)
        u = (w - o) / np.maximum(d, 1e-6)[:, None]
        x = (o[0] + u[:, :1] * s)[on]
        y = (o[1] + u[:, 1:] * s)[on]
        free = self._cells(x, y)
        hit = self._cells(w[:, 0], w[:, 1])
        L = self.log.reshape(-1)
        L[np.setdiff1d(free, hit, assume_unique=True)] -= MISS
        L[hit] += HIT
        every = np.concatenate([free, hit])
        if len(every):
            L[every] = np.clip(L[every], LO, HI)
            r, c = every // SIZE, every % SIZE
            self._refresh((r.min(), r.max() + 1, c.min(), c.max() + 1))
        self.key, self.key_t = self.pose.copy(), self.t or 0
        self.version += 1

    @staticmethod
    def _cells(x, y):
        c = np.floor(x / CELL).astype(int) + SIZE // 2
        r = np.floor(y / CELL).astype(int) + SIZE // 2
        k = (c >= 0) & (r >= 0) & (c < SIZE) & (r < SIZE)
        return np.unique(r[k] * SIZE + c[k])

    # ---- for the page --------------------------------------------------------
    def bounds(self, pad=12):
        """Used part of the map: rows/cols r0, r1, c0, c1."""
        k = np.abs(self.log) > 0.3
        r, c = np.where(k.any(1))[0], np.where(k.any(0))[0]
        if not len(r):
            m = SIZE // 2
            return m - 50, m + 50, m - 50, m + 50
        return (max(0, r[0] - pad), min(SIZE, r[-1] + pad), max(0, c[0] - pad), min(SIZE, c[-1] + pad))
