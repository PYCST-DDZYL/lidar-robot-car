"""No car at hand? This one drives through a made-up flat, on the PC only.

    demo.bat        or        python live_map.py --demo --open

Everything else is the real program: it gets LiDAR turns like the real ones
(450 rays, 8 mm noise, some missing, bent because the car moves meanwhile),
draws the map from them and tells the car where to go. Walls and furniture
below are only known to the simulated LiDAR.
"""
import math
import struct
import threading
import time

import numpy as np

from slam import wrap

RAYS = 450                   # per LiDAR turn
FAR = 11.5                   # m the LiDAR can see
BODY = 0.093                 # m, half the car's width; its nose reaches 3 cm further
START = (3.6, 2.6, math.pi)  # x, y, which way it points


# ---------- the flat, 12 x 6.4 m ------------------------------------------------
def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def ring(x, y, r, n=8, a=0.0):
    return [(x + r * math.cos(a + 2 * math.pi * i / n), y + r * math.sin(a + 2 * math.pi * i / n)) for i in range(n)]


def legs(x0, y0, x1, y1, s=0.025):
    return [box(x - s, y - s, x + s, y + s) for x in (x0, x1) for y in (y0, y1)]


FLAT = [
    box(0, 0, 12, 6.4),
    # walls between the rooms
    box(5.2, 0, 5.3, 2.65), box(5.2, 3.65, 5.3, 6.4),                                      # living room | hall
    box(5.3, 2.55, 5.8, 2.65), box(6.8, 2.55, 7.5, 2.65), box(8.55, 2.55, 12, 2.65),      # hall | bathroom, study
    box(5.3, 3.65, 7.2, 3.75), box(8.25, 3.65, 8.7, 3.75),                                # hall | small bedroom
    box(8.7, 3.6, 8.8, 6.4), box(7.2, 0, 7.3, 2.55),
    # living room and kitchen
    box(0, 0.8, 0.9, 2.9), box(1.5, 0, 3.3, 0.35), *legs(1.6, 1.45, 2.4, 2.3),             # sofa, TV, low table
    [(4.2, 0.45), (4.9, 0.25), (5.1, 0.95), (4.4, 1.15)],                                   # armchair
    box(0, 5.8, 3.5, 6.4), box(3.5, 5.7, 4.2, 6.4), box(1.2, 4.15, 3.0, 4.8),              # kitchen, fridge, island
    ring(1.5, 3.85, 0.03), ring(2.1, 3.85, 0.03), ring(2.7, 3.85, 0.03), ring(4.85, 6.05, 0.17),   # stools, plant
    # small bedroom, bathroom
    box(5.3, 4.55, 7.15, 5.95), box(5.3, 6.0, 5.7, 6.4), box(7.7, 5.85, 8.7, 6.4),
    box(5.3, 0, 7.2, 0.7), box(5.3, 1.15, 5.9, 1.55), box(6.8, 1.2, 7.2, 1.75),
    # study: shelf, desk, office chair
    box(7.3, 0, 8.9, 0.3), *legs(9.7, 0.06, 11.4, 0.7), *[ring(10.5 + 0.27 * math.cos(a), 1.15 + 0.27 * math.sin(a), 0.03, 6)
                                                        for a in np.arange(5) * 2 * math.pi / 5 + 0.3],
    # large bedroom
    box(10.0, 4.5, 12, 6.0), box(8.8, 5.85, 9.8, 6.4), ring(11.55, 3.15, 0.2, 12),
]
_a = np.array([p for q in FLAT for p in q])
_b = np.array([p for q in FLAT for p in q[1:] + q[:1]])
_e = _b - _a


def look(x, y, way):
    """Distance to the nearest thing in each direction."""
    dx, dy = np.cos(way)[:, None], np.sin(way)[:, None]
    ax, ay, ex, ey = _a[:, 0] - x, _a[:, 1] - y, _e[:, 0], _e[:, 1]
    with np.errstate(divide="ignore", invalid="ignore"):
        k = 1 / (dx * ey - dy * ex)
        d = (ax * ey - ay * ex) * k
        u = (ax * dy - ay * dx) * k
    return np.where((d > 0.02) & (u >= 0) & (u <= 1), d, np.inf).min(1)


def room(x, y):
    """Distance from a place to the nearest thing."""
    u = np.clip(((x - _a[:, 0]) * _e[:, 0] + (y - _a[:, 1]) * _e[:, 1]) / (_e ** 2).sum(1), 0, 1)
    return float(np.hypot(x - _a[:, 0] - u * _e[:, 0], y - _a[:, 1] - u * _e[:, 1]).min())


# ---------- the car ---------------------------------------------------------------
class DemoCar:
    """Understands the orders of the real car and sends the same two messages per LiDAR turn."""

    def __init__(self, seed=3):
        self.rnd = np.random.default_rng(seed)
        self.lock = threading.Lock()
        self.x, self.y, self.way = START
        self.v = self.w = 0.0          # m/s, rad/s
        self.zero = 40.0               # the gyro counts from wherever it was switched on
        self.t, self.seq = 0.0, 0
        self.nav, self.mode, self.order, self.speed, self.heard = False, "s", (0.0, 0), 200, -9.0
        self.front, self.spin = 9.0, False
        self.meters = self.touched = 0.0

    def heading(self):
        return math.degrees(self.way) + self.zero + 0.02 * self.t      # drifts a little

    def send(self, text):
        w = text.split()
        with self.lock:
            if w[0] == "nav" and w[1] in ("on", "off"):
                self.nav, self.mode = w[1] == "on", "s"
            elif w[0] == "nav" and self.nav:
                self.mode, self.order, self.speed, self.heard = "n", (float(w[1]), int(w[2])), int(w[3]), self.t
            elif w[0] == "cmd":
                self.nav, self.mode, self.speed, self.heard = False, w[1], int(w[2]) or 200, self.t

    def _want(self):
        """Speed and turn rate for the order it has."""
        m, top = self.mode, 0.26 + (min(self.speed, 255) - 120) * 0.0018
        if m == "s" or self.t - self.heard > 0.4:       # nobody says anything: stop
            self.mode, self.spin = "s", False
            return 0.0, 0.0
        if m == "n":                                    # as in hold.h: turn on the spot first, then drive
            err, go = wrap(math.radians(self.order[0] - self.heading())), self.order[1]
            self.spin = abs(err) > math.radians(5 if self.spin else 30 if go else 8)
            if self.spin or go == 0:
                return 0.0, math.copysign(2.4, err) if self.spin else 0.0
            w = max(-2.4, min(2.4, 6 * err))
            v = go * top * (1 - 0.5 * abs(w) / 2.4)     # it steers by slowing one wheel down
        else:
            v = top if m in "fqe" else -top if m in "bzc" else 0.0
            w = {"l": 2.0, "r": -2.0, "q": 1.0, "e": -1.0, "z": -1.0, "c": 1.0}.get(m, 0.0)
            self.spin = False
        return (0.0 if v > 0 and self.front < 0.30 else v), w

    @staticmethod
    def _free(x, y, way):
        return min(room(x, y), room(x + 0.03 * math.cos(way), y + 0.03 * math.sin(way)))

    def turn(self):
        """One LiDAR turn, 0.1 s -> (LiDAR message, status)."""
        angle = np.arange(RAYS) * 360 / RAYS            # clockwise, 0 points to the car's right
        dist = np.empty(RAYS)
        part = RAYS // 10
        for i in range(10):
            with self.lock:
                v, w = self._want()
            self.v += (v - self.v) * 0.01 / 0.15        # motors need time
            self.w += (w - self.w) * 0.01 / 0.10
            x, y = self.x + self.v * math.cos(self.way) * 0.01, self.y + self.v * math.sin(self.way) * 0.01
            way = wrap(self.way + self.w * 0.01)
            if self._free(x, y, way) > min(BODY, self._free(self.x, self.y, self.way)):
                self.meters += math.hypot(x - self.x, y - self.y)
                self.x, self.y, self.way = x, y, way
            else:
                self.v, self.touched = 0.0, self.touched + 0.01
            self.t += 0.01
            k = slice(i * part, (i + 1) * part)
            dist[k] = look(self.x, self.y, self.way - math.pi / 2 - np.radians(angle[k]))
        dist += self.rnd.normal(0, 0.008, RAYS)
        dist[(dist > FAR) | (self.rnd.random(RAYS) < 0.02)] = 0
        side = np.radians(angle - 270)
        ahead = dist * np.cos(side)
        k = (dist > 0.12) & (ahead > 0.05) & (np.abs(dist * np.sin(side)) < 0.13)
        self.front = float(np.sort(ahead[k])[1]) if k.sum() > 1 else 9.0
        self.seq = (self.seq + 1) & 0xFFFF
        points = np.zeros(RAYS, [("angle", "<u2"), ("dist", "<u2"), ("intensity", "u1")])
        points["angle"], points["dist"] = angle * 100, dist * 1000
        return (b"LD\x01\0" + struct.pack("<HHH", self.seq, 3600, RAYS) + points.tobytes(),
                {"t": "st", "up": int(self.t), "heading": round(self.heading(), 2), "gyro": 1, "cmd": self.mode, "nav": int(self.nav),
                 "spin": int(self.spin), "front": round(self.front, 2), "pull": 0, "err": 0, "hold": 1, "tracking": 0, "rst": "power-on"})


def run(eng, speed):
    """Instead of a car on the WiFi. Waits while nobody looks; starts driving by itself, also after a reset."""
    car, began, due = DemoCar(), time.time(), time.monotonic()
    eng.now = lambda: began + car.t                     # the flat has its own, faster clock
    eng.sock, eng.link, run_no, off = car, "已连上", eng.id, False
    while True:
        if eng.id != run_no:
            began, car, run_no, off = eng.now(), DemoCar(), eng.id, False
            eng.sock = car
        while eng.now() - eng.page_t > 2 + speed:
            time.sleep(0.05)
            due = time.monotonic()
        scan, status = car.turn()
        due = max(due + 0.1 / speed, time.monotonic() - 0.2)
        time.sleep(max(0.0, due - time.monotonic()))
        with eng.lock:
            if eng.id != run_no:
                continue                                # cleared meanwhile: this turn belongs to the old map
            eng.on_scan(scan, eng.now())
            orders = eng.on_status(status, eng.now()) or []
        for m in orders:
            car.send(m)
        while eng.outbox:
            car.send(eng.outbox.pop(0))
        eng.marks.clear()
        if not off and car.seq > 10:
            off = True
            eng.auto(True, 200, eng.now())
