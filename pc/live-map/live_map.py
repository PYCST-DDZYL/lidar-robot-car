"""Live room map: drive the car and watch the map grow, on the phone or the PC.

    python live_map.py                        find the car on this network
    python live_map.py --host 192.168.1.50    or say where it is
    python live_map.py --replay recordings/x  play a recording again (--speed 5)
    python live_map.py --demo                 no car: a simulated one in a made-up flat

Then open the printed address on any device in the same WiFi. Everything stays
on this PC: maps and recordings are never uploaded, and only addresses of the
home network are answered. The drive buttons go through this program too: the
car then has one connection to serve, however many phones are looking.
"""
import argparse
import base64
import concurrent.futures
import io
import ipaddress
import json
import math
import os
import socket
import struct
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from PIL import Image

from explore import G, N, Explorer, clusters, line_dist
from slam import CELL, SIZE, Slam, rot, wrap

HERE = os.path.dirname(os.path.abspath(__file__))
POINT = np.dtype([("angle", "<u2"), ("dist", "<u2"), ("intensity", "u1")])
CAR_PORT = 81


# ---------- the car's WebSocket ----------------------------------------------
class CarSocket:
    """Just enough WebSocket to read the car's messages."""

    def __init__(self, host, timeout=3):
        self.s = socket.create_connection((host, CAR_PORT), timeout=timeout)
        self.tx = threading.Lock()
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f"GET / HTTP/1.1\r\nHost: {host}:{CAR_PORT}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                        f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        self.buf = b""
        while b"\r\n\r\n" not in self.buf:
            self._more()
        head, self.buf = self.buf.split(b"\r\n\r\n", 1)
        if b" 101 " not in head.split(b"\r\n")[0]:
            raise ConnectionError("not a WebSocket")

    def _more(self):
        d = self.s.recv(65536)
        if not d:
            raise ConnectionError("closed")
        self.buf += d

    def read(self):
        """-> (is_text, payload)"""
        while True:
            while len(self.buf) < 2:
                self._more()
            n, off = self.buf[1] & 127, 2
            if n == 126:
                while len(self.buf) < 4:
                    self._more()
                n, off = int.from_bytes(self.buf[2:4], "big"), 4
            elif n == 127:
                raise ConnectionError("message too big")
            while len(self.buf) < off + n:
                self._more()
            op, data, self.buf = self.buf[0] & 15, self.buf[off:off + n], self.buf[off + n:]
            if op in (1, 2):
                return op == 1, data
            if op == 8:
                raise ConnectionError("closed")

    def send(self, text):
        b, k = text.encode(), os.urandom(4)
        with self.tx:
            self.s.sendall(bytes([0x81, 0x80 | len(b)]) + k + bytes(c ^ k[i % 4] for i, c in enumerate(b)))

    def close(self):
        self.s.close()


def is_car(host, timeout=0.6):
    try:
        s = CarSocket(host, timeout)
        try:
            for _ in range(4):
                text, data = s.read()
                if (text and b'"t":"st"' in data) or data[:2] == b"LD":
                    return True
        finally:
            s.close()
    except (OSError, ValueError):
        pass
    return False


def my_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.168.4.1", 9))  # sends nothing, only picks the network card
        ip = s.getsockname()[0]
        s.connect(("10.255.255.255", 9))
        return s.getsockname()[0] or ip
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def find_car(last=None, search=False):
    """Last address, the names it uses, then every address of this network - but only
    on the network the car was last seen in (or with --search), never on a foreign one."""
    for h in [last, "lidarcar.local", "192.168.4.1"]:
        if h and is_car(h, 1.5):
            return h
    ip = my_ip()
    if not ipaddress.ip_address(ip).is_private or ip.startswith("127."):
        return None
    net = ipaddress.ip_network(ip + "/24", strict=False)
    if not search and not (last and last.count(".") == 3 and ipaddress.ip_address(last) in net):
        return None
    hosts = [str(h) for h in net.hosts() if str(h) != ip]

    def open_port(h):
        try:
            socket.create_connection((h, CAR_PORT), timeout=0.5).close()
            return h
        except OSError:
            return None

    with concurrent.futures.ThreadPoolExecutor(64) as ex:
        found = [h for h in ex.map(open_port, hosts) if h]
    return next((h for h in found if is_car(h, 1.5)), None)


def level(log):
    """Angle that makes the walls run straight up and across."""
    r, c = np.where(log > 0.8)
    if len(r) < 50:
        return 0.0
    best = (0, 0.0)
    for a in np.radians(np.arange(-45, 45, 1.0)):
        x, y = c * math.cos(a) - r * math.sin(a), c * math.sin(a) + r * math.cos(a)
        v = sum((np.bincount((q - q.min()).astype(int)).astype(float) ** 2).sum() for q in (x, y))
        best = max(best, (v, float(a)))
    return best[1]


def this_side(log, lines):
    """Floor the car can be on: the largest connected piece, with the stairs lines closed."""
    free = log.reshape(N, 2, N, 2).max((1, 3)) < -0.3
    for q in lines:
        for r in range(int((min(q[1], q[3]) - 0.3) / G + N / 2), int((max(q[1], q[3]) + 0.3) / G + N / 2) + 1):
            for c in range(int((min(q[0], q[2]) - 0.3) / G + N / 2), int((max(q[0], q[2]) + 0.3) / G + N / 2) + 1):
                if line_dist(q, (c + 0.5 - N / 2) * G, (r + 0.5 - N / 2) * G) < 0.12:
                    free[r, c] = False
    r, c = max(clusters(free), key=lambda p: len(p[0]))
    out = np.zeros((N, N), bool)
    out[r, c] = True
    return out.repeat(2, 0).repeat(2, 1)


# ---------- map + trail --------------------------------------------------------
class Engine:
    TURN, OK, PULL = 0, 1, 2

    def __init__(self, front_deg, home=None):
        self.lock = threading.RLock()
        self.now = time.time  # the demo has a clock of its own
        self.demo = False
        self.slam = Slam()
        self.front = math.radians(front_deg)   # car front, counter-clockwise from the LiDAR's 0 mark
        self.host = None
        self.link = "找车中"
        self.st = {}
        self.pending = None
        self.car_t = None
        self.seq = None
        self.pc_t = 0
        self.last_scan = 0
        self.restarts = 0
        self.dots = []
        self.id = 0
        self.png = (None, None)
        self.home = home      # file with the saved floor and its stairs lines
        self.lines = []       # [x1, y1, x2, y2]: stairs, never crossed (on the map being drawn)
        self.guard = None     # mapping from nothing: the saved floor, kept only to watch the stairs
        self.guard_lines = []
        self.marks = []       # events for the recording
        self.clock = [0.0, None]    # seconds driven alone, running since
        self.placed = True    # False: on a saved map, but it does not know where yet
        self.ex = Explorer(self.slam, self.front, self.lines)
        self.outbox = []      # messages for the car
        self.sock = None      # the one connection to the car; the pages have none of their own
        self.seen_t = 0       # when the car was last heard
        self.page_t = 0       # when a page last asked: nobody watching = no driving alone
        self.reset()

    def reset(self):
        with self.lock:
            self.slam.reset()
            self.guard = None
            self.clock = [0.0, None]
            if self.ex.on:
                self.outbox.append(self.ex.stop("地图清空了，自动探索已停"))
            self.ex.slam, self.ex.lines = self.slam, self.lines
            self.ex.clear()
            self.agree, self.try_t = [], 0
            self.parked = None      # where it stopped: moved from there without driving = carried
            self.placed = True
            self.lines.clear()
            if self.home and os.path.exists(self.home):
                with np.load(self.home) as f:
                    self.slam.use_map(f["log"])
                    self.lines += f["lines"].tolist()
                self.slam.allowed = this_side(self.slam.log, self.lines) if self.lines else None
                self.placed = False
            self.trail = []     # [x, y, state]
            self.meters = 0.0
            self.started = None
            self.id += 1        # pages throw their old trail away

    # ---- map from nothing, saved floor only guards the stairs --------------------
    def fresh(self, now):
        with self.lock:
            if self.guard is None:
                if not self.placed or self.slam.base is None:
                    return False
                self.guard, self.guard_lines = self.slam, [list(q) for q in self.lines]
            self.slam = Slam()
            self.slam.pose = np.array([0.0, 0.0, wrap(self.guard.pose[2] + level(self.guard.base))])
            self.ex.slam, self.ex.lines = self.slam, self.lines
            self.ex.clear()
            self._relate()
            self.trail, self.meters, self.started = [], 0.0, None
            self.clock = [0.0, None]
            self.id += 1
            self.marks.append({"t": "mark", "what": "fresh", "pc_t": now, "guard": [float(v) for v in self.guard.pose]})
            return True

    def _relate(self):
        """Where the saved floor lies under the new map: moves the stairs lines there."""
        g, s = self.guard.pose, self.slam.pose
        a = s[2] - g[2]
        self.rel = (a, s[:2] - rot(a) @ g[:2])
        q = np.array(self.guard_lines, float).reshape(-1, 2) @ rot(a).T + self.rel[1]
        self.lines[:] = q.reshape(-1, 4).tolist()

    def on_scan(self, data, now):
        if len(data) < 10 or data[:2] != b"LD":
            return
        speed, n = struct.unpack_from("<HH", data, 6)
        if len(data) != 10 + 5 * n:
            return
        self.pending = (struct.unpack_from("<H", data, 4)[0], speed / 360 or 10.0,
                        np.frombuffer(data, POINT, n, 10), now)
        self.last_scan = now

    def on_status(self, j, now):
        """The car sends one status right after every LiDAR turn: they belong together.
        Returns what the explorer wants to tell the car."""
        with self.lock:
            if self.st and j["up"] < self.st.get("up", 0):
                self.slam.gyro = None       # restarted: its heading starts from 0 again
                if self.guard:
                    self.guard.gyro = None
                self.seq = None
                self.restarts += j.get("rst") == "brownout"   # not when the battery was changed
                if self.ex.on:
                    if j.get("rst") == "brownout":
                        self.ex.armed, self.ex.first = False, now    # carry on by itself
                    else:
                        self.ex.stop("车断过电，认好位置后再按一次「自动跑」")
                        self._clock(False, now)
                if j.get("rst") != "brownout" and (self.guard or self.slam).base is not None:
                    self.placed, self.agree = False, []      # it may have been carried: look again
            self.st = j
            if self.pending is None:
                return []
            seq, hz, p, t = self.pending
            self.pending = None
            hz = min(max(hz, 5.0), 15.0)
            ds = None if self.seq is None else (seq - self.seq) & 0xFFFF
            real = t - self.pc_t
            if self.car_t is None:
                self.car_t = t
            elif ds and ds < 100 and real < ds / hz + 0.4:
                self.car_t += ds / hz       # by turn number: WiFi delays do not matter
            else:
                self.car_t += max(real, 0.6)
            self.seq, self.pc_t = seq, t
            gyro = math.radians(j["heading"]) if j.get("gyro") else None
            if not self.placed:
                self._find_place(t, j, p, gyro)
                return []
            ok = self.slam.update(self.car_t, p["angle"] / 100.0, p["dist"] / 1000.0, gyro, 1 / hz)
            watch = self.slam
            if self.guard:
                watch = self.guard
                watch.update(self.car_t, p["angle"] / 100.0, p["dist"] / 1000.0, gyro, 1 / hz)
                if ok and watch.lost == 0 and watch.score > 0.5:
                    self._relate()
            self.ex.sure = watch.lost == 0 and watch.score > 0.5
            if j["cmd"] != "s" or self.parked is None:
                self.parked = (now, watch.pose[:2].copy())
            elif now - self.parked[0] < 1.0:
                self.parked = (self.parked[0], watch.pose[:2].copy())
            elif watch.base is not None and math.hypot(*(watch.pose[:2] - self.parked[1])) > 0.3:
                self.placed, self.agree, self.parked = False, [], None    # carried: look again
                return []
            if self.started is None:
                self.started = t
            x, y, h = self.slam.pose
            if ok:
                straight = j["cmd"] in "fb" or (j["cmd"] == "n" and not j.get("spin"))
                state = self.PULL if straight and j["cmd"] != "n" and j.get("pull") and abs(j.get("err", 0)) > 6 else self.OK if straight else self.TURN
                if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.025:
                    if self.trail:
                        step = math.hypot(x - self.trail[-1][0], y - self.trail[-1][1])
                        self.meters += step if step < 1 else 0
                    self.trail.append([round(x, 3), round(y, 3), state])
            d = p["dist"] / 1000.0
            k = (d > 0.18) & (d < 11)
            a = np.radians(p["angle"][k] / 100.0)
            q = np.stack([d[k] * np.sin(a), d[k] * np.cos(a)], 1)[::2] @ rot(h).T + (x, y)
            self.dots = np.round(q, 2).reshape(-1).tolist()
            out = self.ex.tick(now, j, ok if self.ex.slam is self.slam else watch.lost == 0)
            if not self.ex.on:
                self._clock(False, now)
            return out

    def _clock(self, on, now):
        t, since = self.clock
        if on and since is None:
            self.clock[1] = now
            self.marks.append({"t": "mark", "what": "auto", "pc_t": now})
        elif not on and since is not None:
            self.clock = [t + now - since, None]
            self.marks.append({"t": "mark", "what": "stop", "pc_t": now, "why": self.ex.msg})

    def _find_place(self, t, j, p, gyro):
        """Saved map, car switched on somewhere: three looks in a row must agree."""
        if j["cmd"] != "s":
            self.agree = []
            self.dots = []
            return
        if t - self.try_t < 1.0:
            return
        self.try_t = t
        floor = self.guard or self.slam
        pose, good, second = floor.locate(p["angle"] / 100.0, p["dist"] / 1000.0)
        if pose is None or good < 0.6 or good - second < 0.15:
            self.agree = []
            return
        if self.agree and (math.hypot(*(pose[:2] - self.agree[-1][:2])) > 0.12 or abs(wrap(pose[2] - self.agree[-1][2])) > 0.09):
            self.agree = []
        self.agree.append(pose)
        if len(self.agree) >= 3:
            self.parked = None
            self._put(floor, pose, gyro, len(p), good)
            if self.guard:      # same place on the new map
                a, b = self.rel
                self._put(self.slam, np.array([*(rot(a) @ pose[:2] + b), wrap(pose[2] + a)]), gyro, len(p), good)
            self.placed = True

    def _put(self, s, pose, gyro, n, good):
        s.pose, s.key, s.key_t = pose.copy(), pose.copy(), self.car_t
        s.t, s.gyro, s.vel[:] = self.car_t, gyro, 0
        s.turns, s.full, s.score, s.lost = max(s.turns, 100), n, good, 0

    def add_line(self, q):
        with self.lock:
            if self.guard is None and len(q) == 4 and all(abs(v) < SIZE * CELL / 2 for v in q) and math.hypot(q[2] - q[0], q[3] - q[1]) > 0.2 and len(self.lines) < 30:
                if self.ex.on:
                    self.outbox.append(self.ex.stop("楼梯线改了，自动探索已停"))
                self.lines.append([round(v, 3) for v in q])
                self._keep_lines()

    def drop_line(self):
        with self.lock:
            if self.lines and self.guard is None:
                if self.ex.on:
                    self.outbox.append(self.ex.stop("楼梯线改了，自动探索已停"))
                self.lines.pop()
                self._keep_lines()

    def _keep_lines(self):
        if self.home and os.path.exists(self.home):
            with np.load(self.home) as f:
                log = f["log"]
            self._write_home(log)

    def _write_home(self, log):
        os.makedirs(os.path.dirname(self.home), exist_ok=True)
        tmp = self.home + ".tmp.npz"
        np.savez_compressed(tmp, log=log.astype(np.float16), lines=np.array(self.lines, float).reshape(-1, 4))
        os.replace(tmp, self.home)

    def save_home(self):
        """The map as it is now becomes the saved one (the one before is kept as .old)."""
        with self.lock:
            if not self.home or not self.placed or self.guard:
                return False
            if os.path.exists(self.home):
                os.replace(self.home, self.home + ".old")
            self._write_home(self.slam.log)
            self.slam.base = self.slam.log.copy()
            self.slam._refresh()
            return True

    def edge(self):
        """Which way would drive it onto a stairs line soon: "f", "b" or both."""
        if not self.lines or not self.placed:
            return ""
        x, y, h = self.ex.slam.pose
        way = h + self.front + math.pi / 2
        return ("f" if self.ex.heads_for_line(x, y, way) else "") + ("b" if self.ex.heads_for_line(x, y, way + math.pi) else "")

    def tour(self):
        p = os.path.join(os.path.dirname(self.home), "tour.json") if self.home else ""
        if not os.path.exists(p):
            return None
        with open(p, encoding="utf-8") as f:
            return json.load(f)

    def auto(self, on, speed, now, fresh=False, tour=False):
        with self.lock:
            if on:
                if not self.placed or (self.lines and (self.guard or self.slam).base is None):   # stairs need the saved map
                    return
                if fresh and not self.fresh(now):
                    return
                self.page_t = now
                # carrying on after a power loss: the rest of the same tour
                stops = self.tour() if self.guard and (tour or self.ex.slam is self.guard) else None
                leg = 0 if fresh else self.ex.leg
                if stops:       # the known floor plans the way, the new map is only drawn
                    self.ex.slam, self.ex.lines = self.guard, self.guard_lines
                self.ex.start(speed, stops, leg if stops else 0)
                self._clock(True, now)
            elif self.ex.on:
                self.outbox.append(self.ex.stop("已停"))
                self._clock(False, now)

    def goto(self, x, y, speed, now):
        """Drive to one place on the map on the page, by the known floor, and stay there."""
        with self.lock:
            if not self.placed or (self.lines and (self.guard or self.slam).base is None):
                return False
            self.page_t = now
            if self.ex.slam is not self.slam:       # the places of a planned route are on the other map
                self.ex.slam, self.ex.lines = self.slam, self.lines
                self.ex.clear()
            self._clock(False, now)
            self.ex.start(speed, [(x, y)], stay=True)
            return True

    def drive(self, d, speed):
        """A drive button on a page: straight on to the car. It stops 0.4 s after the last one."""
        s = self.sock
        if s is None:
            return False
        try:
            s.send(f"cmd {d} {speed}")
            return True
        except OSError:
            return False

    def state(self, since, eid):
        with self.lock:
            if eid != self.id or since > len(self.trail):
                since = 0
            s, now = self.st, self.now()
            r0, r1, c0, c1 = self.slam.bounds()
            x, y, h = (float(v) for v in self.slam.pose)
            return {
                "id": self.id, "link": self.link, "car": self.sock is not None, "lidar": now - self.last_scan < 1,
                "pose": [round(x, 3), round(y, 3), round(h + self.front + math.pi / 2, 4)],
                "lost": self.slam.lost > 3, "score": round(self.slam.score, 2),
                "since": since, "trail": self.trail[since:], "meters": round(self.meters, 1),
                "area": round(float((self.slam.log < -0.3).sum()) * CELL * CELL, 1),
                "dots": self.dots if now - self.last_scan < 1 else [],
                "map": self.slam.version, "box": [(c0 - SIZE / 2) * CELL, (r0 - SIZE / 2) * CELL,
                                                  (c1 - SIZE / 2) * CELL, (r1 - SIZE / 2) * CELL],
                "cmd": s.get("cmd", "s"), "err": s.get("err", 0), "hold": s.get("hold", 1),
                "tracking": s.get("tracking", 0), "pull": s.get("pull", 0), "restarts": self.restarts,
                "auto": self.ex.state() if self.ex.slam is self.slam else {**self.ex.state(), "path": []}, "placed": self.placed, "edge": self.edge(),
                "lines": [] if self.guard else self.lines, "stairs": len(self.lines), "fresh": self.guard is not None,
                "clock": round(self.clock[0] + (now - self.clock[1] if self.clock[1] else 0), 1),
                "home": bool(self.home and os.path.exists(self.home)), "tour": bool(self.tour()), "demo": self.demo,
            }

    def picture(self):
        """Map as PNG (transparent = not seen yet), with the box it covers."""
        with self.lock:
            v = (self.id, self.slam.version)
            if self.png[0] == v:
                return self.png[1]
            r0, r1, c0, c1 = self.slam.bounds()
            g = self.slam.log[r0:r1, c0:c1].copy()
        free = np.clip(-g / 1.2, 0, 1)[..., None]
        wall = np.clip((g - 0.3) / 1.6, 0, 1)[..., None]
        rgb = np.array([30, 41, 59]) * (1 - wall) + np.array([226, 232, 240]) * wall
        alpha = np.maximum(free, wall) * 255
        im = Image.fromarray(np.concatenate([rgb, alpha], 2).astype(np.uint8)[::-1], "RGBA")
        b = io.BytesIO()
        im.save(b, "PNG", compress_level=1)
        box = [(c0 - SIZE / 2) * CELL, (r0 - SIZE / 2) * CELL, (c1 - SIZE / 2) * CELL, (r1 - SIZE / 2) * CELL]
        out = (b.getvalue(), json.dumps(box))
        with self.lock:
            self.png = (v, out)
        return out


# ---------- sources ------------------------------------------------------------
class Recorder:
    """Keeps what the car sent: <name>.jsonl (status) and <name>.scans (LiDAR)."""

    def __init__(self):
        d = os.path.join(HERE, "recordings")
        os.makedirs(d, exist_ok=True)
        base = os.path.join(d, time.strftime("%Y%m%d-%H%M%S"))
        self.j = open(base + ".jsonl", "a", encoding="utf-8")
        self.s = open(base + ".scans", "ab")

    def text(self, j, now):
        self.j.write(json.dumps({**j, "pc_t": round(now, 3)}) + "\n")

    def scan(self, data, now):
        self.s.write(struct.pack("<dI", now, len(data)) + data)

    def flush(self):
        self.j.flush()
        self.s.flush()


def run_car(eng, host, record, search=False):
    memo = os.path.join(HERE, "last_car.txt")
    last = host or (open(memo).read().strip() if os.path.exists(memo) else None)
    rec = None
    while True:
        eng.link = "找车中"
        h = host or find_car(last, search)
        if not h:
            time.sleep(5)
            continue
        try:
            s = CarSocket(h)
        except OSError:
            time.sleep(1)
            continue
        if h != last and not host:
            with open(memo, "w") as f:
                f.write(h)
        last, eng.host, eng.link, eng.sock = h, h, "已连上", s
        print("car connected", time.strftime("%H:%M:%S"), flush=True)
        n = 0
        try:
            while True:
                text, data = s.read()
                now = time.time()
                if record and rec is None:
                    rec = Recorder()
                if text:
                    try:
                        j = json.loads(data)
                    except ValueError:
                        continue
                    if rec:
                        rec.text(j, now)
                    if j.get("t") == "st":
                        for m in eng.on_status(j, now) or []:
                            s.send(m)
                        if eng.ex.on and now - eng.page_t > 4:
                            s.send(eng.ex.stop("网页关掉了，自动探索已停"))
                    while eng.marks:
                        m = eng.marks.pop(0)
                        if rec:
                            rec.text({k: v for k, v in m.items() if k != "pc_t"}, m["pc_t"])
                    while eng.outbox:
                        s.send(eng.outbox.pop(0))
                else:
                    if rec:
                        rec.scan(data, now)
                    eng.on_scan(data, now)
                n += 1
                if rec and n % 20 == 0:
                    rec.flush()
        except OSError:
            print("car lost", time.strftime("%H:%M:%S"), flush=True)
            if eng.ex.on and eng.ex.armed:
                eng.ex.armed, eng.ex.first = False, time.time() + 8   # give it time to come back
        finally:
            eng.sock = None
            s.close()
            if rec:
                rec.flush()
        time.sleep(0.5)


def run_replay(eng, base, speed):
    ev = []
    with open(base + ".jsonl", encoding="utf-8") as f:
        for i, line in enumerate(f):
            j = json.loads(line)
            if j.get("t") == "st":
                ev.append((j["pc_t"], 1, i, j))
    with open(base + ".scans", "rb") as f:
        raw = f.read()
    off = i = 0
    while off + 12 <= len(raw):
        t, n = struct.unpack_from("<dI", raw, off)
        ev.append((round(t - 0.0005, 3), 0, i, raw[off + 12:off + 12 + n]))
        off += 12 + n
        i += 1
    ev.sort(key=lambda e: e[:3])
    eng.link, eng.host = "回放", None
    t0, w0 = ev[0][0], time.time()
    for t, kind, _, x in ev:
        wait = (t - t0) / speed - (time.time() - w0)
        if wait > 0:
            time.sleep(min(wait, 1))
        if kind:
            eng.on_status(x, t)
        else:
            eng.on_scan(x, t)
        eng.last_scan = time.time()
    eng.link = "回放结束"
    print("replay finished", flush=True)


# ---------- web page -------------------------------------------------------------
def make_handler(eng):
    page = os.path.join(HERE, "page.html")

    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _send(self, body, kind, extra=()):
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in extra:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _home(self):
            """Only devices of the home network, only by address (not via some website's name)."""
            name = (self.headers.get("Host") or "").rsplit(":", 1)[0]
            try:
                ok = name == "localhost" or ipaddress.ip_address(name).is_private
            except ValueError:
                ok = False
            if ok and ipaddress.ip_address(self.client_address[0]).is_private:
                return True
            self.send_error(403)
            return False

        def do_GET(self):
            if not self._home():
                return
            path, _, q = self.path.partition("?")
            if path == "/":
                with open(page, "rb") as f:
                    self._send(f.read(), "text/html; charset=utf-8")
            elif path == "/state":
                a = dict(x.split("=", 1) for x in q.split("&") if "=" in x)
                try:
                    since, eid = max(0, int(a.get("since", 0))), int(a.get("id", 0))
                except ValueError:
                    since = eid = 0
                eng.page_t = eng.now()
                self._send(json.dumps(eng.state(since, eid), ensure_ascii=False).encode(), "application/json; charset=utf-8")
            elif path == "/map.png":
                png, box = eng.picture()
                self._send(png, "image/png", [("X-Box", box)])
            else:
                self.send_error(404)

        def do_POST(self):
            # the own header cannot be sent by other websites without asking first
            if not self._home():
                return
            if self.headers.get("X-Live-Map") != "1":
                self.send_error(403)
            elif self.path.startswith("/auto?"):
                a = dict(x.split("=", 1) for x in self.path.partition("?")[2].split("&") if "=" in x)
                speed = a.get("speed", "200")
                if a.get("on") == "1" and a.get("stairs") != "blocked":
                    self.send_error(400)       # the page asks for this
                    return
                eng.auto(a.get("on") == "1", int(speed) if speed.isdigit() else 200, eng.now(), a.get("fresh") == "1", a.get("tour") == "1")
                self._send(b"ok", "text/plain")
            elif self.path.startswith("/goto?"):
                a = dict(x.split("=", 1) for x in self.path.partition("?")[2].split("&") if "=" in x)
                speed = a.get("speed", "200")
                try:
                    x, y = float(a["x"]), float(a["y"])
                except (KeyError, ValueError):
                    x = y = math.inf
                if a.get("stairs") != "blocked" or not max(abs(x), abs(y)) < SIZE * CELL / 2:
                    self.send_error(400)
                    return
                ok = eng.goto(x, y, int(speed) if speed.isdigit() else 200, eng.now())
                self._send(b"ok" if ok else b"no", "text/plain")
            elif self.path.startswith("/drive?"):
                a = dict(x.split("=", 1) for x in self.path.partition("?")[2].split("&") if "=" in x)
                d, v = a.get("d", "s"), a.get("s", "0")
                ok = len(d) == 1 and d in "fblrqezcs" and v.isdigit() and eng.drive(d, min(int(v), 255))
                self._send(b"ok" if ok else b"no", "text/plain")
            elif self.path.startswith("/line?"):
                try:
                    q = [float(v) for v in self.path.partition("?")[2].split(",")]
                except ValueError:
                    q = []
                eng.drop_line() if self.path == "/line?drop" else eng.add_line(q)
                self._send(b"ok", "text/plain")
            elif self.path == "/home":
                self._send(b"ok" if eng.save_home() else b"no", "text/plain")
            elif self.path == "/reset":
                eng.reset()
                self._send(b"ok", "text/plain")
            else:
                self.send_error(404)

    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", help="address of the car (default: search)")
    ap.add_argument("--search", action="store_true", help="look for the car on this network even if it was never seen here")
    ap.add_argument("--port", type=int, help="default 8090, the demo 8091")
    ap.add_argument("--front", type=float, default=90, help="car front, degrees counter-clockwise from the LiDAR's 0 mark")
    ap.add_argument("--no-record", action="store_true", help="do not keep a recording")
    ap.add_argument("--demo", action="store_true", help="no car: a simulated one drives through a made-up flat")
    ap.add_argument("--replay", help="recording to play, without .jsonl/.scans")
    ap.add_argument("--speed", type=float, help="of a recording (default 1) or the demo (default 3)")
    ap.add_argument("--home", default=os.path.join(HERE, "maps", "home.npz"), help="saved floor to start from")
    ap.add_argument("--new", action="store_true", help="start with an empty map (another floor)")
    ap.add_argument("--open", action="store_true", help="open the page in the browser")
    a = ap.parse_args()
    eng = Engine(a.front, None if a.new or a.demo else a.home)
    port = a.port or (8091 if a.demo else 8090)
    if a.demo:
        import demo
        eng.demo = True
        work = threading.Thread(target=demo.run, args=(eng, a.speed or 3), daemon=True)
    elif a.replay:
        work = threading.Thread(target=run_replay, args=(eng, a.replay, a.speed or 1), daemon=True)
    else:
        work = threading.Thread(target=run_car, args=(eng, a.host, not a.no_record, a.search), daemon=True)
    ThreadingHTTPServer.allow_reuse_address = os.name != "nt"  # Windows would let two copies share the port
    ThreadingHTTPServer.daemon_threads = True
    try:
        srv = ThreadingHTTPServer(("127.0.0.1" if a.demo else "0.0.0.0", port), make_handler(eng))
    except OSError:
        print(f"Port {port} is taken: the live map is probably running already.", flush=True)
        if a.open:
            webbrowser.open(f"http://localhost:{port}")
        return
    work.start()
    print(f"Open  http://localhost:{port}" + ("" if a.demo else f"  here, or  http://{my_ip()}:{port}  on the phone (same WiFi)"), flush=True)
    if a.open:
        webbrowser.open(f"http://localhost:{port}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        sys.exit(0)


if __name__ == "__main__":
    main()
