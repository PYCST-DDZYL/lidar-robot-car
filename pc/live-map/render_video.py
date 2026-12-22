"""Turns a recording into a clean video of the map growing, in real time.

    python render_video.py recordings/20261221-172412            the last run "from nothing"
    python render_video.py recordings/... --run 1 --speed 4      the first one, four times as fast
    python render_video.py recordings/... --size 1920x1080 --out map.mp4

Same clock as on the phone, so it can be laid under or beside a filmed video.
Needs ffmpeg (on the PATH, in FFMPEG, or --ffmpeg).
"""
import argparse
import json
import math
import os
import shutil
import struct
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from live_map import HERE, Engine
from slam import CELL, SIZE, wrap

BG = (10, 14, 21)
COL = {0: (138, 151, 168), 1: (76, 155, 245), 2: (255, 107, 107)}


def events(base):
    ev = []
    with open(base + ".jsonl", encoding="utf-8") as f:
        for i, line in enumerate(f):
            j = json.loads(line)
            if j.get("t") in ("st", "mark"):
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
    return ev


def font(size, bold=False):
    for f in (["msyhbd.ttc"] if bold else []) + ["msyh.ttc", "NotoSansCJK-Regular.ttc", "PingFang.ttc", "DejaVuSans.ttf"]:
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


class Painter:
    def __init__(self, w, h):
        self.w, self.h, self.view = w, h, None
        u = min(w, h) / 1080
        self.u = u
        self.big, self.mid, self.small = font(int(150 * u), True), font(int(50 * u)), font(int(40 * u))
        self.map_v, self.map_im = None, None

    def picture(self, slam):
        """The whole used map as an image; only redone when it changed."""
        if self.map_v != slam.version:
            r0, r1, c0, c1 = slam.bounds()
            g = slam.log[r0:r1, c0:c1]
            free = np.clip(-g / 1.2, 0, 1)[..., None]
            wall = np.clip((g - 0.3) / 1.6, 0, 1)[..., None]
            a = np.maximum(free, wall)
            rgb = np.array([30, 41, 59]) * (1 - wall) + np.array([226, 232, 240]) * wall
            rgb = rgb * a + np.array(BG) * (1 - a)
            self.map_im = Image.fromarray(rgb.astype(np.uint8)[::-1], "RGB")
            self.box = [(c0 - SIZE / 2) * CELL, (r0 - SIZE / 2) * CELL, (c1 - SIZE / 2) * CELL, (r1 - SIZE / 2) * CELL]
            self.map_v = slam.version
        return self.map_im, self.box

    def frame(self, slam, trail, pose, dots, clock, area, meters, note, front):
        W, H, u = self.w, self.h, self.u
        im = Image.new("RGB", (W, H), BG)
        pic, b = self.picture(slam)
        top, bottom = (330 * u, 90 * u) if H > W else (60 * u, 60 * u)
        left = 0 if H > W else 560 * u
        s = min((W - left - 60 * u) / (b[2] - b[0]), (H - top - bottom) / (b[3] - b[1]), 330 * u)
        want = np.array([(b[0] + b[2]) / 2, (b[1] + b[3]) / 2, s])
        self.view = want if self.view is None else self.view + (want - self.view) * 0.06    # glides
        cx, cy, s = self.view
        mx, my = left + (W - left) / 2, top + (H - top - bottom) / 2
        P = lambda x, y: (mx + (x - cx) * s, my - (y - cy) * s)
        # map: the visible part, enlarged
        (x0, y0), (x1, y1) = P(b[0], b[3]), P(b[2], b[1])
        k = 1 / (s * CELL)
        l, t, r, q = max(0, math.ceil(x0)), max(0, math.ceil(y0)), min(W, math.floor(x1)), min(H, math.floor(y1))
        if r > l and q > t:
            im.paste(pic.resize((r - l, q - t), Image.BICUBIC, ((l - x0) * k, (t - y0) * k, min(pic.width, (r - x0) * k), min(pic.height, (q - y0) * k))), (l, t))
        d = ImageDraw.Draw(im, "RGBA")
        r = max(2.0, s * 0.013)
        for x, y in dots:
            a, c = P(x, y)
            d.rectangle([a - r, c - r, a + r, c + r], fill=(45, 212, 191, 200))
        # path and car: drawn twice as large, then shrunk, for smooth edges
        if len(trail) > 1:
            xy = [P(p[0], p[1]) for p in trail]
            m = int(12 * u + s * 0.05) + 2
            l, t = int(min(p[0] for p in xy)) - m, int(min(p[1] for p in xy)) - m
            z = (int(max(p[0] for p in xy)) + m - l, int(max(p[1] for p in xy)) + m - t)
            big = Image.new("RGBA", (z[0] * 2, z[1] * 2), (0, 0, 0, 0))
            q = ImageDraw.Draw(big)
            i = 1
            while i < len(trail):
                c, pts = trail[i][2], [i - 1]
                while i < len(trail) and trail[i][2] == c and math.hypot(trail[i][0] - trail[i - 1][0], trail[i][1] - trail[i - 1][1]) < 0.6:
                    pts.append(i)
                    i += 1
                if len(pts) > 1:
                    w = max(5 * u, s * (0.034 if c else 0.022)) * 2
                    q.line([((xy[n][0] - l) * 2, (xy[n][1] - t) * 2) for n in pts], fill=COL[c] + (255,), width=int(w), joint="curve")
                else:
                    i += 1
            big = big.resize(z, Image.BOX)
            im.paste(big, (l, t), big)
        a, c = P(trail[0][0], trail[0][1]) if trail else P(*pose[:2])
        R = max(9 * u, s * 0.055)
        d.ellipse([a - R, c - R, a + R, c + R], fill=BG, outline=(255, 255, 255), width=max(3, int(5 * u)))
        a, c = P(pose[0], pose[1])
        g = max(s, 170 * u)
        n = 4
        z = int(g * 0.4) * 2
        car = Image.new("RGBA", (z * n, z * n), (0, 0, 0, 0))
        w, l, m = 0.15 * g * n, 0.21 * g * n, z * n / 2
        way = math.pi / 2 - (pose[2] + front + math.pi / 2)
        co, si = math.cos(way), math.sin(way)
        shape = [(0, -0.62 * l), (0.55 * w, -0.2 * l), (0.55 * w, 0.5 * l), (-0.55 * w, 0.5 * l), (-0.55 * w, -0.2 * l)]
        shape = [(m + x * co - y * si, m + x * si + y * co) for x, y in shape]
        ImageDraw.Draw(car).polygon(shape, fill=(251, 191, 36, 255), outline=BG + (255,), width=int(4 * u * n))
        car = car.resize((z, z), Image.LANCZOS)
        im.paste(car, (int(a - z / 2), int(c - z / 2)), car)
        # text
        tx, anchor = (W / 2, "ma") if H > W else (60 * u, "la")
        t = int(clock)
        d.text((tx, 34 * u), f"{t // 60}:{t % 60:02d}", font=self.big, fill=(230, 237, 246), anchor=anchor)
        lines = [f"扫到 {area:.1f} ㎡ · 走了 {meters:.1f} 米"] if H > W else [f"扫到 {area:.1f} ㎡", f"走了 {meters:.1f} 米"]
        y = 215 * u
        for q in lines:
            d.text((tx, y), q, font=self.mid, fill=(203, 213, 225), anchor=anchor)
            y += 64 * u
        d.text((tx, y), note, font=self.small, fill=(110, 231, 183), anchor=anchor)
        return im


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("recording", help="without .jsonl/.scans")
    ap.add_argument("--out")
    ap.add_argument("--run", type=int, default=-1, help="which run from nothing (1 = first; default last)")
    ap.add_argument("--size", default="1080x1920")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--speed", type=float, default=1)
    ap.add_argument("--tail", type=float, default=3, help="s to hold the finished map")
    ap.add_argument("--limit", type=float, default=1e9, help="stop after this many s of the run")
    ap.add_argument("--home", default=os.path.join(HERE, "maps", "home.npz"))
    ap.add_argument("--front", type=float, default=90)
    ap.add_argument("--ffmpeg", default=os.environ.get("FFMPEG") or shutil.which("ffmpeg"))
    a = ap.parse_args()
    if not a.ffmpeg:
        sys.exit("ffmpeg not found: give --ffmpeg <path>")
    ev = events(a.recording)
    starts = [i for i, e in enumerate(ev) if e[1] and e[3].get("what") == "fresh"]
    if not starts:
        sys.exit("no run from nothing in this recording")
    i0 = starts[a.run - 1 if a.run > 0 else a.run]
    i1 = next((i for i in starts if i > i0), len(ev))
    stops = [i for i in range(i0, i1) if ev[i][1] and ev[i][3].get("what") == "stop"]
    i1 = stops[-1] + 1 if stops else i1
    eng = Engine(a.front, a.home)
    eng._keep_lines = lambda: None
    eng.placed = True
    guard = ev[i0][3].get("guard")
    if guard:
        eng.slam.pose = np.array(guard)
    # warm up on the turns just before, so that the gyro and the speed are known
    for t, kind, _, x in ev[max(0, i0 - 40):i0]:
        if kind and x["t"] == "st":
            eng.on_status(x, t)
        elif not kind:
            eng.on_scan(x, t)
    w, h = (int(v) for v in a.size.split("x"))
    out = a.out or os.path.join(HERE, "recordings", os.path.basename(a.recording) + f"-map-{w}x{h}.mp4")
    ff = subprocess.Popen([a.ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(a.fps),
                           "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out],
                          stdin=subprocess.PIPE)
    paint = Painter(w, h)
    t0 = ev[i0][0]
    eng.fresh(t0)
    n, clock, running, note, prev, cur, prev_t, cur_t = 0, 0.0, t0, "", eng.slam.pose.copy(), eng.slam.pose.copy(), t0, t0
    area = 0.0

    def draw(t):
        k = min(1.0, max(0.0, (t - prev_t) / max(cur_t - prev_t, 1e-6)))
        pose = np.array([*(prev[:2] + k * (cur[:2] - prev[:2])), prev[2] + k * wrap(cur[2] - prev[2])])
        c = clock + (t - running if running else 0)
        ff.stdin.write(paint.frame(eng.slam, eng.trail, pose, np.array(eng.dots).reshape(-1, 2), c, area, eng.meters, note, eng.front).tobytes())

    for t, kind, _, x in ev[i0:i1]:
        if t - t0 > a.limit:
            break
        while t0 + n * a.speed / a.fps < t:       # pictures up to this moment
            draw(t0 + n * a.speed / a.fps)
            n += 1
        if not kind:
            eng.on_scan(x, t)
        elif x["t"] == "mark":
            if x["what"] == "auto" and not running:
                running = t
            elif x["what"] == "stop":
                clock, running, note = clock + (t - running if running else 0), None, x.get("why", "")
        else:
            v = eng.slam.version
            eng.on_status(x, t)
            prev, prev_t, cur, cur_t = cur, cur_t, eng.slam.pose.copy(), t
            if eng.slam.version != v:
                area = float((eng.slam.log < -0.3).sum()) * CELL * CELL
            note = note if not running else ""
    for _ in range(int(a.tail * a.fps)):
        draw(cur_t)
        n += 1
    ff.stdin.close()
    ff.wait()
    print(f"{out}  {n / a.fps:.1f} s, {eng.meters:.1f} m, {area:.1f} m2")


if __name__ == "__main__":
    main()
