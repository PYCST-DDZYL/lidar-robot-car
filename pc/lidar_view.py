"""Live top-down view of the car's LiDAR.

The ESP32 (firmware/wifi-remote) sends one WebSocket message per LiDAR turn on
port 81. This script connects, decodes each turn and draws the points:
the LiDAR sits at the center, its 0 degree mark points up, angles go clockwise.

    python lidar_view.py                    # car at lidarcar.local
    python lidar_view.py --host 10.0.0.42   # or by IP (shown on the car's serial port)
    python lidar_view.py --range 6          # show +-6 m instead of +-4 m
    python lidar_view.py --snapshot scan.png --frames 20   # save a picture, no window
"""
import argparse
import struct
import threading
import time

import numpy as np
import websocket  # pip package: websocket-client

HEADER = struct.Struct("<2sBBHHH")  # "LD", version, reserved, seq, speed deg/s, count
POINT = np.dtype([("angle", "<u2"), ("dist", "<u2"), ("intensity", "u1")])


def decode(msg: bytes):
    """One WebSocket message -> (seq, speed_deg_s, points array). Raises ValueError."""
    if len(msg) < HEADER.size:
        raise ValueError("message too short")
    magic, version, _, seq, speed, count = HEADER.unpack_from(msg)
    if magic != b"LD" or version != 1:
        raise ValueError(f"not a LiDAR scan (magic {magic!r}, version {version})")
    if len(msg) != HEADER.size + count * POINT.itemsize:
        raise ValueError(f"length {len(msg)} does not match {count} points")
    pts = np.frombuffer(msg, dtype=POINT, count=count, offset=HEADER.size)
    return seq, speed, pts


def to_xy(pts):
    """Clockwise angle from 'up' -> screen x/y in meters."""
    a = np.radians(pts["angle"] / 100.0)
    d = pts["dist"] / 1000.0
    return d * np.sin(a), d * np.cos(a)


class Receiver(threading.Thread):
    """Keeps the newest scan; reconnects on its own if WiFi drops."""

    def __init__(self, url):
        super().__init__(daemon=True)
        self.url = url
        self.lock = threading.Lock()
        self.latest = None  # (seq, speed, pts, time received)
        self.status = "connecting..."
        self.turns = 0

    def run(self):
        while True:
            try:
                ws = websocket.create_connection(self.url, timeout=5)
                self.status = "connected, waiting for LiDAR data"
                ws.settimeout(2)
                while True:
                    try:
                        msg = ws.recv()
                    except websocket.WebSocketTimeoutException:
                        ws.ping()  # quiet LiDAR is not a dead link; a dead link fails here
                        self.status = "connected, but the car gets no LiDAR data"
                        continue
                    if isinstance(msg, str):
                        continue
                    seq, speed, pts = decode(msg)
                    with self.lock:
                        self.latest = (seq, speed, pts, time.time())
                        self.turns += 1
                    self.status = "ok"
            except Exception as e:  # noqa: BLE001 - show any network error, retry
                self.status = f"no connection ({type(e).__name__}), retrying..."
                time.sleep(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="lidarcar.local", help="car address (default lidarcar.local)")
    ap.add_argument("--port", type=int, default=81)
    ap.add_argument("--range", type=float, default=4.0, help="half width of the view in meters")
    ap.add_argument("--snapshot", help="save one picture to this file instead of opening a window")
    ap.add_argument("--frames", type=int, default=10, help="with --snapshot: turns to wait for")
    args = ap.parse_args()

    import matplotlib
    if args.snapshot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    rx = Receiver(f"ws://{args.host}:{args.port}/")
    rx.start()

    fig, ax = plt.subplots(figsize=(7, 7))
    fig.canvas.manager.set_window_title("LiDAR car - top view")
    ax.set_facecolor("#111")
    ax.set_aspect("equal")
    r = args.range
    ax.set_xlim(-r, r)
    ax.set_ylim(-r, r)
    ax.set_xlabel("m")
    ax.set_ylabel("m")
    for ring in np.arange(1, r + 1):
        ax.add_patch(plt.Circle((0, 0), ring, fill=False, color="#333", lw=0.8))
    ax.plot([0], [0], marker="^", color="#4c8", markersize=12)  # the car, facing LiDAR 0 deg
    dots = ax.scatter([], [], s=4, c=[], cmap="plasma", vmin=0, vmax=255)
    title = ax.set_title("")

    shown = {"seq": None, "turns": 0, "t": time.time(), "hz": 0.0}

    def update(_):
        with rx.lock:
            latest, turns = rx.latest, rx.turns
        now = time.time()
        if now - shown["t"] >= 1.0:
            shown["hz"] = (turns - shown["turns"]) / (now - shown["t"])
            shown["turns"], shown["t"] = turns, now
        if latest and latest[0] != shown["seq"]:
            seq, speed, pts, _ = latest
            shown["seq"] = seq
            x, y = to_xy(pts)
            dots.set_offsets(np.column_stack([x, y]))
            dots.set_array(pts["intensity"].astype(float))
        if latest:
            stale = now - latest[3] > 1.0
            title.set_text(f"{args.host}   {len(latest[2])} points   {shown['hz']:.1f} turns/s"
                           f"   spin {latest[1] / 360:.1f} Hz" + ("   (no new data)" if stale else ""))
        else:
            title.set_text(f"{args.host}   {rx.status}")
        return dots, title

    if args.snapshot:
        deadline = time.time() + 15
        while rx.turns < args.frames and time.time() < deadline:
            time.sleep(0.1)
        update(None)
        fig.savefig(args.snapshot, dpi=110, facecolor="white")
        print(f"saved {args.snapshot}: {rx.turns} turns received, status: {rx.status}")
        return

    _anim = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()
