# 03 · LiDAR → ESP32 → PC over WiFi

`firmware/wifi-remote` reads the D500 on Serial1 and sends every full turn to the PC over a WebSocket. `pc/lidar_view.py` draws it live, top-down.

| LiDAR wire | ESP32-S3 |
|---|---|
| Red (5 V) | 5V |
| Green (GND) | GND |
| Black (**Tx**) | GPIO18 |
| White (PWM) | not connected |

⚠️ Same non-standard colors as step 1: **black is data, green is ground**.

## Check the car side

Open `http://lidarcar.local/lidar` in a browser. With the LiDAR running: `bytes on GPIO18` keeps growing, ~10 turns/s, ~450 points per turn, CRC errors near 0.
`bytes on GPIO18 0` means no signal reaches the pin: check power (is it spinning?) and the black wire. The firmware only listens on GPIO18 (no pin search); `http://lidarcar.local/pinprobe` tells a silent pin from a dead one.

## View it

**Easiest:** open `http://lidarcar.local/view` in any browser (PC or phone), nothing to install. The remote page links to it too.

**Python viewer on the PC:** double-click `pc/run.bat` (first run installs packages into `pc/.venv`). Or:

```
pc\run.bat --host 10.0.0.42     # if lidarcar.local does not resolve
pc\run.bat --range 6            # zoom out to ±6 m
```

The green triangle is the LiDAR; its 0° mark points up, angles run clockwise. Dot color = return intensity.

## Message format (WebSocket port 81, one binary message per turn)

Little-endian: `"LD"` · version u8 = 1 · reserved u8 · seq u16 · speed deg/s u16 · count u16, then `count` × {angle 0.01° u16, distance mm u16, intensity u8}. Points with no return are left out. Packing: `packScan()` in `firmware/wifi-remote/src/lidar.h`.
