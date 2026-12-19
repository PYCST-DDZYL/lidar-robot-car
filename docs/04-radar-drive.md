# 04 · Radar view + keep straight

Open `http://lidarcar.local` (same home WiFi). One page: the LiDAR view is the background, driving controls sit on top.

**View:** lit area = space the LiDAR can see; walls colored by distance (red near → blue far); rotating sweep; the car at true size (≈15 × 21 cm); a dashed line and label to the nearest obstacle, red warning under 30 cm. ⚙ sets speed, straight trim, and the LiDAR's mounting angle/offset (saved in the browser).

**Drive:** hold the buttons (corners = forward-left/right, back-left/right; two fingers combine, e.g. 前 + 左). Keyboard: arrows / WASD, ↑+← for forward-left, Q E Z C for the corners, space = stop. Releasing stops the car within 0.4 s.

## Keep straight (保持直行)

Each LiDAR turn is matched against a keyframe turn (2D ICP, `src/scanmatch.h`), giving the car's heading 10× a second. When a forward/backward move starts, the heading is locked (after two fresh turns); with the switch on, `src/hold.h` speeds one wheel up and slows the other (PID, ±40 PWM) to steer back. Turns and arcs are not corrected; the next straight move locks the new heading. The deviation (degrees + 10 s curve: green = switch on, orange = off) is shown either way, for side-by-side videos.

Safety: past 25° the switch turns itself off. If that happens right away, the LiDAR's angle direction is the other way round: set `LIDAR_CLOCKWISE 0` in `scanmatch.h`. Check: turn the car left by hand while moving forward — the readout should say 车头偏左 (+).

Simulation (no hardware): `firmware/wifi-remote/test/sim_hold.cpp` drives a simulated car with a 10 % weaker left motor through the real `scanmatch.h` + `hold.h`. Forward 3 s: **21.4° off without, 0.3° with keep straight**; also backward, arcs, LiDAR mounted 90°, motors 0.25–0.9 m/s, 25 % motor mismatch. `http://lidarcar.local/bench` runs the matcher on the chip on a synthetic room: ≤ 9 ms per turn, ≤ 0.5° error over a 40° turn.

## LAN only

HTTP and WebSocket answer only private addresses (10.x, 172.16–31.x, 192.168.x, 169.254.x). Don't add a port forward on the router.
