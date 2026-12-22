# 04 · Radar view + keep straight

Open `http://lidarcar.local` (same home WiFi). One page: the LiDAR view is the background, driving controls sit on top.

**View:** lit area = space the LiDAR can see; walls colored by distance (red near → blue far); rotating sweep; the car at true size (≈15 × 21 cm); a dashed line and label to the nearest obstacle, red warning under 30 cm. ⚙ sets speed, straight trim, and the LiDAR's mounting angle/offset (saved in the browser).

**Drive:** hold the buttons (corners = forward-left/right, back-left/right; two fingers combine, e.g. 前 + 左). Keyboard: arrows / WASD, ↑+← for forward-left, Q E Z C for the corners, space = stop. Releasing stops the car within 0.4 s. A corner really goes that way: the car spins 45° on the spot, then drives straight forward (front-left/-right) or backward (rear-left/-right) on that heading, steered like 前/后. Without a heading (no gyro, LiDAR lost) a corner is an arc with the inner wheel stopped.

## Keep straight (保持直行)

Each LiDAR turn is matched against a keyframe turn (2D ICP, `src/scanmatch.h`), giving the car's heading 10× a second. When a forward/backward move starts, the heading is locked (after two fresh turns); with the switch on, `src/hold.h` speeds one wheel up and slows the other (PID, as far as one wheel at 120 and the other at 255) to steer back. Turns and arcs are not corrected; the next straight move locks the new heading. The deviation (degrees + 10 s curve: green = switch on, orange = off) is shown either way, for side-by-side videos. The switch is on after every restart; the old straight-line trim was reset to 0 (it slowed the wrong wheel).

Safety (LiDAR only): past 25° the current move goes uncorrected (the switch stays on; the next press locks again). With the gyro it never gives up: a drive recorded on the real car (2026-12-20) showed giving up let it spin 100°. Also from that drive: the right wheel drops out at times (see below); a straight move pressed while the car is still turning from a spin first stops that turn and then locks, and the old trim (11) and learned values were reset. If that happens on every press, the LiDAR's angle direction is the other way round: set `LIDAR_CLOCKWISE 0` in `scanmatch.h`. Check: turn the car left by hand while moving forward — the readout should say 车头偏左 (+).

Simulation (no hardware): `firmware/wifi-remote/test/sim_hold.cpp` drives a simulated car with a 10 % weaker left motor through the real `scanmatch.h` + `hold.h`. Forward 3 s: **21.4° off without, 0.3° with keep straight**; also backward, arcs, LiDAR mounted 90°, motors 0.25–0.9 m/s, 25 % motor mismatch. `http://lidarcar.local/bench` runs the matcher on the chip on a synthetic room: ≤ 9 ms per turn, ≤ 0.5° error over a 40° turn.

## LAN only

HTTP and WebSocket answer only private addresses (10.x, 172.16–31.x, 192.168.x, 169.254.x). Don't add a port forward on the router.

## Gyro (MPU6050, optional, preferred)

MPU6050 VCC → 3V3, GND → GND, SDA → GPIO5, SCL → GPIO6; flat, parts up. Found at boot (Z-axis bias calibrated while the car stands still for the first ~2 s, retried if it is being moved; set again whenever the car has stood still for 1.3 s, i.e. the LiDAR heading changed < 2° over 1 s, or without LiDAR the readings are steady — a boot while the car was being put down once left the bias 38°/s off, status fields `gb` bias and `rz` re-zero count); then keep-straight steers from the integrated gyro heading at 50 Hz instead of the LiDAR match (no walls needed, no smear). Forward/backward locks the heading; left/right and the corners are not corrected, and the next straight move locks the new heading. The page shows the deviation in degrees with the switch on or off, for comparison videos. With the gyro the gains are much stronger (kp 6, kd 1.3, ki 3): the moment the nose starts to turn, the faster wheel is slowed. What the two motors differ by (the PID's integral) is remembered per direction at the end of each straight move and saved in flash (`learnF` / `learnB`, status fields `lf` / `lb`), so the next press starts corrected instead of drifting first. With the gyro a move locks the moment it is pressed (before the caster can kick the nose). The page also shows how far the car went sideways off the line it started on (LiDAR distance × heading error, status field `lat`); the PID's integral already brings it back after a kick (sim: under 1 cm). Simulation (with 0.1–0.25 s motor lag): worst 0.6–2.3° over 3–4 s incl. a 35 % motor mismatch, 0.5° from the 3rd press on. Without it, the LiDAR is used as before.

## Power (why the LiDAR drops out / the car restarts)

The ESP32 and the LiDAR both run from the L298N's 5V regulator (≈0.5 A), so the LiDAR only spins with the battery on, and a motor start can sag the 5V: LiDAR gaps and brownout resets (the page says so, with a count). The firmware ramps the motors up, lowers WiFi transmit power and stops steering during LiDAR gaps. The real fix is a separate 5V supply for ESP32 + LiDAR (USB power bank or a 5V 2A buck from the battery), common ground with the L298N.

## Wireless update

`firmware/wifi-remote/ota.sh` builds and flashes over WiFi (password `OTA_PASS` in `include/secrets.h`, user `car`). The browser form is at `http://lidarcar.local/update`.

## Self-test and tuning

⚙ → 自动测试 runs both wheels through 12 fixed power pairs, forward and back (`src/selftest.h`, ~35 s, 1 m of free floor all round). It measures the turn rate (gyro) and distance (LiDAR) for each, without keep-straight, so the motors can be compared directly. Any drive button stops it, and so does losing the page for 0.6 s. Results: WebSocket / serial lines `{"t":"cal",...}`.

Keep-straight values can be changed over the WebSocket while the car is stopped, no flashing: `tune kp|ki|kd|floor|brake <value>`, `tune reset`. They are kept in flash; `floor` is the slowest PWM of the slower wheel.

### Measured on 2026-12-21

Gyro and LiDAR agree within about 2 % over the 24 steps. One wheel alone turns the car at 163 (right) / 194 (left) deg/s at full power, so the motors differ by 10-20 %, which keep-straight covers (9 s forward: at most 1.5° off). **The right wheel loses its push now and then**: later in the same drive, right at 255 with left at 120 let the car drift right at 5 deg/s, where the self-test turned it left at 66 deg/s; both forward and backward, never the left wheel, and it came back by itself. No setting can fix that. A longer drive the same day narrowed it down: it happened in 15 of 16 forward moves after a right turn, but in 10 of 51 after a left turn, and everywhere on the floor, so the **caster (stuck or dragging sideways) is the first thing to check**, then the right wheel and its wires. It also depends on the speed setting: 36 % of the driving time at 120, 19 % at 159, 9 % at 218, 4 % at 255, so the start-up speed is 200 now. The same drive had 5 restarts from low voltage.
