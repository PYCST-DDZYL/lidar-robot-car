<h1 align="center">LiDAR Robot Car</h1>

<p align="center"><b>Put it on the floor. It comes back with a map.</b></p>

<p align="center"><img src="docs/images/hero.webp" width="100%" alt="The car drives through a flat by itself while the map of the rooms appears around it"></p>

<p align="center"><sub>The real program in a made-up flat, 12 times as fast. The map of the real floor stays private.</sub></p>

## Try it, no car needed

Double-click `pc/live-map/demo.bat` on Windows (needs Python 3), or:

```
cd pc/live-map
pip install -r requirements.txt
python live_map.py --demo --open
```

Watch it map the flat. Then tap anywhere on the map, and the car drives there.

## The real one

<table>
  <tr>
    <td width="47%"><img src="docs/images/drive.webp" width="100%" alt="The car drives through a door and round a corner by itself"></td>
    <td width="53%"><img src="docs/images/car.jpg" width="100%" alt="The car from above: LiDAR, battery box, motor driver, two motors, gyro, ESP32-S3"></td>
  </tr>
</table>

- **1 min 38 s** to explore 50 m² by itself.
- **1 min 49 s** for the whole floor, 61 m², along a planned route.
- Six complete runs, and 90 % of the walls agree within 5 cm.

## How it works

<table>
  <tr>
    <td width="33%" valign="top"><b>1. Look</b><br>The LiDAR measures 450 distances, 10 times a second.</td>
    <td width="33%" valign="top"><b>2. Think</b><br>The PC fits each turn onto the map, finds the car on it, and picks the next place it has not seen.</td>
    <td width="33%" valign="top"><b>3. Drive</b><br>The ESP32 steers by gyro, 50 times a second, and stops 30 cm before anything in front.</td>
  </tr>
</table>

Mapping and planning are about 800 lines of Python with nothing but numpy. No cloud, no internet.

## What went wrong, and what fixed it

| Problem | Fix |
|---|---|
| **It froze with the wheels turning.** A phone with its screen off held up the car's program for up to 10 seconds. | The car no longer waits for anyone, and a timer cuts the motors after 0.3 s. |
| **Stairs look like floor to a LiDAR.** In simulation it drove straight into them. | A line on the map that it never crosses, and a box in front of the real stairs. |
| **It pulled to the right.** | The gyro notices at once, and one wheel slows down until it is straight again. |
| **It got stuck under a bed** and thought the floor was finished. | It backs out the way it came. |

## Build one

<table>
  <tr>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/2255800257764426.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/S9c8d5351c4144fb2ad1fe4c01c5e0028D.jpg_300x300.jpg" width="160" alt="2WD chassis kit"></a><br><b>2WD chassis kit</b><br>Two motors, two wheels, one caster</td>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/3256802826366269.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/Se79f4374dad14ac8a7fe292c99c5eb25g.jpg_300x300.jpg" width="160" alt="LDROBOT D500 LiDAR"></a><br><b>LDROBOT D500 LiDAR</b><br>Measures the room, 10 turns a second</td>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/3256808610161470.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/S58c075245eb44a38bdc8f3e964665d48G.jpg_300x300.jpg" width="160" alt="ESP32-S3 N16R8"></a><br><b>ESP32-S3 N16R8</b><br>Runs the car, sends the scans over WiFi</td>
  </tr>
  <tr>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/3256805658664228.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/S4a1b084ab2874e2d80f88b964e348b46Q.jpg_300x300.jpg" width="160" alt="L298N motor driver"></a><br><b>L298N motor driver</b><br>Drives the motors, makes 5 V</td>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/3256812536361672.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/Sf6761497d2ef456198d9f84a69add9aa2.jpg_300x300.jpg" width="160" alt="MPU6050 gyro"></a><br><b>MPU6050 gyro</b><br>Keeps the car straight</td>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/3256812623557797.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/Sdf12e9bfdbea4ebeb4e583758bb6d6c5e.jpg_300x300.jpg" width="160" alt="6×AA battery box"></a><br><b>6×AA battery box</b><br>Powers the whole car</td>
  </tr>
  <tr>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/3256806569413918.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/S6ac87d8f42b44df99eb3983107acca14I.jpg_300x300.jpg" width="160" alt="Breadboard + jumper wires"></a><br><b>Breadboard + jumper wires</b><br>Joins the wires, no soldering</td>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/3256811761017463.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/S42a0100d48e14cd08071e6a6ac4ca3b5Y.jpg_300x300.jpg" width="160" alt="Dupont wires, 20 cm"></a><br><b>Dupont wires, 20 cm</b><br>Male to female, connect the boards</td>
    <td align="center" width="33%"><a href="https://www.aliexpress.com/item/3256813141845694.html"><img src="https://ae-pic-a1.aliexpress-media.com/kf/S424015084570403184d66ed1ac786f11m.jpg_300x300.jpg" width="160" alt="CP2102 USB board"></a><br><b>CP2102 USB board</b><br>For PC tests, came with the LiDAR</td>
  </tr>
</table>

Click a picture for a listing: the same type of part, not always the same shop. Pictures: AliExpress sellers.

![Wiring](docs/images/wiring.svg)

The colours of the LiDAR cable are unusual: black is the data wire, white stays free. Leave the two jumpers (ENA, ENB) on the L298N.

1. [See the LiDAR on a PC](docs/01-lidar-bringup.md)
2. [Turn the motors](docs/02-motor-test.md)
3. [Send the LiDAR over WiFi](docs/03-lidar-wifi.md)
4. [Drive straight](docs/04-radar-drive.md)
5. [Draw the map and let it drive by itself](docs/05-live-map.md)

## Next

A circuit board of its own instead of loose wires.

What changed and why, in Chinese: [CHANGELOG.md](CHANGELOG.md)
