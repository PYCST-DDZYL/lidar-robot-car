# LiDAR Robot Car

2WD robot car that maps a room with a 360° LiDAR and drives itself to a point clicked on the map. ESP32-S3 on the car, SLAM and path planning on a PC over WiFi.

![Chassis](docs/images/00-chassis.jpg)

## Parts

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

## Progress

- [x] [LiDAR bring-up](docs/01-lidar-bringup.md)
- [x] ESP32-S3 setup (`firmware/esp32-hello`: RGB LED + serial hello)
- [x] [Motor test](docs/02-motor-test.md)
- [x] LiDAR → ESP32 → PC over WiFi
- [ ] [Radar view + keep straight](docs/04-radar-drive.md): drive from the LiDAR view at `http://lidarcar.local`; keep straight holds the heading on straight moves, from an MPU6050 gyro (SDA GPIO5, SCL GPIO6) or LiDAR scan matching without it
- [x] [Live map](docs/05-live-map.md): drive and watch the rooms appear on the phone (`pc/live-map/start.bat`)
- [x] Drive round the floor by itself: whole floor in 2 min, 43 m
- [ ] Click-to-navigate
- [ ] Custom PCB

What changed and why, in Chinese: [CHANGELOG.md](CHANGELOG.md)
