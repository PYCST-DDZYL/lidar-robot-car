# LiDAR Robot Car

2WD robot car that maps a room with a 360° LiDAR and drives itself to a point clicked on the map. ESP32-S3 on the car, SLAM and path planning on a PC over WiFi.

![Chassis](docs/images/00-chassis.jpg)

**Hardware:** 2WD chassis · LDROBOT D500 LiDAR · ESP32-S3 · L298N motor driver · 6×AA battery pack

## Progress

- [x] [LiDAR bring-up](docs/01-lidar-bringup.md)
- [x] ESP32-S3 setup (`firmware/esp32-hello`: RGB LED + serial hello)
- [x] [Motor test](docs/02-motor-test.md)
- [x] LiDAR → ESP32 → PC over WiFi
- [ ] [Radar view + keep straight](docs/04-radar-drive.md): drive from the LiDAR view at `http://lidarcar.local`; keep straight holds the heading on straight moves, from an MPU6050 gyro (SDA GPIO5, SCL GPIO6) or LiDAR scan matching without it
- [x] [Live map](docs/05-live-map.md): drive and watch the rooms appear on the phone (`pc/live-map/start.bat`)
- [ ] Drive round the floor by itself: first real run done (48 m), not yet a whole floor without a power loss
- [ ] Click-to-navigate
- [ ] Custom PCB

What changed and why, in Chinese: [CHANGELOG.md](CHANGELOG.md)
