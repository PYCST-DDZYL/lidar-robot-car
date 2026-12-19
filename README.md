# LiDAR Robot Car

2WD robot car that maps a room with a 360° LiDAR and drives itself to a point clicked on the map. ESP32-S3 on the car, SLAM and path planning on a PC over WiFi.

![Chassis](docs/images/00-chassis.jpg)

**Hardware:** 2WD chassis · LDROBOT D500 LiDAR · ESP32-S3 · L298N motor driver · 6×AA battery pack

## Progress

- [x] [LiDAR bring-up](docs/01-lidar-bringup.md)
- [x] ESP32-S3 setup (`firmware/esp32-hello`: RGB LED + serial hello)
- [x] [Motor test](docs/02-motor-test.md)
- [ ] LiDAR → ESP32 → PC over WiFi
- [ ] [Radar view + keep straight](docs/04-radar-drive.md): drive from the LiDAR view at `http://lidarcar.local`; scan matching holds the heading on straight moves (simulation-tested, waiting for LiDAR wiring)
- [ ] SLAM mapping
- [ ] Click-to-navigate
- [ ] Custom PCB
