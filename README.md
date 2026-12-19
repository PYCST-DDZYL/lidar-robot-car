# LiDAR Robot Car

A small 2-wheel robot that maps a room with a 360° LiDAR (SLAM) and drives itself to a point you click on the map. ESP32-S3 on the car, mapping and path planning on a PC over WiFi. Later: replace the module stack with a custom PCB.

> Work in progress. Build log below, one step at a time.

![Chassis](docs/images/00-chassis.jpg)

## Hardware

| Part | Role |
|---|---|
| 2WD robot car chassis (2 × TT gear motors + caster) | Body, motors, wheels |
| LDROBOT D500 LiDAR kit (STL-19P sensor) | 360° scanning, 0.03–12 m |
| ESP32-S3 dev board (with expansion adapter) | Onboard controller, WiFi |
| L298N dual H-bridge | Motor driver |
| 6 × AA battery holder | Motor power |
| Power bank (USB) | ESP32 + LiDAR power |
| CP2102 USB-to-TTL board | Testing the LiDAR on a PC |
| Breadboard, Dupont jumpers, ZH1.5 → Dupont cables | Wiring |

## Plan

| # | Step | Status |
|---|---|---|
| 1 | [LiDAR bring-up on a PC](docs/01-lidar-bringup.md) | ✅ Done (2026-12-18) |
| 2 | ESP32-S3 dev environment, first test program | ⬜ |
| 3 | ESP32 + L298N: drive the motors (forward, back, turn) | ⬜ |
| 4 | ESP32 reads LiDAR, streams scans to PC over WiFi | ⬜ |
| 5 | Mount everything, remote-drive while viewing live scans | ⬜ |
| 6 | SLAM: build a map of a room | ⬜ |
| 7 | Navigation: click a goal on the map, car plans a path and drives there | ⬜ |
| 8 | Wheel encoders + PID for straighter driving (needs 2 × optical speed sensors) | ⬜ |
| 9 | Custom PCB in KiCad to replace the module stack | ⬜ |

## License

TBD (to be chosen before the repo goes public).
