# Step 1 — LiDAR bring-up on a PC (2026-12-18)

✅ LDROBOT D500 (STL-19P) works through a CP2102 USB-serial board: ~10 Hz, ~440 valid points per scan.

## Wiring

⚠️ Cable colors are non-standard: **black is Tx (data), green is GND**.

| LiDAR wire | CP2102 pin |
|---|---|
| Red (5 V) | +5V |
| Green (GND) | GND |
| Black (Tx) | RXD |
| White (PWM) | not connected (default 10 Hz) |

![LiDAR cable](images/01-lidar-cable-pinout.jpg)
![CP2102 wiring](images/02-cp2102-wiring.jpg)

## Software

- [ld_desktop + CP210x driver](https://www.waveshare.com/wiki/D500_LiDAR_Kit)
- Device `LDS19`, 230400 baud, pick the CP2102's COM port
- Port list was empty until the CP210x driver was installed

![Scan](images/04-ld-desktop-scan.png)
