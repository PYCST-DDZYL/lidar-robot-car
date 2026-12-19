# Step 1 — LiDAR bring-up on a PC

**Date:** 2026-12-18
**Goal:** Confirm the LiDAR works and streams data to a computer before connecting it to the ESP32.
**Result:** ✅ Working. Spinning at ~10 Hz, ~440 valid points per revolution, live scan visible in LDRobot's desktop tool.

## Hardware used

| Part | Notes |
|---|---|
| LDROBOT D500 LiDAR kit | Sensor module is the **STL-19P** (label on the housing) |
| CP2102 USB-to-TTL board | Red board, 5 pins: `+5V` `GND` `RXD` `TXD` `3V3` |
| ZH1.5 4-pin → Dupont (female) cable | Came with the LiDAR kit |
| Windows laptop | USB port through an Anker hub |

## LiDAR pinout

From the STL-19P / LD19 datasheet, the 4-pin ZH1.5 connector is:

| Pin | Signal | Direction | Level |
|---|---|---|---|
| 1 | Tx | LiDAR → host | 3.3 V UART |
| 2 | PWM | host → LiDAR (motor speed) | 3.3 V |
| 3 | GND | power | 0 V |
| 4 | P5V | power | 5 V |

**⚠️ The cable colors are NOT the usual convention.** On this cable, the order from pin 1 to pin 4 is **black, white, green, red**:

| Wire | Signal |
|---|---|
| Black | **Tx** (data), not ground |
| White | PWM |
| Green | **GND** |
| Red | 5 V |

Wiring black as ground would put the data line on GND and ground on PWM. Check this before powering.

![LiDAR cable pinout](images/01-lidar-cable-pinout.jpg)

## Wiring to the CP2102 board

| LiDAR wire | CP2102 pin |
|---|---|
| Red (5 V) | `+5V` |
| Green (GND) | `GND` |
| Black (Tx) | `RXD` |
| White (PWM) | not connected (LiDAR uses internal speed control, default 10 Hz) |
| — | `TXD`, `3V3` left empty |

The LiDAR only transmits, so only one data line is needed: LiDAR **Tx → RXD**.

![CP2102 wiring](images/02-cp2102-wiring.jpg)

When plugged into USB, the LiDAR head starts spinning and the blue LEDs on the rotor light up:

![LiDAR powered](images/03-lidar-powered.jpg)

## Software

1. Download from the [Waveshare D500 wiki](https://www.waveshare.com/wiki/D500_LiDAR_Kit):
   - `Ld_desktop_V2.3.12.zip` (Windows viewer)
   - `CP210x_Universal_Windows_Driver.zip` (USB-serial driver)
2. Extract `Ld_desktop_V2.3.12.zip` and run `ld_desktop.exe`.
3. **Device:** `LDS19` (baud rate switches to `230400` automatically).
4. **Port:** the CP2102's COM port (`COM9` on this laptop).
5. Press ▶.

Serial settings: 230400 baud, 8 data bits, no parity, 1 stop bit. The LiDAR streams as soon as it's powered; no command is needed.

## Result

![ld_desktop scan](images/04-ld-desktop-scan.png)

- **Speed:** 9.9–10.0 Hz
- **Valid points:** ~437–447 per revolution (of ~500)
- The scan shows the outline of the desk area around the sensor. Fewer points than ideal because the LiDAR was sitting on a cluttered desk.

## Problems hit and fixes

| Problem | Cause | Fix |
|---|---|---|
| Port dropdown was empty | Windows had no driver for the CP2102 | Installed `CP210xVCPInstaller_x64.exe` from the CP210x driver zip, replugged USB → showed up as COM9 |
| Couldn't tell which wire was which | No pin labels on the LiDAR, non-standard cable colors | Used datasheet pin order + another buyer's report of the same black/white/green/red cable |
| White plug very hard to unplug | ZH1.5 connectors are tight | Leave it plugged in; if needed, pull by the plastic housing, never the wires |

Also: peel the protective film off the LiDAR's optical window before real use, because anything covering the window affects ranging.

## Next

Step 2: ESP32-S3 dev environment + a first test program.
