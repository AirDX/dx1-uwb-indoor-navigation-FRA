# DX1: GPS-denied indoor navigation and inspection camera

Firmware for the **DX1**, the hexarotor I designed and built at AIRDX Technologies to inspect aircraft inside hangars, where satellite GPS does not reach. A ring of ultra-wideband (UWB) anchors gives the drone its position; a Teensy 4.1 converts that position into GPS messages that the ArduPilot autopilot trusts, so the vehicle can hold position and fly waypoints indoors. A second board points the inspection camera at the aircraft skin using a time-of-flight range image, takes the photos and returns the camera attitude, so every photo is logged with where it was taken and where the camera was looking.

I designed the hardware, wrote both firmwares and ran the flight tests: in France, in the Airstar hangar near Grenoble (2023–2024), and in an airline maintenance hangar beside an A320.

<p align="center"><img src="docs/media/dx1_a320.jpg" alt="The DX1 hexarotor flying beside the nose of an A320" width="900"></p>
<p align="center"><sub>The DX1 beside the nose of an A320 during an inspection test.</sub></p>

## How it works

![DX1 avionics architecture](docs/media/architecture.svg)

**Positioning.** Seven Pozyx UWB anchors are placed around the work area at surveyed positions, in pairs at two heights so the fix is three-dimensional. Every 80 ms the main board asks the Pozyx tag for a 3D fix, rejects jumps larger than 250 mm per fix (2.5 m/s) and averages the last two samples.

**From metres to "GPS".** ArduPilot's EKF3 expects GPS, so the board rotates the UWB frame by the measured angle between its x axis and true north, then converts the local offsets into latitude, longitude and altitude around a surveyed origin (flat-Earth approximation, accurate to millimetres over a hangar):

```
x_N = x cos ψ − y sin ψ          lat = lat₀ + (x_N / R) · 180/π
y_E = x sin ψ + y cos ψ          lon = lon₀ + (y_E / (R cos lat₀)) · 180/π
                                 alt = alt₀ − z
```

The result goes to the flight controller as a MAVLink `GPS_INPUT` message at 10 Hz. Before take-off the board sends the origin for 30 s so the EKF initialises its home position there.

**Inspection camera.** The main board watches the autopilot's `HEARTBEAT`. When the vehicle is armed, in AUTO or GUIDED mode and within 1 m of the inspection line (set 2 m from the fuselage in the UWB frame), it requests a photo every 2 s. It also schedules the camera tilt by altitude band (1.5 m, 4 m and 6 m), with fine adjustment from a wheel on the RC transmitter.

**Gimbal board.** The Teensy 4.0 reads a 4×4 range image from a VL53L5CX time-of-flight sensor at 50 Hz and estimates the pitch and yaw of the surface ahead. It drives the tilt servo with a rate limit, fires the shutter, and sends back the BNO055 attitude quaternion, which the main board logs to the SD card with the UWB position of each photo. The two boards talk over serial frames protected by a 16-bit CRC.

| Gimbal electronics | Time-of-flight zones used for the surface angle |
|---|---|
| ![Gimbal electronics](docs/media/gimbal_electronics.png) | ![ToF zones](docs/media/tof_zones.png) |

## Flight tests

<table>
<tr>
<td width="34%"><img src="docs/media/dx1_flight.gif" alt="DX1 indoor flight under the hangar roof"></td>
<td width="66%"><img src="docs/media/uwb_anchors_hangar.jpg" alt="UWB anchors installed in the hangar"><br><br><img src="docs/media/uwb_anchor_layout.png" alt="Anchor layout" width="320"></td>
</tr>
<tr>
<td><sub>Indoor flight of the DX1 positioned by UWB, no satellite GPS.</sub></td>
<td><sub>UWB anchors in the hangar, and the anchor layout used by the firmware: the x axis is rotated 25° from north, anchors in pairs at two heights.</sub></td>
</tr>
</table>

## Checking the surface-angle estimator

![ToF estimator check](docs/media/tof_angle_check.png)

The gimbal board's estimator, run on synthetic range images of a flat wall at known tilts (same weights and signs as the firmware, 45° field of view from the VL53L5CX datasheet). It is linear, unbiased and independent of range; with a 45° field of view it returns about 0.75 of the true tilt, a gain that a closed loop absorbs. Regenerate with `python3 tools/tof_angle_check.py`. In this firmware version the surface-following loop is off (`ENABLE_ADAPTATIVE_REG 0`) and the camera holds the scheduled angle; the estimate is logged over serial.

## Repository layout

| Path | What it is |
|---|---|
| [`firmware/main_board_uwb_gps`](firmware/main_board_uwb_gps) | Teensy 4.1: Pozyx positioning, UWB→GPS conversion, MAVLink, camera scheduling and trigger, SD logging |
| [`firmware/gimbal_board`](firmware/gimbal_board) | Teensy 4.0: VL53L5CX surface angle, servo, camera trigger, BNO055 attitude |
| [`cad/camera_gimbal.stl`](cad/camera_gimbal.stl) | 3D-printed part of the camera gimbal |
| [`tools`](tools) | The estimator check above, and a helper to convert the site's surveyed coordinates to decimal degrees |

## Build

1. **Arduino IDE with Teensyduino.** Main board: Teensy 4.1. Gimbal board: Teensy 4.0.
2. **Libraries** (Arduino Library Manager): Pozyx, SparkFun VL53L5CX, Adafruit BNO055 (with Adafruit Unified Sensor); `Servo` and `SD` come with Teensyduino.
3. **MAVLink headers for the main board.** Copy the generated C library into the sketch folder so that `common/mavlink.h` resolves:
   ```bash
   git clone --depth 1 https://github.com/mavlink/c_library_v2
   cp -r c_library_v2/{common,standard,minimal,*.h} firmware/main_board_uwb_gps/
   ```
4. **Site set-up** in `main_board_uwb_gps.ino`: the anchor IDs and coordinates (mm), the origin `original_lat / original_lon / original_alt` and the frame rotation `yaw_position_system`. They are left as placeholders in this public copy.
5. **ArduPilot:** set the GPS type to MAVLink (`GPS1_TYPE = 14`) and connect the main board to a telemetry port at 500 000 baud.

## Credits and license

Designed, built, programmed and flight-tested by **Mario J. Cervantes** (AIRDX Technologies). The positioning sketch started from ArduPilot's [IndoorLoiter example](https://github.com/ArduPilot/ardupilot/blob/master/Tools/Pozyx/IndoorLoiter/IndoorLoiter.ino), so this repository is released under the **GNU GPL v3.0** (see [LICENSE](LICENSE)). The CRC routine in `Functions.cpp` follows SBG Systems' reference implementation. Flight tests in France were hosted by Airstar, who let me use their hangar.
