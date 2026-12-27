# Phase 2: barometer and altitude

The second build adds an Adafruit BMP388 barometer next to the ICM-20948, on the same breadboard and
the same I2C wires. Phase 2 also brought the MEKF attitude filter, the live 3D view in the browser
and the vertical Kalman filter for height and vertical speed, all running on the board. Photos and
screenshots taken 2026-12-27.

![The Nucleo-F411RE and the sensor breadboard, seen from above](img/phase2-overview.jpg)

## What is on the bench

- **Nucleo-F411RE:** unchanged from [phase 1](phase1-prototype.md). It runs both attitude filters
  and the vertical filter, and streams everything to the Mac over the ST-LINK's serial port.
- **ICM-20948 breakout:** unchanged: upside down, address 0x69, 562.5 Hz on its INT pin.
- **Adafruit BMP388:** left of the ICM-20948, address 0x77 (the board pulls SDO high). It measures
  pressure and temperature at 50 Hz; the firmware reads it on every 9th IMU sample.
- **Ribbon cable and twisted INT pair:** as in phase 1. The BMP388 needs no wires of its own to the
  Nucleo; it joins the I2C lines on the breadboard.

## Wiring

As built for phase 2. The [README](../README.md#sensor-wiring-i2c1) always has the current wiring;
this table stays as a record of this build.

**ICM-20948 breakout**, as in phase 1:

| Breakout | Nucleo | MCU |
| --- | --- | --- |
| VCC, NCS | 3V3 | |
| GND, FSYNC | GND | |
| SCL | D15 | PB8 (I2C1) |
| SDA | D14 | PB9 (I2C1) |
| INT | D7 | PA8 (EXTI8) |
| AD0 | 3V3, which sets I2C address 0x69 | |
| ACL, ADA | not connected | |

**Adafruit BMP388:**

| BMP388 board | Connects to |
| --- | --- |
| VIN | 3V3 (the board has its own regulator) |
| GND | GND |
| SCK | SCL (D15, PB8) |
| SDI | SDA (D14, PB9) |
| SDO, CS, INT, 3Vo | not connected; the board pulls SDO high, so the address is 0x77 |

Plus the 2.0 kΩ pull-ups from SDA and SCL to 3V3 and the INT wire twisted with a ground wire, as in
phase 1. The BMP388 board's own pull-ups sit in parallel with them; the bus still runs at 400 kHz
with no errors.

## The sensor end

![Close-up of the breadboard: the BMP388 on the left, the upside-down ICM-20948 on the right, the pull-ups at the top right and the axis marks on blue tape](img/phase2-sensors.jpg)

- **BMP388 (left):** its blue and white wires join the ICM-20948's SDA and SCL rows; red and black
  take 3V3 and ground from the rails.
- **ICM-20948 (right):** still upside down, with the blue tape marking forward (chip −Y) and right
  (chip +X), so the body frame and calibration from phase 1 still apply.
- **Pull-ups:** the two 2.0 kΩ resistors at the top right.

## The live view

`uv run tools/imu.py view` draws the board in 3D from its own estimate. Since the
[first version](phase1-prototype.md#the-live-view) it has gained live filter metrics for both
attitude filters, the MEKF's uncertainties and, in this phase, a height panel:

![The phase 2 viewer at rest: MEKF attitude, filter metrics for Mahony and the MEKF, and the height panel showing "at rest, held"](img/phase2-viewer-rest.jpg)

At rest, the height panel shows the height held while the reference pressure has moved by 3 m since
boot: before rest detection, that drift would have shown up as height.

![The phase 2 viewer while the board is turned over: roll 125°, the height panel showing "moving" and the strip chart following the move](img/phase2-viewer-moving.jpg)

While the board is moved, Mahony's estimate is drawn as a translucent model beside the MEKF's, and
the strip chart shows the last 30 s of height.

## What this build achieved

- **Attitude:** Mahony and the MEKF side by side on every sample (8 µs and 45 µs per update). The
  MEKF matches Mahony's tilt (0.02° against 0.04° RMS after the axis rotations), recovers its
  heading faster after motion and reports its own uncertainty.
  See [filter-results.md](filter-results.md).
- **Barometer:** 49 Hz with no errors; 0.2 m of noise per reading, 0.036 m for 1 s averages.
- **Height and vertical speed:** the vertical Kalman filter on the MEKF's attitude, 8 µs per IMU
  sample. Against measured heights, a 0.914 m lift reads 0.884 m and a 2.559 m flight of stairs
  2.539 m, with no lag; holds are steady to 5 mm.
  See [altitude-results.md](altitude-results.md).
- **Rest detection:** left still overnight, the first version of the vertical filter followed the
  weather to +71 m. It now holds the height at rest and moves the reference pressure instead:
  0.00 m of drift over 5 minutes on the reference log, 0.04 m over a simulated night.
- **About 3.5% of the CPU** for all three filters, with the IMU still at 562.5 Hz and nothing missed.

## Known limits of this build

- **Magnetic environment:** unchanged from phase 1. The field on the desk still varies between
  sessions, so heading is only good to several degrees here.
- **Constant-speed travel:** smooth travel at constant speed with no rotation (an elevator) looks
  like rest to the vertical filter, so that height change would be read as weather.
- **Absolute altitude:** heights are relative to where the board started. Height above sea level
  would need a reference pressure from a nearby weather station.
- **One IMU:** every result depends on the ICM-20948 alone. [Phase 3](phase3-second-imu.md) adds an
  LSM6DSOX + LIS3MDL to compare against it.
