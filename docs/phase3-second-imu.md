# Phase 3: second IMU (LSM6DSOX + LIS3MDL)

**Status: planned.** The board is on hand and photographed; it is not wired yet.

Phase 3 adds a second 9-DoF sensor set to the [phase 2](phase2-barometer.md) breadboard: an
LSM6DSOX accelerometer and gyro and an LIS3MDL magnetometer on one breakout. It joins the same I2C
bus as the ICM-20948 and the BMP388. The first goal is to measure the two IMUs against each other;
whether to fuse them, switch to one, or use one to check the other is decided from those
measurements.

## The board

![The LSM6DSOX + LIS3MDL breakout from the front, with its axis marks and pin labels](img/phase3-imu-front.jpg)

A clone of Adafruit's LSM6DSOX + LIS3MDL 9-DoF breakout: the same layout, with small differences in
the silkscreen.

- **Axes:** marked on the front: X to the right, Y toward the top header, Z out of the board.
- **Headers:** the bottom row is VIN, 3Vo, GND, SCL, SDA and INT2; the top row is INT1, INTM and
  DRDY. On the Adafruit layout this board copies, INT1 and INT2 are the LSM6DSOX's two interrupt
  pins, and INTM and DRDY are the LIS3MDL's interrupt and data-ready outputs. Confirm INT1 with the
  firmware before relying on it: it should pulse at the LSM6DSOX's sample rate.
- **STEMMA QT / Qwiic connectors** on both sides; not used here.

![The back of the breakout: sensor ranges, the I2C addresses 0x1C/0x6A and the ADM and ADAG address jumpers](img/phase3-imu-back.jpg)

- **Addresses:** 0x6A (LSM6DSOX) and 0x1C (LIS3MDL), as printed on the back. The ADAG and ADM
  solder jumpers move them to 0x6B and 0x1E. Neither pair clashes with the ICM-20948 (0x69), its
  magnetometer (0x0C, behind the ICM) or the BMP388 (0x77), and the boot scan already recognizes
  both chips.
- **Ranges** (back): accelerometer ±2–16 g, gyro ±125–2000°/s, magnetometer ±4–16 gauss.

## Planned wiring

| Breakout | Connects to |
| --- | --- |
| VIN | 3V3 (the board has its own regulator) |
| GND | GND |
| SCL | SCL (D15, PB8) |
| SDA | SDA (D14, PB9) |
| INT1 (LSM6DSOX data-ready) | D6 (PB10, EXTI10), twisted with a ground wire |
| Everything else | not connected |

- **Interrupt:** the LSM6DSOX's data-ready goes to INT1, the chip's usual pin for it (INT2 would
  work too, with a different register). PB10 is on its own interrupt line, separate from the
  ICM-20948's PA8. The LIS3MDL is polled, so INTM and DRDY stay unconnected; DRDY can go to a
  spare pin later if polling proves too coarse.
- **Pull-ups:** the board's own pull-ups sit in parallel with the 2.0 kΩ ones; the combined value
  stays within spec at 400 kHz.
- **Mounting:** flat and rigid on the breadboard, close to the ICM-20948. Any orientation works, as
  long as it never moves relative to the ICM-20948 afterwards.
- **Bus time:** the ICM-20948 uses about 34% of the bus now; the LSM6DSOX at 416 Hz plus the
  LIS3MDL at about 80 Hz add roughly 15–20%. If that gets tight, the LSM6DSOX can move to SPI.

## Plan

1. **Wire and scan.** Both chips answer at their addresses in the boot scan.
2. **Drivers.** LSM6DSOX at ±4 g, ±500°/s and 416 Hz with data-ready on the interrupt pin;
   LIS3MDL polled at about 80 Hz. Each with its own timestamps and error counters, like the
   ICM-20948.
3. **Logging.** Log format 7 tags each IMU and magnetometer sample with its sensor; `decode` writes
   separate CSVs per sensor.
4. **Mounting rotation, measured.** Turn the breadboard through all three axes and fit the rotation
   that maps the new gyro onto the ICM-20948's. That gives the new sensor's chip-to-body rotation
   directly; the two accelerometers agreeing on gravity checks it.
5. **Calibration.** Boot gyro bias, the six-position accelerometer calibration and the magnetometer
   ellipsoid fit for the new sensors, with a `--sensor` option on `cal` and one calibration file per
   sensor. Both magnetometers share the breadboard's iron, so both are calibrated in place.
6. **Comparison.** Noise and bias stability at rest (a long still log and Allan deviation), bias
   against temperature, then new reference logs with both sensors running, replayed through the
   attitude and altitude benchmarks once per IMU. Results go on a page next to
   [filter-results.md](filter-results.md).
7. **Decide how to use it.**
   - **Pick one** if one sensor is clearly better.
   - **Virtual IMU:** a weighted average of both, after rotating into the body frame and resampling
     onto the ICM-20948's sample times (the chips run on different clocks and rates). It feeds the
     existing filters unchanged; with two similar sensors the noise drops by up to about 30%.
   - **Redundancy:** compare the two, and drop a sensor that disagrees, saturates or stops
     responding.
   - The two magnetometers are a separate choice, made the same way.

Steps 1–6 are needed whatever step 7 decides, and the filters don't change until step 7.

## Open questions

- Where it sits on the breadboard and which way its axes face, once mounted.
- Whether the LIS3MDL is better than the ICM-20948's magnetometer on this breadboard.
