# Phase 1 prototype

The first hardware build: a Nucleo-F411RE and an ICM-20948 breakout on a half-size breadboard,
joined by a ribbon cable. Everything in this repository up to the MEKF was developed and measured on
this setup. Photos taken 2026-12-26, before the BMP388 barometer was added.

![The Nucleo-F411RE and the ICM-20948 breadboard, seen from above](img/phase1-overview.jpg)

## What is on the bench

- **Nucleo-F411RE:** runs the firmware and the on-board ST-LINK provides flashing, debugging and the
  serial port (921600 baud) to the Mac over the one USB cable.
- **ICM-20948 breakout:** a no-name 10-pin board, on I2C1 at address 0x69. Accelerometer, gyro and
  magnetometer are sampled at 562.5 Hz (magnetometer about 98 Hz) over 400 kHz I2C.
- **Ribbon cable:** carries power and the I2C lines between the two boards.
- **Twisted red/black pair:** the IMU's INT line to D7 (PA8), twisted with a ground return. Before it
  was twisted, the line picked up about 200 false edges a second from the I2C traffic; now there are none.
- **Cable tie:** holds the ribbon cable to the breadboard so pulling it doesn't move the sensor.

## Wiring

As built for phase 1. The [README](../README.md#sensor-wiring-i2c1) always has the
current wiring; this table stays as a record of this build.

| Breakout | Nucleo | MCU |
| --- | --- | --- |
| VCC, NCS | 3V3 | |
| GND, FSYNC | GND | |
| SCL | D15 | PB8 (I2C1) |
| SDA | D14 | PB9 (I2C1) |
| INT | D7 | PA8 (EXTI8) |
| AD0 | 3V3, which sets I2C address 0x69 | |
| ACL, ADA | not connected | |

Plus a 2.0 kΩ pull-up from SDA and from SCL to 3V3, and the INT wire twisted with a ground wire.
NCS tied to 3V3 keeps the breakout in I2C mode.

![The bench from the front: the Nucleo on the left, the IMU breadboard on the right](img/phase1-bench.jpg)

## The Nucleo end

![Close-up of the Nucleo-F411RE with the ribbon cable and INT wire attached](img/phase1-nucleo.jpg)

The ribbon cable lands on the Arduino-style headers: SCL on D15 (PB8), SDA on D14 (PB9), plus 3V3 and
GND on the power header. The red wire of the twisted pair goes to D7 for INT.

## The sensor end

![Close-up of the ICM-20948 breakout on the breadboard, with the axis marks on blue tape](img/phase1-imu.jpg)

- **Mounted upside down:** the breakout sits with its labelled back facing up, so the chip's z axis
  points down. The firmware handles this with a fixed mounting rotation
  (`mount.chip_to_body` in [`calibration/icm20948.json`](../calibration/icm20948.json)); nothing had to
  be re-soldered.
- **Axis marks:** the blue tape marks the chip's axes. Chip −Y (the arrow pointing away from the
  ribbon cable) is the board's forward direction, and chip +X is its right. With z down, these make the
  forward-right-down body frame the filters use.
- **Pull-up resistors:** the two resistors beside the breakout are 2.0 kΩ pull-ups from SDA and SCL to
  3V3. The breakout's own pull-ups are too weak for 400 kHz; without these, the bus gave
  "arbitration lost" errors and had to run at 100 kHz (225 Hz sampling).
- **Unused pins:** FSYNC is tied to ground as the datasheet asks; the auxiliary I2C pins (ACL, ADA)
  are left open, since the firmware reads the magnetometer through the chip itself.

## The live view

![The first version of the viewer: the breadboard model with roll, pitch and heading and an attitude indicator](img/phase1-viewer.jpg)

The first version of `uv run tools/imu.py view` (2026-12-23) drew the breadboard in 3D from the
board's Mahony estimate, with roll, pitch, heading and an attitude indicator. It drew the forward
arrow on the model backwards (here it points at the chip rather than along body x); that was fixed
when the filter metrics were added. The current viewer is shown in [phase 2](phase2-barometer.md#the-live-view).

## What this build achieved

- 562.5 Hz sampling with no missed samples, bus errors or false interrupts over long recordings.
- Accelerometer (0.54 mg RMS residual) and magnetometer (hard and soft iron) calibration.
- Mahony and MEKF attitude filters running live on the board: 8 µs and 45 µs per update.
  See [filter-results.md](filter-results.md).

## Known limits of this build

- **Magnetic environment:** the breadboard's spring clips, the header pins and the nearby desk distort
  the field. Calibration corrects the parts that move with the sensor, but the desk's field varied
  from 44 to 66 µT between sessions, so heading is only good to several degrees here.
- **No barometer:** altitude needs one. [Phase 2](phase2-barometer.md) adds a BMP388 on the same I2C bus.
