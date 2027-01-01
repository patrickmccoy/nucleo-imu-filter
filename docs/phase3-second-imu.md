# Phase 3: second IMU (LSM6DSOX + LIS3MDL)

**Status: in progress, current build.** Steps 1–5 of the plan are done: wired, both drivers
running, both IMUs logged together, mountings measured, the second IMU calibrated. The filters run
on the LSM6DSOX and LIS3MDL for now. Step 6, comparing the two IMUs, has started. The ICM-20948
breakout has an intermittent connection that this phase works around rather than fixes; see
[ICM-20948 connection failures](#icm-20948-connection-failures). Photos taken 2026-12-31.

![The current build: the Nucleo-F411RE and the sensor breadboard with the ICM-20948, BMP388 and LSM6DSOX + LIS3MDL](img/phase3-overview.jpg)

In a 60 s log with everything running, nothing is missed and the bus has no errors: the ICM-20948
at 561 Hz (samples 1777–1785 µs apart), the LSM6DSOX at 404 Hz (2467–2480 µs), the LIS3MDL at
78 Hz and the BMP388 at 49 Hz.

Phase 3 adds a second 9-DoF sensor set to the [phase 2](phase2-barometer.md) breadboard: an
LSM6DSOX accelerometer and gyro and an LIS3MDL magnetometer on one breakout. It joins the same I2C
bus as the ICM-20948 and the BMP388. The first goal is to measure the two IMUs against each other;
whether to fuse them, switch to one, or use one to check the other is decided from those
measurements.

## The build

![The breadboard from above: the ICM-20948 breakout top right (turned right side up), the BMP388 left and the LSM6DSOX + LIS3MDL breakout bottom right, with the two 2.0 kOhm pull-ups at the top left](img/phase3-sensors.jpg)

The three sensor boards share one breadboard and one set of I2C wires. The ICM-20948 breakout
now sits right side up, and the LSM6DSOX + LIS3MDL breakout sits below it with its X axis
forward. The wires to the Nucleo are bundled and tied, so pulling on the cable doesn't tug at
the breadboard.

![The Nucleo-F411RE end: I2C on D14 and D15, the ICM-20948's data-ready on D7, the LSM6DSOX's on D6, and power from 3V3 and GND](img/phase3-nucleo.jpg)

## The new IMU board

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

## Wiring as built

| Breakout | Connects to |
| --- | --- |
| VIN | 3V3 (the board has its own regulator) |
| GND | GND |
| SCL | SCL (D15, PB8) |
| SDA | SDA (D14, PB9) |
| INT1 (LSM6DSOX data-ready) | D6 (PB10, EXTI10), twisted with a ground wire |
| ADM jumper (back) | closed: LIS3MDL SA1 high, address 0x1E |
| Everything else | not connected |

The ICM-20948's FSYNC pin went back to GND during the same rework (it was left floating at first).

- **Interrupt:** the LSM6DSOX's data-ready goes to INT1, the chip's usual pin for it (INT2 would
  work too, with a different register). PB10 is on its own interrupt line, separate from the
  ICM-20948's PA8. The LIS3MDL is polled, so INTM and DRDY stay unconnected; DRDY can go to a
  spare pin later if polling proves too coarse.
- **Pull-ups:** the board's own pull-ups sit in parallel with the 2.0 kΩ ones; the combined value
  stays within spec at 400 kHz.
- **Mounting:** flat on the breadboard next to the ICM-20948, its X axis forward and Z up. The
  ICM-20948 was turned right side up at the same time (it sat upside down in phases 1 and 2), so
  its mounting, and its magnetometer calibration, have to be measured again.
- **Bus time:** the ICM-20948 uses about 34% of the bus; the LSM6DSOX (0.4 ms per read at 405 Hz)
  and the LIS3MDL add about 18%.

## Bring-up findings

- **INT1 is the LSM6DSOX's data-ready pin**, as on the Adafruit board: it pulses at the sample
  rate. The chip's clock runs 2.6% slow, so "416 Hz" is 405 Hz here; the samples carry the
  Nucleo's timestamps, so nothing depends on the nominal rate.
- **The ICM-20948 delays its data-ready pulse while the bus is busy**, even with traffic for
  another chip. With the two IMUs reading independently, about one ICM-20948 sample in five came
  late by up to 0.4 ms (one LSM6DSOX read), and its timestamps spread from 1777–1781 µs apart to
  1385–2170 µs. A busy-wait of the same length in place of the read changed nothing; only bus
  traffic did, and grounding FSYNC later changed nothing (1387–2175 µs with the windows turned
  off). The fix is a bus window: the sensor task signals after its own transfers for each sample,
  and the second IMU's task (one priority above it, so it starts at once) reads in the rest of that
  period if the transfers fit before the next ICM-20948 sample. It checks the room by the clock
  when a sample arrives, not only when a window opens: waiting for the next window every time
  delayed some samples past the next one, and lost 1–3 a second once the LIS3MDL answered every
  poll. The room needed is 0.45 ms, or 0.75 ms on the samples that also poll the LIS3MDL. When
  no window has opened for two ICM-20948 periods (that IMU has stopped), the second IMU reads at
  once instead of waiting; before, a failing ICM-20948 cost it up to 300 samples a second.
- **The LIS3MDL's address pin floats on this clone.** Most polls at 0x1C got no acknowledge; every
  time, the chip answered at 0x1E instead. The Adafruit board ties SA1 low through a resistor
  (closing the ADM jumper ties it high); this board evidently lacks the resistor. The driver now
  follows the address (on a NACK it tries the other once), which brings it from 27 Hz to about
  79 Hz, with an occasional error when the pin changes mid-transfer. Closing the ADM jumper ties
  SA1 high: the chip now answers only at 0x1E, with no errors. The driver still follows the
  address, for a board without the fix.

## Mountings

Measured with `cal mount` from one recording (level, nose up about 37°, level, right side down
about 38°, level), held by hand:

| Chip | Forward | Right | Down | Fitted mounting off the axes |
| --- | --- | --- | --- | --- |
| ICM-20948 | −Y | −X | −Z | 2.5° |
| LSM6DSOX | +X | −Y | −Z | 0.9° |

Both chips now face up, but they are not parallel: the ICM-20948 is turned 90° from the
LSM6DSOX, its −Y axis forward rather than its +X. Once their axes are mapped, the two sit 2.7°
from parallel, about what a hand-placed breakout on a breadboard gives. The firmware uses the
axis-aligned mountings; the fitted ones are kept in the calibration files.

The same recording showed a **marginal connection at the ICM-20948**: while the board was
handled, it had 1,985 bus errors and 75 corrupt samples (a byte read as zero), while the
LSM6DSOX and BMP388 on the same wires had none, and at rest it was clean again. The fault is
between the shared bus and the ICM-20948's own pins. `cal mount` reads a pose from the median
of each still stretch, so those samples did not shift it. The rest of that story is in the next
section.

## ICM-20948 connection failures

Flipping the ICM-20948 breakout right side up meant desoldering and resoldering its header. Since
then its connection to the bus has been intermittent. The other three chips on the same wires
have had no errors throughout, so the fault is at the ICM-20948 breakout itself.

### What was seen

| When | What happened |
| --- | --- |
| Mounting recording, board held by hand | 1,985 bus errors and 75 corrupt samples (a byte read as zero) in 40 s; both IMUs lost samples while it failed |
| Wiggle test, after reflowing its joints | Only pressing and rocking the breakout caused errors (163 in 5 s, rate down to 511 Hz, gaps up to 10.7 ms). Its six wires and lifting the whole breadboard caused none |
| After the wiggle test | The MEKF's z gyro bias estimate sat at −0.50°/s, from corrupt samples that had reached the filters |
| Press test, after reseating it | Missing from the bus for the first 20 s, hands off (no acknowledge on 20 init attempts), then bursts of 18–147 errors a second and another dropout |
| About 80 minutes untouched | Data-ready pulses stopped altogether; the firmware waited for ever, and logging stopped with it |
| First long still log | Delivered every 4th sample (141 Hz instead of 562 Hz) with about 2 bus errors a second for 20 minutes, until a 106-error burst restored the full rate. The LSM6DSOX, reading in the ICM-20948's bus windows, got only 275 of its 405 samples a second |
| 30 s untouched, later | Bursts of 5–56 bus errors a second between clean stretches |
| Phase 3 reference logs, held by the breadboard's edges | Dropped out in all four motion logs, for 10–41 % of the time and up to 15 s at once; the LSM6DSOX lost at most 1.2 %, in gaps of 10 ms or less |
| After 3.7 hours running | The magnetometer reported 187 samples a second instead of 100: each sample arrived twice, 1.8 ms apart, the first with only X updated. A board reset, or a re-initialisation of the chip, restored 100 Hz |

The pattern points to a header pin or joint that only just makes contact: it fails when the
breakout is pressed, and sometimes on its own. Why it once settled at a quarter rate isn't known
for certain, and the same goes for the torn magnetometer reads. A corrupted transfer that changed
one of the chip's settings would explain both, but the log doesn't record the chip's registers.

### How the firmware deals with it

The breakout stays in place for now. The firmware is built so that a failing ICM-20948 can't
corrupt the results or stop the rest of the system:

- **Filters on the LSM6DSOX.** The attitude and altitude filters run in their own task, fed by
  the LSM6DSOX and LIS3MDL (`fusion_task::kSource`), so they keep running when the ICM-20948
  drops out.
- **Plausibility check on samples.** Samples from either IMU with an impossible jump in
  temperature, acceleration or rotation, or with status bits that always read 0, are rejected
  before they are logged or reach the filters, and counted (`src/sample_check.hpp`). This stops
  corrupt samples from pushing a false gyro bias into the filters again.
- **Re-initialising it.** The firmware resets and reconfigures the ICM-20948, and says so on the
  console, after 10 read errors in a row, 1 s without a data-ready pulse, a second with under
  90 % of its samples, or a second with more than 110 magnetometer samples. A forced 0.3 s stall took one re-initialisation and was back at 562 Hz
  within 2 s.
- **The second IMU doesn't wait for it.** The LSM6DSOX reads in the ICM-20948's bus windows,
  but when no window has opened for two ICM-20948 periods it reads at once. A failing
  ICM-20948 used to cost it up to 306 samples a second; in the next wiggle test it lost at most
  25.
- **The analysis allows for gaps.** `tools/noise.py` leaves out averaging windows that span lost
  samples, and warns when either IMU lost more than 1 % of its samples or ran off its nominal
  rate.

### The fix

A replacement, Adafruit's ICM-20948 board (product 4554), is on order. Its STEMMA QT connectors
let it, the BMP388 and the LSM6DSOX + LIS3MDL board share one chain of cables, with only the two
data-ready wires run separately. When it arrives it gets its mounting measured with `cal mount`
and its accelerometer and magnetometer calibrated. Until then the current ICM-20948 stays
uncalibrated, and its noise results are provisional.

## Plan

1. **Wire and scan.** Done: both chips answer at their addresses in the boot scan.
2. **Drivers.** Done: LSM6DSOX at ±4 g, ±500°/s (±1000°/s since step 7) and 416 Hz nominal with pulsed data-ready on INT1;
   LIS3MDL polled every 4th sample at 80 Hz, ultra-high-performance, ±4 gauss. Each with its own
   timestamps, error counters and health line, like the ICM-20948.
3. **Logging.** Done: log format 7 adds Imu2, Mag2, Info2 and Stats2 frames (older logs still
   decode); `decode` writes `_imu2.csv` and `_mag2.csv` in the chip's axes.
4. **Mountings, measured.** Done: `cal mount` on one recording (level, nose up, right side down)
   gives each chip's forward, right and down axes from gravity, for both IMUs at once (see
   [Mountings](#mountings)).
5. **Calibration.** Boot gyro bias (done), the six-position accelerometer calibration and the
   magnetometer ellipsoid fit for the new sensors: `cal accel --sensor lsm` and
   `cal mag --sensor lsm`, into `calibration/lsm6dsox.json`. The magnetometer fit checks the dip
   angle against the LSM6DSOX's gravity, which confirms the LIS3MDL shares its axes. Done for
   the second IMU: accelerometer residual 2.0 mg RMS over 9 poses (bias under 0.12 m/s², scale
   within 1.2 %); magnetometer field 48.0 µT with a 1.63 % spread after the fit and the dip
   angle within 1.8° across orientations (19 of 26 directions covered). The ICM-20948's fit
   before the flip gave 47.9 µT and a 63.6° dip, against 63.4° here, so the two magnetometers
   agree. At rest on the desk afterwards the LSM6DSOX reads |a| 9.80 m/s² and the LIS3MDL
   52.7 µT, the desk's own distortion. Both
   magnetometers share the breadboard's iron, so both are calibrated in place. The ICM-20948's
   calibration waits for its replacement (see below).
6. **Comparison.** Noise and bias stability at rest (a long still log and Allan deviation), bias
   against temperature, then new reference logs with both sensors running, replayed through the
   attitude and altitude benchmarks once per IMU. Results go on a page next to
   [filter-results.md](filter-results.md). The noise half has its page,
   [imu-noise.md](imu-noise.md), and `tools/noise.py`. The first attempt at its long still log
   was spoiled by the ICM-20948's connection (see
   [ICM-20948 connection failures](#icm-20948-connection-failures)). The overnight log that
   followed was clean for 6.8 hours: the LSM6DSOX has 2.4–2.8 times less white noise and 3–8
   times better bias stability than the ICM-20948, while the AK09916 holds its field better over
   hours than the LIS3MDL. The replays through the filters, once per IMU, go on
   [imu-comparison.md](imu-comparison.md), from `tools/imu_compare.py` and a new set of reference
   logs with both IMUs (`data/reference/phase3`), after calibrating the ICM-20948 and
   recalibrating the LIS3MDL, whose hard-iron offset had moved. The ICM-20948 dropped out in every
   motion log, so only the LSM6DSOX's motion results stand: tilt within 0.06° RMS after motion, a
   ~90° turn measured as 89.0–89.5°, and lifts within 0.025 m RMS. The MEKF locked itself out of
   the magnetometer after fast motion; that is fixed in `imu-fusion`. Both gyros saturated at
   ±500°/s in free motion; both now run at ±1000°/s, which measured no noisier at rest
   ([imu-noise.md](imu-noise.md#gyro-range)). The comparison is rerun on the replacement ICM-20948.
7. **Decide how to use it.** For now the filters run on the LSM6DSOX and LIS3MDL
   (`fusion_task::kSource`), since the ICM-20948 drops off the bus when handled and its calibration
   is stale. The filters moved into their own task, so either IMU can feed them; a 10 s log
   replayed on the Mac from the LSM6DSOX's samples matched the board to 0.01° in tilt and Mahony's
   yaw, and the MEKF's yaw to 0.2° while the replay's cold start was still settling. The barometer
   then got its own task, reading in the ICM-20948's bus windows while that chip samples and at
   once when it doesn't, and the firmware now runs and logs with any sensor missing; tested with
   the ICM-20948 made unreachable, height, both filters and the log carried on from the other
   chips. That lets the breadboard be rewired for the STEMMA QT replacement before it arrives.
   Options once both IMUs are healthy:
   - **Pick one** if one sensor is clearly better.
   - **Virtual IMU:** a weighted average of both, after rotating into the body frame and resampling
     onto the ICM-20948's sample times (the chips run on different clocks and rates). It feeds the
     existing filters unchanged; with two similar sensors the noise drops by up to about 30%.
   - **Redundancy:** compare the two, and drop a sensor that disagrees, saturates or stops
     responding.
   - The two magnetometers are a separate choice, made the same way.

Steps 1–6 are needed whatever step 7 decides, and the filters don't change until step 7.

## Open questions

- Whether the LIS3MDL is better than the ICM-20948's magnetometer on this breadboard.
