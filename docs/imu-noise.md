# IMU noise at rest

How noisy and how stable the two IMUs are when nothing moves: the ICM-20948 and the
LSM6DSOX (with their magnetometers, the AK09916 and the LIS3MDL), side by side. This is the first
half of [phase 3](phase3-second-imu.md) step 6; the second half replays reference logs through the
filters once per IMU: [imu-comparison.md](imu-comparison.md).

## Method

- **The recording:** both IMUs logged together for hours on the untouched board
  (`imu.py record --no-decode`), so they see the same room, temperature and power.
- **Axes:** each chip's samples are rotated into the body frame (forward, right, down) by its
  measured mounting, so the columns compare like with like.
- **Allan deviation:** for each averaging time τ, how much successive τ-long averages of a sensor
  at rest differ (overlapping estimator). On a log-log plot:
  - **Slope −½:** white noise. Its level at τ = 1 s is the angle random walk (gyro) or velocity
    random walk (accelerometer), and equals the noise density the datasheets quote, read here
    over τ = 0.1–1 s.
  - **The minimum:** the bias instability, the best any averaging can pin down the bias, quoted
    as minimum / 0.664. "≤" marks a curve still falling at the end of the record.
  - **Rising again:** slow drift, from temperature or rate random walk.
- **Gaps:** samples lost to bus errors are not papered over. Averaging windows that span a gap
  are left out (`tools/noise.py`, tested on synthetic noise in `tests/python/test_noise_tool.py`).
- **Bias against temperature:** 60 s averages of each axis against the chip's own temperature,
  as a straight-line fit.
- **Datasheet values** are typical, not guaranteed: ICM-20948 gyro 15 mdps/√Hz and accelerometer
  230 µg/√Hz; LSM6DSOX 3.8 mdps/√Hz and 70 µg/√Hz (at ±2 g; the board runs it at ±4 g).

To regenerate: `uv run tools/noise.py logs/<still log>.bin`.

## Results

<!-- noise:begin -->
From `still_long.bin`, the first 60 s left out; generated 2027-01-01 by `tools/noise.py`.

**The recording**

| | ICM-20948 | LSM6DSOX |
| --- | --- | --- |
| Analysed | 6.79 h, 13,740,378 samples at 562.1 Hz | 6.79 h, 9,896,493 samples at 404.9 Hz |
| Samples lost (gaps, longest) | 0.00% (1, 146 ms) | 0.00% (1, 146 ms) |
| Chip temperature | 23.3 to 26.1 °C | 21.2 to 23.2 °C |

**Gyro** (forward / right / down axes)

| | ICM-20948 | LSM6DSOX |
| --- | --- | --- |
| White noise (mdps/√Hz) | 7.61 / 7.03 / 7.93 | 2.78 / 2.59 / 2.62 |
| Datasheet typical (mdps/√Hz) | 15.0 | 3.8 |
| Angle random walk (°/√h) | 0.457 / 0.422 / 0.476 | 0.167 / 0.155 / 0.157 |
| Bias instability (°/h) | 18.6 / 11.5 / 13.0 | 3.4 / ≤ 1.5 / 3.0 |
| …at averaging time (s) | 41 / 82 / 332 | 42 / 2154 / 42 |
| Bias drift, range of 60 s averages (°/s) | 0.0902 / 0.0260 / 0.0336 | 0.0182 / 0.0044 / 0.0307 |
| Bias against temperature (mdps/°C) | -31.2 / 0.3 / 0.9 | -8.5 / 0.7 / -11.6 |

**Accelerometer** (forward / right / down axes)

| | ICM-20948 | LSM6DSOX |
| --- | --- | --- |
| White noise (µg/√Hz) | 154 / 155 / 134 | 64 / 64 / 60 |
| Datasheet typical (µg/√Hz) | 230 | 70 |
| Velocity random walk (m/s/√h) | 0.090 / 0.091 / 0.079 | 0.038 / 0.037 / 0.035 |
| Bias instability (µg) | 157 / 154 / 145 | 48 / 47 / 48 |
| …at averaging time (s) | 41 / 41 / 32 | 17 / 21 / 26 |
| Bias drift, range of 60 s averages (mg) | 1.75 / 1.63 / 1.58 | 0.70 / 0.53 / 0.71 |
| Bias against temperature (mg/°C) | 0.114 / 0.131 / -0.273 | -0.102 / 0.027 / -0.044 |

**Magnetometer** (forward / right / down axes, calibrated)

| | AK09916 | LIS3MDL |
| --- | --- | --- |
| Rate | 98.2 Hz | 78.3 Hz |
| Noise per sample, RMS (µT) | 0.719 / 0.770 / 0.663 | 0.203 / 0.222 / 0.275 |
| Allan deviation minimum (µT) | 0.027 / 0.028 / 0.034 | 0.103 / 0.113 / 0.128 |
| Drift, range of 60 s averages (µT) | 0.48 / 0.55 / 0.51 | 1.83 / 1.82 / 1.58 |

Bias instability is the Allan deviation minimum / 0.664; ≤ marks a curve still falling at the end of the record, whose true minimum lies at longer averaging times.

![noise_adev_gyro.png](img/noise_adev_gyro.png)

![noise_adev_accel.png](img/noise_adev_accel.png)

![noise_bias_temp.png](img/noise_bias_temp.png)
<!-- noise:end -->

## Findings

From the first clean overnight log: 6.8 hours on the untouched board, both IMUs at full rate, no
samples lost until the recording was stopped, and no re-initialisations of the ICM-20948.

- **The LSM6DSOX is the better IMU on every measure at rest.** Its gyro white noise is 2.8 times
  lower than the ICM-20948's and its accelerometer's 2.4 times lower. Its gyro bias instability is
  4 to 8 times lower (1.5–3.4 °/h against 11.5–18.6 °/h), and its accelerometer's 3 times lower
  (about 48 µg against 150 µg).
- **Both chips beat their datasheets' typical white noise.** The ICM-20948's gyro measures about
  half its typical value and its accelerometer about two thirds; the LSM6DSOX's gyro about 70 %
  and its accelerometer about 90 %. The ICM-20948 runs its digital low-pass filter (about
  120 Hz), which accounts for some of its margin.
- **Temperature moves the gyro bias more than time does.** The room cooled about 1.5 °C over the
  night, with a bump of about 0.4 °C roughly every hour, probably the heating. The ICM-20948's
  forward gyro follows temperature at −31 mdps/°C, which is most of its 0.09 °/s drift and why its
  forward Allan curve turns up from about 40 s. The LSM6DSOX's down gyro (−12 mdps/°C) steps with
  the same hourly bumps. The ICM-20948 runs about 2 °C warmer than the LSM6DSOX, probably its own
  heat.
- **What the gyro drift means for the filters:** over a night the LSM6DSOX's bias moved at most
  0.03 °/s, and far less over minutes. The filters' bias states follow changes that slow easily,
  so a fixed boot bias would do for minutes, and the running estimate handles the rest.
- **The magnetometers trade short-term noise against long-term drift.** Per sample, the LIS3MDL is
  3 times quieter (about 0.2 µT against 0.7 µT). Averaged over time, the AK09916 is steadier: its
  60 s averages stayed within 0.5 µT all night, the LIS3MDL's wandered 1.6–1.8 µT. About half of
  the LIS3MDL's wander on its forward and right axes follows temperature (about 0.6 µT/°C); its
  down axis wanders as much with no link to temperature. With about 21 µT of horizontal field here,
  1.8 µT of wander is up to about 5° of heading over hours; the AK09916's 0.5 µT is about 1.5°.
  The magnetic field didn't change: the AK09916, a few centimetres away, would have seen it too.
- **The AK09916's calibration is stale:** its hard-iron offset no longer fits since the breakout
  was turned over, so it reads a 120 µT field. A wrong offset doesn't change noise or drift, so
  the comparison stands; the replacement board gets its own calibration.

**For tuning:** the MEKF's defaults are far more cautious than this LSM6DSOX needs. Its gyro noise
is 1.0e-3 rad/s/√Hz (57 mdps/√Hz), where the measured white noise is about 4.7e-5 rad/s/√Hz
(2.7 mdps/√Hz), and its bias walk of 2e-5 rad/s²/√Hz is about ten times what the overnight Allan
curves show. Lowering them trusts the gyro more and the accelerometer and magnetometer less,
which helps during motion but slows recovery from a bad bias. Any change is checked on the
reference logs with `tools/bench.py` before it goes on the board.

## Gyro range

Recorded at ±500°/s, then both IMUs were moved to a wider range after hand motion in the phase 3
reference logs reached 750°/s and clipped ([imu-comparison.md](imu-comparison.md#findings)).
Three 5-minute still logs, one per range, back to back on 2027-01-01 with the board untouched
(`tools/noise.py --skip 20`), white noise on the forward / right / down axes:

| Range | ICM-20948 (mdps/√Hz) | LSM6DSOX (mdps/√Hz) | ICM-20948 / LSM6DSOX step |
| --- | --- | --- | --- |
| ±500°/s | 7.69 / 7.05 / 7.88 | 2.93 / 2.62 / 2.61 | 15.3 / 17.5 mdps |
| ±1000°/s | 7.55 / 6.84 / 7.95 | 2.86 / 2.66 / 2.71 | 30.5 / 35.0 mdps |
| ±2000°/s | 8.66 / 7.76 / 8.18 | 5.06 / 4.19 / 2.80 | 61.0 / 70.0 mdps |

±1000°/s costs nothing measurable on either chip; at ±2000°/s the LSM6DSOX's forward and right
axes get up to 75 % noisier (its per-sample noise, 0.05°/s, is no longer much larger than the
0.07°/s step) and the ICM-20948's about 10 %. The accelerometers and bias instability didn't
change beyond the scatter of 5-minute logs. Both IMUs now run at ±1000°/s (the LSM6DSOX's reaches
1146°/s), 1.3–1.5 times the fastest motion recorded. The overnight results above are at
±500°/s.

This comparison is at rest only. How the two IMUs do in motion, through the attitude and altitude
filters, is the second half of step 6.
