# IMU noise at rest

How noisy and how stable the two IMUs are when nothing moves: the ICM-20948 and the
LSM6DSOX (with their magnetometers, the AK09916 and the LIS3MDL), side by side. This is the first
half of [phase 3](phase3-second-imu.md) step 6; the second half replays reference logs through the
filters once per IMU, next to [filter-results.md](filter-results.md).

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
Not yet recorded.
<!-- noise:end -->
