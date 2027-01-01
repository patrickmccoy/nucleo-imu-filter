# Phase 3 reference logs

Both IMUs (ICM-20948 and LSM6DSOX + LIS3MDL) and the BMP388 recorded together, for
`tools/imu_compare.py`. Each starts and ends with the breadboard resting on tape marks on the desk.
`icm20948.json` and `lsm6dsox.json` are the calibrations the board had when these were recorded;
the comparison decodes the logs with them rather than with `calibration/`, so recalibrating the
board does not change results for these logs. Recorded 2027-01-01, after calibrating the
ICM-20948; the LIS3MDL's magnetometer calibration in `lsm6dsox.json` was made just after the
recordings, with nothing on the breadboard moved, because its hard-iron offset had shifted since
its previous calibration.

The board's Attitude and Altitude frames were stripped from these copies, which cuts them by
about 40 %; a replay reproduces them, and the sensor data decode exactly as from the full
recordings.

The ICM-20948 breakout's marginal connection dropped it out in every log but `ref_still`, for
10–41 % of the time; `tools/imu_compare.py` reports this and marks its results from those logs.

| Log | Motion |
| --- | --- |
| `ref_still.bin` | 30 s untouched. |
| `ref_axes.bin` | Still 5 s; tipped onto its right side, resting about 3 s; back, still 3 s; nose up, resting about 3 s; back, still 3 s; turned right flat about 90°, still 3 s, and back; still at the marks. |
| `ref_yaw90.bin` | Still 5 s; turned flat about 90° to the right, held 10 s, turned back to the marks, held. |
| `ref_freeform.bin` | Still 5 s; about 45 s of free motion in the hand; back on the marks and still 10 s. |
| `ref_lift.bin` | Still on the floor 10 s; set on a countertop 36 in (0.914 m) higher, let go 10 s; back to the floor, let go 10 s; three times in all. |
