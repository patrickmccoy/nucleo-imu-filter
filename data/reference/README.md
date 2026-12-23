# Reference logs

Recordings from the ICM-20948 on the breadboard (2026-12-23, 562.5 Hz IMU, ~98 Hz magnetometer,
log protocol v1), used by `tools/bench.py` to compare attitude filters. Each starts and ends with
the board resting on tape marks on the desk, forward (body x) pointing roughly south-southwest.

| Log | Length | Motion |
| --- | --- | --- |
| `ref_still.bin` | 32 s | Untouched. |
| `ref_axes.bin` | 48 s | Still 5 s; roll right side down to about 90° and back; nose up to about 90° and back; turn right flat and back; still at the marks. |
| `ref_yaw90.bin` | 32 s | Still 5 s; turn flat about 90° to the right, hold 10 s, turn back to the marks, hold. |
| `ref_freeform.bin` | 63 s | Still 5 s; about 45 s of free motion in the hand; set back on the marks and held still. |

`calibration.json` is the calibration the board had when these were recorded. The benchmark
decodes the logs with it rather than with `calibration/icm20948.json`, so recalibrating the board
does not change results for these logs.

There is no external truth, so the benchmark scores what can be known: the board returned to
where it started, gravity measured while it is still, and the turn angles above (set by hand,
so roughly).
