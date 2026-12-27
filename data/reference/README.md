# Reference logs

## Attitude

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

## Altitude

Recorded 2026-12-26 with the BMP388 added (log protocol 5: IMU, magnetometer and 50 Hz barometer).
The board's Attitude frames were stripped from these copies to halve their size; a replay
reproduces them, and the full recordings stay outside the repository. The same calibration applies.

| Log | Length | Motion | Truth |
| --- | --- | --- | --- |
| `ref_baro_still.bin` | 305 s | Untouched on the desk. | Height constant. |
| `ref_lift.bin` | 103 s | Still on the floor 10 s; lifted onto a countertop and held about 10 s; back to the floor; three times in all, ending on the floor. | Countertop 36 in (0.914 m) above the floor. |
| `ref_stairs.bin` | 124 s | Carried with the laptop: still at the bottom about 10 s, up the flight, held at the top, back down; twice, ending still at the bottom. | 13 risers of 7.75 in: 2.559 m. |

What the barometer alone shows in these logs, with height from the hypsometric equation and the
BMP388's own temperature:

- **Noise:** 0.20 m per 50 Hz sample.
- **Indoor pressure wander:** in `ref_baro_still`, 1 s averages wander 1.5 m peak to peak over five
  minutes (0.4 m standard deviation) with the board untouched, ending 0.86 m below the start. Room
  pressure, not sensor noise: it dominates the barometer's error beyond a few seconds.
- **Height steps:** the lifts measure 0.84 m on average (−8 %), the stair trips 2.51 m (−2 %), each
  with the ±0.2 m wander above.
- **Temperature matters:** the standard-atmosphere formula assumes about 5 °C air at this
  elevation; the room was 23 °C. With it, every height comes out 6–7 % short (lifts 0.79 m, stairs
  2.36 m).
