# nucleo-imu-filter

[![CI](https://github.com/patrickmccoy/nucleo-imu-filter/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/patrickmccoy/nucleo-imu-filter/actions/workflows/ci.yml)

Real-time attitude and altitude estimator using a raw 9-DoF IMU on a Nucleo-F411RE board.

Firmware is C++20 on FreeRTOS, built with CMake + the Arm GNU Toolchain and flashed/debugged with OpenOCD
through the on-board ST-LINK. Peripherals are driven at register level through the CMSIS device headers (no HAL).

![The current build: the Nucleo-F411RE and a breadboard with the ICM-20948 and LSM6DSOX + LIS3MDL IMUs and the BMP388 barometer](docs/img/phase3-overview.jpg)

Build phases, each with photos, its as-built wiring and results:

1. [Phase 1 prototype](docs/phase1-prototype.md): Nucleo-F411RE and ICM-20948; calibration, the
   Mahony filter and the MEKF.
2. [Phase 2: barometer and altitude](docs/phase2-barometer.md): BMP388, the vertical Kalman filter
   with rest detection, and the live 3D view.
3. [Phase 3: second IMU](docs/phase3-second-imu.md): LSM6DSOX + LIS3MDL, to compare against the
   ICM-20948, and how the firmware copes with the ICM-20948 breakout's failing connection.
   **Current build.**

Next: [plan for phases 4-10](docs/plan-h723-f303k8.md), a NUCLEO-H723ZG fusion hub and two
NUCLEO-F303K8 sensor nodes on a CAN bus, with time synchronization and fault detection.

## Toolchain setup (macOS)

```sh
brew install cmake ninja openocd uv
brew install --cask gcc-arm-embedded   # Arm GNU Toolchain (includes newlib + gdb); asks for sudo
git submodule update --init
```

`uv` runs the host tool `tools/imu.py` and installs its Python packages (pyserial, numpy) on first use.

The toolchain file finds `arm-none-eabi-gcc` on `PATH`, in `$ARM_TOOLCHAIN_DIR/bin`, or under
`/Applications/ArmGNUToolchain/*/arm-none-eabi/bin`.

## Build, flash, monitor

```sh
cmake --preset debug                 # or: release
cmake --build --preset debug         # -> build/debug/nucleo-imu-filter.{elf,hex,bin,map}
cmake --build --preset debug --target flash
uv run tools/imu.py monitor          # serial console at 921600 baud; Ctrl-C quits
```

The serial port runs at 921600 baud. macOS `screen` may refuse that rate; `tools/imu.py monitor`,
`tio` or `picocom` handle it. Output is queued in a 4 KiB ring buffer and sent by DMA, so a print returns in
microseconds; lines that do not fit are dropped whole and counted. LD2 (PA5) blinks at 1 Hz and a
heartbeat line appears every 10 s.

Commands typed into the console: `help`, `log on [SECONDS]`, `log off`, `cal gyro`.

## Sensor wiring (I2C1)

### ICM-20948 breakout (IMU)

| Breakout | Nucleo | MCU |
| --- | --- | --- |
| VCC, NCS | 3V3 | |
| GND, FSYNC | GND | |
| SCL | D15 | PB8 (I2C1) |
| SDA | D14 | PB9 (I2C1) |
| INT | D7 | PA8 (EXTI8) |
| AD0 | 3V3, which sets I2C address 0x69 | |

Add a 2.0–4.7 kΩ pull-up from SDA and from SCL to 3V3, and twist the INT wire with a ground wire.

### Adafruit BMP388 (barometer)

On the same breadboard and the same SCL/SDA lines as the ICM-20948.

| BMP388 board | Connects to |
| --- | --- |
| VIN | 3V3 (the board has its own regulator) |
| GND | GND |
| SCK | SCL (D15, PB8) |
| SDI | SDA (D14, PB9) |
| SDO, CS, INT, 3Vo | not connected; the board pulls SDO high, so the address is 0x77 (0x76 with SDO to GND) |

### LSM6DSOX + LIS3MDL breakout (second IMU)

A clone of Adafruit's 9-DoF board, on the same SCL/SDA lines.

| Breakout | Connects to |
| --- | --- |
| VIN | 3V3 |
| GND | GND |
| SCL | SCL (D15, PB8) |
| SDA | SDA (D14, PB9) |
| INT1 (LSM6DSOX data-ready) | D6 (PB10, EXTI10), twisted with a ground wire |
| INT2, INTM, DRDY, 3Vo | not connected |
| ADM jumper (back) | closed: LIS3MDL at 0x1E |

The LSM6DSOX answers at 0x6A. The ADM jumper on the back is closed, which ties the LIS3MDL's
address pin (SA1) high: 0x1E. This clone leaves SA1 floating otherwise, so the chip answers at
0x1C or 0x1E from one transfer to the next; the driver copes (the `-- imu2` line then says
"LIS3MDL address changing"), but loses samples (see [phase 3](docs/phase3-second-imu.md)).

Each build phase keeps its own as-built wiring and photos: [phase 1](docs/phase1-prototype.md),
[phase 2](docs/phase2-barometer.md), [phase 3](docs/phase3-second-imu.md) (this wiring).

The firmware scans I2C1 at boot, then samples the ICM-20948 at 562.5 Hz over 400 kHz I2C on its
data-ready interrupt and prints accel, gyro and magnetometer readings at 10 Hz plus a timing and
health line every second. The breakout's own pull-ups are too weak for 400 kHz; without the extra
resistors, set `kFastBus = false` in `src/sensor_task.cpp` for 100 kHz and 225 Hz. An untwisted INT
wire picks up false edges from the I2C lines; they are filtered and counted as `INT glitches`.
If the data-ready pulses stop for 1 s, it delivers under 90 % of its samples in a second, or its
magnetometer reports more than 110 samples a second (the AK09916 makes 100; more means torn
reads), the firmware resets and reconfigures the ICM-20948 and says so on the console. The current breakout
has been seen to stop on its own, and to drop to a quarter of its rate amid bus errors (see
[phase 3](docs/phase3-second-imu.md#icm-20948-connection-failures)).

Both IMUs' samples pass a plausibility check (`src/sample_check.hpp`) before they are logged or
reach the filters and the gyro bias estimate; rejected samples are counted as `rejected`. A
sample is rejected when its temperature jumps (more than 2 °C on the ICM-20948, whose readings
step by up to 0.8 °C, and 0.5 °C on the LSM6DSOX), when accel or gyro steps further than hand-held
motion does from one sample to the next (8 m/s², 100°/s) unless the readings stay there for 4
samples, or, on the ICM-20948, when the magnetometer status bytes in its burst have bits set that
always read 0. A marginal ICM-20948 contact produced such samples; the LSM6DSOX's gyro produces
a few at power-up.

The second IMU has its own task: the LSM6DSOX at 416 Hz nominal (405 Hz on this chip's clock) on
its INT1 interrupt, ±4 g and ±1000°/s, and the LIS3MDL polled every 4th sample, 80 Hz, ±4 gauss.
Its samples are logged (`decode` writes `_imu2.csv` and `_mag2.csv`, in its chip axes) but not
fused yet, and it prints an `imu2` reading and a `-- imu2` health line once a second. It reads only
in a bus window (`src/bus_window.cpp`): the ICM-20948 holds back its data-ready pulse while the bus
carries traffic, even for another chip, which put up to 0.4 ms of error into its timestamps when the
two IMUs read independently. The sensor task opens the window after its own transfers for each
sample, and the other readers (the second IMU's task, one priority above it, and the barometer's)
use what is left of that period: each claims its bus time (0.45 ms for an LSM6DSOX sample, 0.75 ms
with a LIS3MDL poll, 0.3 ms for the barometer) after the claims already made, at once if it fits
before the next edge, otherwise in the next window. When the ICM-20948 isn't sampling there are no
windows and they read at once.

The BMP388 runs at 50 Hz (pressure oversampling x8, temperature x1, its IIR filter off) and has its
own task (`src/baro_task.cpp`), which polls it every 10 ms, so each measurement is picked up at most
10 ms after it completes. Pressure
and temperature are compensated with the chip's factory calibration. Once a second the console
prints a `-- baro` line: pressure, temperature, pressure altitude (standard atmosphere, so it moves
with the weather), and the noise of the last second's samples. At rest on
the desk the noise is about 2 Pa, or 0.2 m per sample. The firmware runs without the barometer if it
isn't found, and looks for it again every 5 s.

Every sensor is optional. Without the ICM-20948 the sensor task tries it once a second (reporting the
first failure, then one in 30) and keeps the log's Info and Stats frames going with no IMU in them
(log protocol 10), so the LSM6DSOX, LIS3MDL and BMP388 still log, filter and give height.

## Attitude

The firmware runs two attitude filters from `third_party/imu-fusion` (a submodule; `git submodule
update --init` fetches it) side by side on every sample of one IMU, starting once that IMU's boot
gyro bias is measured (or after 10 s without one): the Mahony filter and the MEKF (multiplicative extended Kalman filter), so they can be
compared live. The console shows each one's roll, pitch and yaw at 10 Hz (`att mahony`, `att mekf`;
yaw is the magnetic heading of the board's forward axis, and the MEKF line adds its 1σ tilt and
heading uncertainty), plus the calibrated sensor readings and each filter's cost once a second. In
the Release build Mahony takes about 8 µs per update and the MEKF 50 µs (2% of the CPU at the
LSM6DSOX's 405 Hz).

The filters run in their own task (`src/fusion_task.cpp`, priority 3, below both IMU tasks): each
IMU task posts its calibrated body-frame samples to a queue, and the barometer task posts its
readings. `fusion_task::kSource` picks the IMU that feeds them; samples from the other are
ignored. It is the LSM6DSOX and LIS3MDL for now, while the ICM-20948 breakout has a marginal
connection and a calibration from before it was turned over. The `-- filters on the ...` line
shows the source, the samples filtered and any dropped from the queue. The cost maxima include
time the task spends preempted by the IMU tasks' reads (up to about 0.9 ms); the averages do not
change.

While logging, each filter sends an Attitude frame on every IMU sample at least 7.5 ms after the
last one: 112.5 Hz on the ICM-20948, about 101 Hz on the LSM6DSOX (log protocol 4: estimate,
bias, filter id and the MEKF's uncertainties; protocol 9 adds which IMU feeds the filters, which
`decode` prints; protocol 10 allows Info frames with no IMU, when the ICM-20948 is missing). `decode` writes one `<log>_board_<filter>.csv` per filter,
in the same columns as `fusion-replay` output, so a replay of the log on the Mac can be compared
with what the board computed.

## Altitude

The vertical Kalman filter (`fusion::VerticalKf`) runs on every IMU sample after the MEKF, on the
MEKF's attitude, and takes each barometer reading as it arrives in the fusion task's queue. It estimates height from where it started (its
reference pressure, the first half second after boot), vertical speed and the vertical
accelerometer bias. It detects rest (gyro and accelerometer quiet for 0.3 s): at rest it holds
the height and reads pressure changes as the reference moving (weather), so the height does not
follow the weather overnight; while moving, pressure changes are height. The console prints an
`alt` line at 10 Hz (height, vertical speed, their 1σ, the bias, how far the reference has moved,
at rest or moving) and its cost once a second: about 8 µs per IMU sample and 12 µs per barometer
reading in the Release build (0.5% of the CPU). While logging, it sends an Altitude frame with
each pair of Attitude frames (log protocol 6; flag bit 1 is at rest); `decode` writes
them to `<log>_board_alt.csv`. Board
and replay agree to 0.01 m once the replay's filter has settled (the replay starts cold at the
start of the log; the board's filter has run since boot). How well it works, against measured
heights: [docs/altitude-results.md](docs/altitude-results.md).

To build the firmware against a working copy of the library before its changes are committed:
`cmake --preset release -DIMU_FUSION_DIR=$HOME/code/imu-fusion` (configure again without it, or
with `-UIMU_FUSION_DIR`, to go back to the submodule).

### Live 3D view

```sh
uv run tools/imu.py view            # opens http://127.0.0.1:8765/ in the browser
uv run tools/imu.py view --record   # also saves the log to logs/view_<time>.bin
```

The page (`tools/viewer/index.html`) draws the breadboard in 3D from the board's own attitude
estimate, with roll, pitch and heading, the gyro bias, the filter's cost and an attitude
indicator. three.js is loaded from a CDN, so the Mac needs internet access the first time.

For documentation photos:

- **Zero yaw** points the model north. The camera buttons (Rear, Right, Front, Top) are fixed to
  the compass, so after zeroing they look at the board from its own rear, right side and so on.
  Match the camera to where the real photo is taken from.
- **Hold** (or the space bar) freezes the display while you take the photo of the board.
- **Light** switches to a light background, which prints better.
- **Screenshot** saves a PNG of the view with the readouts and the attitude indicator.

The **height panel** (bottom left, once the barometer is running) shows the vertical filter's
height and vertical speed, whether it is at rest (height held), their 1σ, the bias, the raw
barometer height, how far the reference pressure has moved and the last 30 s as a strip chart. **Zero** there makes the current height the zero, for photos at a known height.

The **filter metrics** under the angles are live versions of the benchmark scores below, with one
column per filter the board runs: the tilt error against gravity from the accelerometer (while
the board is at rest), roll/pitch/yaw noise over the last 5 s of rest, yaw drift once at rest for
10 s, the z gyro bias estimate, the filter's own 1σ uncertainty (MEKF only) and the time per
update. When the board runs more than one filter,
buttons choose which one drives the solid model; the others are drawn translucent.

### Comparing filters

```sh
uv run tools/bench.py
```

replays the reference logs in `data/reference/` through every filter variant on the Mac and
writes the scores and plots into [`docs/filter-results.md`](docs/filter-results.md) (attitude)
and [`docs/altitude-results.md`](docs/altitude-results.md) (height from the barometer and the
vertical filter, against measured heights); `--only attitude` or `--only altitude` runs one. Rerun
it after changing a filter or its gains, and commit the updated results with the change. To try a
library change before it is committed, `uv run tools/bench.py --fusion-src ~/code/imu-fusion`.

`uv run tools/imu_compare.py` does the same for the two IMUs: it replays the phase 3 reference logs
in `data/reference/phase3/` (both IMUs recorded together) through the filters once per IMU, and
writes [`docs/imu-comparison.md`](docs/imu-comparison.md), including how far the two IMUs'
attitudes drift apart.

## Calibration and logging

The gyro bias is measured at every boot: keep the board still for the first 2 s (`cal gyro`
measures it again). Accelerometer and magnetometer calibrations are fitted on the Mac and compiled
into the firmware:

```sh
uv run tools/imu.py cal accel   # hold the board still with each axis up (+X -X +Y -Y +Z -Z), plus 2+ tilted poses
uv run tools/imu.py cal mag     # turn the board slowly through every orientation, away from metal
cmake --build --preset debug --target flash   # rebuild with the new calibration
```

Add `--sensor lsm` to calibrate the second IMU (the LSM6DSOX's accelerometer, the LIS3MDL
magnetometer) the same way. Each writes that sensor's file, `calibration/icm20948.json` or
`calibration/lsm6dsox.json` (results and fit residuals), and regenerates
`src/calibration_data.hpp` from both (`kAccel`, `kMag`, `kChipToBody`, and the same with a `2` for
the second IMU). `cal mag` also reports the field's dip angle against gravity: it should be the
same in every orientation, and a spread of more than a few degrees means the magnetometer's axes
don't match the accelerometer's (or the board was turned fast). The same file holds the mounting rotation (`mount.chip_to_body`)
from the chip's axes to the body frame (forward, right, down), measured rather than read off the
silkscreen:

```sh
uv run tools/imu.py record -s 40 -o logs/mount.bin   # level 5 s, nose up 5 s, level, right side down 5 s, level
uv run tools/imu.py cal mount --log logs/mount.bin   # both IMUs; writes the mountings and the header
```

Tilt 30–60° each time and hold it as steadily as you can by hand (a wobble of a few degrees per
second is fine). It finds the still stretches, works out each chip's forward,
right and down axes from gravity, and saves the nearest axis-aligned rotation (to
`calibration/icm20948.json`, and `calibration/lsm6dsox.json` for the second IMU). After editing a
mounting by hand, run `uv run tools/imu.py header` and rebuild. The recordings they make stay in `logs/`, and
`cal accel --log FILE` / `cal mag --log FILE` fit again from one.

To record raw data for replay through the filters:

```sh
uv run tools/imu.py record             # until Ctrl-C; -s 30 for 30 s
uv run tools/imu.py decode logs/X.bin  # done automatically after record
```

A log runs about 150 MB an hour. For logs of an hour or more, add `--no-decode` to `record`: it
saves only the `.bin`, since the CSVs would be several times larger.

`record` writes `logs/log_<time>.bin` (raw frames), then `_imu.csv` (accel m/s², gyro rad/s,
temperature), `_mag.csv` (µT), `_baro.csv` (pressure Pa, barometer temperature °C) and `.json` (scale factors, gyro bias, sample rates, gaps and error
counts). Values are SI but uncalibrated, in the ICM-20948 chip axes; `_imu_cal.csv` and `_mag_cal.csv`
have the calibration and the board's gyro bias applied and are in the body frame; timestamps are µs from the data-ready
interrupt. The frame format (COBS + CRC-16, raw counts) is in `src/log_protocol.hpp`.

**ST-LINK firmware V2J27 quirk.** This board's ST-LINK stops passing data from the Mac to the board
(commands get no answer) if the log stream stops right after the Mac sends something, e.g. typing
`log off` while logging; only unplugging the board recovers it. `tools/imu.py` therefore never sends
`log off`: it keeps renewing a 2 s `log on 2` lease and lets the board end the stream itself. Typed
by hand, use `log on SECONDS`. An ST-LINK firmware upgrade (ST's STSW-LINK007) is expected to fix it.

## Tests

The parts that don't need the board are tested on the Mac (and in CI):

```sh
cmake -S tests/host -B build/tests && cmake --build build/tests && ctest --test-dir build/tests
uv run --with pytest --with numpy --with pyserial pytest tests/python
tools/ci/host_coverage.sh                  # line coverage of src/ (Clang), fails below 95 %
```

- **`tests/host`** (Catch2, host compiler, the firmware's warnings as errors):
  - **Log framing:** CRC-16 check value, COBS round trips at every payload length, oversize and
    corrupted frames, payload byte order.
  - **Calibration:** the accel and mag models, the generated mounting rotation, and boot gyro bias
    (still, moving and large-offset windows).
  - **Drivers:** the ICM-20948 and BMP388 drivers against register-level models of the chips on a
    simulated I2C bus (`tests/host/fakes`): the init sequence and register values, every error
    path (including a failed transfer at each step of init), the burst-read parsing, the
    magnetometer's axis mapping and new-sample detection, and the BMP388 compensation, checked with
    calibration words chosen so the datasheet formulas give exact values. The LSM6DSOX and LIS3MDL
    likewise, including the LIS3MDL following its address when SA1 floats. FreeRTOS is a stub.
  - Options: `-DHOST_TESTS_SANITIZE=ON` (ASan and UBSan), `-DHOST_TESTS_COVERAGE=ON`.
- **`tests/data/golden_log.bin`:** one frame of every type with known values, written by the C++
  encoder (`UPDATE_GOLDEN=1 build/tests/host_tests` after a protocol change) and decoded by the
  Python tests, so the firmware and `tools/imu.py` stay in step.
- **`tests/python`** (pytest): `tools/imu.py`'s decoder on the golden log, CSV output and the
  body-frame rotation, older payload versions, the timestamp wrap, the accel and ellipsoid fits on
  synthetic data with known answers, the mounting fit (`cal mount`) on synthetic poses, the noise
  analysis (`tools/noise.py`) on synthetic noise, the IMU agreement score (`tools/imu_compare.py`) on
  synthetic attitudes with known offsets, and that `src/calibration_data.hpp` is exactly what the tool
  generates from `calibration/icm20948.json`.

What stays untested off the board: the BSP (registers, DMA, interrupts), the FreeRTOS tasks and the
serial link. Those are checked on the hardware.

**CI** (`.github/workflows/ci.yml`, on pushes to `main` and on pull requests): the host tests with
GCC and Clang, again under ASan and UBSan, coverage (report in the job summary, HTML as an
artifact), the Python tests, and Debug and Release firmware builds with Ubuntu's Arm GCC (the
`.elf`, `.hex`, `.bin` and `.map` are kept as artifacts).

The filters themselves are tested in the [imu-fusion](https://github.com/patrickmccoy/imu-fusion)
repository's own CI, not here:
[![imu-fusion CI](https://github.com/patrickmccoy/imu-fusion/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/patrickmccoy/imu-fusion/actions/workflows/ci.yml)

## Debug

```sh
cmake --build --preset debug --target gdbserver      # terminal 1: OpenOCD on :3333
arm-none-eabi-gdb build/debug/nucleo-imu-filter.elf \
    -ex "target extended-remote :3333" -ex "monitor reset halt" -ex load   # terminal 2
```

OpenOCD is configured with FreeRTOS awareness, so `info threads` lists tasks. Asserts, stack overflows
and heap exhaustion print a message on the serial port, turn LD2 on and stop at a `bkpt`.

## Layout

| Path | Contents |
| --- | --- |
| `cmake/arm-none-eabi.cmake` | Cross toolchain file (Cortex-M4F, hard float, newlib-nano) |
| `bsp/` | Clock (100 MHz from HSI), LED, USART2 (DMA), I2C1 (shared by tasks under a mutex), TIM2 µs timer, IMU interrupts (PA8, PB10), linker script, syscalls |
| `config/FreeRTOSConfig.h` | Kernel configuration (1 kHz tick, heap_4 48 KiB, priorities) |
| `src/` | Application, console and commands, sensor, second-IMU and fusion tasks, calibration, binary log frames, RTOS hooks, C++ runtime (`new` → FreeRTOS heap) |
| `calibration/` | Fitted accel/mag calibration (`icm20948.json`), source of `src/calibration_data.hpp` |
| `src/drivers/` | ICM-20948 driver (AK09916 magnetometer read through its auxiliary I2C master), BMP388 barometer, LSM6DSOX and LIS3MDL (second IMU) |
| `tools/openocd.cfg` | Nucleo-F411RE ST-LINK config |
| `tools/imu.py` | Host tool: monitor, record/decode logs, accel and mag calibration, live 3D view |
| `tools/viewer/` | The live 3D attitude page served by `imu.py view` |
| `tools/bench.py` | Filter benchmarks on the reference logs; writes `docs/filter-results.md` (attitude) and `docs/altitude-results.md` (altitude) |
| `data/reference/` | Reference recordings and the calibration they were made with |
| `tests/` | Host tests (`host/`, with simulated chips in `host/fakes/`), Python tests (`python/`), the golden log (`data/`) |
| `tools/ci/` | `host_coverage.sh`: coverage of the host tests |
| `.github/workflows/ci.yml` | CI: host tests, sanitizers, coverage, Python tests, firmware builds |
| `tools/prep_image.py` | Rotates, shrinks and strips metadata from photos for `docs/img` |
| `docs/` | Filter results and their plots, hardware build notes and photos |
| `third_party/` | Submodules: FreeRTOS-Kernel V11.3.3, ST `cmsis_device_f4` v2.6.12, `cmsis_core`, `imu-fusion` |

Interrupts that call FreeRTOS `...FromISR` APIs must use NVIC priority 5–15; 0–4 are never masked by the kernel.
