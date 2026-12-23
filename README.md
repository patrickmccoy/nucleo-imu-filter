# nucleo-imu-filter
Real-time attitude and altitude estimator using a raw 9-DoF IMU on a Nucleo-F411RE board.

Firmware is C++20 on FreeRTOS, built with CMake + the Arm GNU Toolchain and flashed/debugged with OpenOCD
through the on-board ST-LINK. Peripherals are driven at register level through the CMSIS device headers (no HAL).

## Toolchain setup (macOS)

```sh
brew install cmake ninja openocd
brew install --cask gcc-arm-embedded   # Arm GNU Toolchain (includes newlib + gdb); asks for sudo
git submodule update --init
```

The toolchain file finds `arm-none-eabi-gcc` on `PATH`, in `$ARM_TOOLCHAIN_DIR/bin`, or under
`/Applications/ArmGNUToolchain/*/arm-none-eabi/bin`.

## Build, flash, monitor

```sh
cmake --preset debug                 # or: release
cmake --build --preset debug         # -> build/debug/nucleo-imu-filter.{elf,hex,bin,map}
cmake --build --preset debug --target flash
screen /dev/cu.usbmodem* 115200      # ST-LINK virtual COM port; quit with Ctrl-A K
```

The bring-up program blinks LD2 (PA5) at 1 Hz and prints a heartbeat once a second. Serial output is
queued in a 2 KiB ring buffer and sent by DMA, so a print returns in microseconds; lines that do not
fit are dropped whole and counted.

```
nucleo-imu-filter | SYSCLK 100000000 Hz | FreeRTOS V11.3.3
[   0] uptime    1.000 s | free heap ... B | stack headroom ... words | last print ... us | dropped 0 B
```

## IMU wiring (ICM-20948 breakout, I2C)

| Breakout | Nucleo | MCU |
| --- | --- | --- |
| VCC, NCS | 3V3 | |
| GND, FSYNC | GND | |
| SCL | D15 | PB8 (I2C1) |
| SDA | D14 | PB9 (I2C1) |
| INT | D7 | PA8 (EXTI8) |
| AD0 | left as is: the board pulls it high, address 0x69 | |

Add a 2.0–4.7 kΩ pull-up from SDA and from SCL to 3V3, and twist the INT wire with a ground wire.

The firmware scans I2C1 at boot, then samples the ICM-20948 at 562.5 Hz over 400 kHz I2C on its
data-ready interrupt and prints accel, gyro and magnetometer readings at 10 Hz plus a timing and
health line every second. The breakout's own pull-ups are too weak for 400 kHz; without the extra
resistors, set `kFastBus = false` in `src/sensor_task.cpp` for 100 kHz and 225 Hz. An untwisted INT
wire picks up false edges from the I2C lines; they are filtered and counted as `INT glitches`.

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
| `bsp/` | Clock (100 MHz from HSI), LED, USART2 (DMA), I2C1, TIM2 µs timer, IMU interrupt, linker script, syscalls |
| `config/FreeRTOSConfig.h` | Kernel configuration (1 kHz tick, heap_4 48 KiB, priorities) |
| `src/` | Application, console, sensor task, RTOS hooks, C++ runtime (`new` → FreeRTOS heap) |
| `src/drivers/` | ICM-20948 driver (AK09916 magnetometer read through its auxiliary I2C master) |
| `tools/openocd.cfg` | Nucleo-F411RE ST-LINK config |
| `third_party/` | Submodules: FreeRTOS-Kernel V11.3.3, ST `cmsis_device_f4` v2.6.12, `cmsis_core` |

Interrupts that call FreeRTOS `...FromISR` APIs must use NVIC priority 5–15; 0–4 are never masked by the kernel.
