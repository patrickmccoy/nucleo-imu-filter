// Sensor task: samples the ICM-20948 on its data-ready interrupt, measures the gyro bias at rest,
// applies calibration and reports readings as text, or streams raw samples as binary log frames.
#pragma once

#include "FreeRTOS.h"
#include "board.hpp"

void sensor_task(void* arg);

// Measure the gyro bias again (from the command task). The board must be still for 2 s.
void request_gyro_calibration();

inline constexpr UBaseType_t kSensorTaskPriority = 4;  // highest application task
inline constexpr uint32_t kSensorTaskStackWords = 768;

// I2C speed and sample rate go together: a 23-byte read takes ~2.4 ms at 100 kHz and ~0.6 ms at
// 400 kHz. 400 kHz needs stronger pull-ups than the ICM-20948 breakout has (without them every
// transfer lost arbitration): use 2.0-4.7 kOhm from SDA and SCL to 3V3. Set kFastBus = false for a
// bus that only has the breakout's own pull-ups.
inline constexpr bool kFastBus = true;
inline constexpr bsp::i2c::Speed kI2cSpeed = kFastBus ? bsp::i2c::Speed::Fast400k : bsp::i2c::Speed::Standard100k;
// main() sets this speed once the boot scan is done; the sensor task sets it again when it
// resets the bus.
