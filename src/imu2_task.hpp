// Second IMU task: samples the LSM6DSOX on its data-ready interrupt (INT1 -> D6/PB10), polls the
// LIS3MDL, measures the LSM6DSOX gyro bias at rest, and reports or logs the raw samples. Its
// samples are not fused yet; they are recorded for comparison with the ICM-20948.
#pragma once

#include "FreeRTOS.h"

void imu2_task(void* arg);

// Above the sensor task, so its transfers start as soon as a bus window opens (the sensor task's
// filter updates need only the CPU, and can wait).
inline constexpr UBaseType_t kImu2TaskPriority = 5;
inline constexpr uint32_t kImu2TaskStackWords = 512;
