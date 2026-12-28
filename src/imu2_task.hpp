// Second IMU task: samples the LSM6DSOX on its data-ready interrupt (INT1 -> D6/PB10), polls the
// LIS3MDL, measures the LSM6DSOX gyro bias at rest, and reports or logs the raw samples. Its
// samples are not fused yet; they are recorded for comparison with the ICM-20948.
#pragma once

#include "FreeRTOS.h"

void imu2_task(void* arg);

// The ICM-20948 delays its data-ready pulse while the I2C bus is busy, even with traffic for other
// chips, which would put up to 0.4 ms of error into its timestamps. So this task reads only in bus
// windows: the quiet part of each ICM-20948 period, after the sensor task has done its transfers.
// The sensor task calls this when its transfers for a sample are done; `icm_edge_us` is that
// sample's data-ready time.
void imu2_bus_window(uint32_t icm_edge_us, uint32_t icm_period_us);

// Above the sensor task, so its transfers start as soon as a bus window opens (the sensor task's
// filter updates need only the CPU, and can wait).
inline constexpr UBaseType_t kImu2TaskPriority = 5;
inline constexpr uint32_t kImu2TaskStackWords = 512;
