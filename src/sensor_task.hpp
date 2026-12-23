// Sensor task: samples the ICM-20948 on its data-ready interrupt, measures the gyro bias at rest,
// applies calibration and reports readings as text, or streams raw samples as binary log frames.
#pragma once

#include "FreeRTOS.h"

void sensor_task(void* arg);

// Measure the gyro bias again (from the command task). The board must be still for 2 s.
void request_gyro_calibration();

inline constexpr UBaseType_t kSensorTaskPriority = 4;  // highest application task
inline constexpr uint32_t kSensorTaskStackWords = 768;
