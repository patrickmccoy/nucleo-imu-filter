// Sensor task: samples the ICM-20948 on its data-ready interrupt and reports readings.
#pragma once

#include "FreeRTOS.h"

void sensor_task(void* arg);

inline constexpr UBaseType_t kSensorTaskPriority = 4;  // highest application task
inline constexpr uint32_t kSensorTaskStackWords = 768;
