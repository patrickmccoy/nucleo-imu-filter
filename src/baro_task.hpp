// Barometer task: polls the BMP388 on its own, so height works whichever IMUs are connected.
// It reads in the ICM-20948's bus windows while that chip is sampling (bus_window.hpp), and at once
// when it isn't. Each reading goes to the fusion task, to the log (Baro frames) and, once a second
// while not logging, to the console.
#pragma once

#include <cstdint>

#include "FreeRTOS.h"

namespace baro_task {

void task(void* arg);

// True while a BMP388 is found and configured.
bool present();

// Readings and read errors since the last call (the sensor task puts them in its Stats frames).
struct Counts {
    uint32_t samples;
    uint32_t errors;
};
Counts take_counts();

// Same priority as the sensor task: a poll is short, and its timestamp should not wait behind
// filtering (the fusion task is below).
inline constexpr UBaseType_t kPriority = 4;
inline constexpr uint32_t kStackWords = 512;

}  // namespace baro_task
