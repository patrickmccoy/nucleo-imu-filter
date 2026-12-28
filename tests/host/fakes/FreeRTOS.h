// Host-test stand-in for FreeRTOS: only what the drivers use. Delays are recorded, not slept.
#pragma once

#include <cstdint>

using TickType_t = uint32_t;
#define pdMS_TO_TICKS(ms) (static_cast<TickType_t>(ms))

namespace fake_rtos {
inline uint32_t g_delayed_ticks = 0;
}  // namespace fake_rtos
