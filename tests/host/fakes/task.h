#pragma once

#include "FreeRTOS.h"

inline void vTaskDelay(TickType_t ticks) { fake_rtos::g_delayed_ticks += ticks; }
