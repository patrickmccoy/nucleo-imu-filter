// Line-based commands received on the serial port. Type `help` for the list.
#pragma once

#include "FreeRTOS.h"
#include "task.h"

inline constexpr UBaseType_t kCommandTaskPriority = tskIDLE_PRIORITY + 2;
inline constexpr uint32_t kCommandTaskStackWords = 512;

void command_task(void* arg);
