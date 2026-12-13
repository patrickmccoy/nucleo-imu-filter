#include "console.hpp"

#include <cstdarg>
#include <cstdio>

#include "FreeRTOS.h"
#include "board.hpp"
#include "semphr.h"
#include "task.h"

namespace console {

namespace {
SemaphoreHandle_t g_mutex = nullptr;
}

void init() {
    g_mutex = xSemaphoreCreateMutex();
    configASSERT(g_mutex != nullptr);
}

void print(const char* fmt, ...) {
    char buf[256];
    va_list args;
    va_start(args, fmt);
    int n = std::vsnprintf(buf, sizeof buf, fmt, args);
    va_end(args);
    if (n <= 0) {
        return;
    }
    if (static_cast<std::size_t>(n) >= sizeof buf) {
        n = sizeof buf - 1;
    }

    const bool rtos_running = xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
    if (rtos_running) {
        xSemaphoreTake(g_mutex, portMAX_DELAY);
    }
    bsp::uart::write(buf, static_cast<std::size_t>(n));
    if (rtos_running) {
        xSemaphoreGive(g_mutex);
    }
}

}  // namespace console
