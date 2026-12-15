// FreeRTOS application hooks, fatal-error reporting and newlib malloc locking.

#include <cstdio>
#include <cstring>

#include "FreeRTOS.h"
#include "board.hpp"
#include "task.h"

namespace {

[[noreturn]] void fatal(const char* msg) {
    taskDISABLE_INTERRUPTS();
    bsp::uart::write_blocking(msg, std::strlen(msg));  // drains queued output first, works with interrupts off
    bsp::led::set(true);
    __asm volatile("bkpt #0");  // halts here when a debugger is attached
    for (;;) {
    }
}

}  // namespace

extern "C" {

void vAssertCalled(const char* file, int line) {
    char msg[160];
    std::snprintf(msg, sizeof msg, "\n*** ASSERT FAILED: %s:%d\n", file, line);
    fatal(msg);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char* name) {
    (void)task;
    char msg[64];
    std::snprintf(msg, sizeof msg, "\n*** STACK OVERFLOW in task '%s'\n", name);
    fatal(msg);
}

void vApplicationMallocFailedHook() { fatal("\n*** FreeRTOS heap exhausted (pvPortMalloc)\n"); }

// newlib's malloc is not thread-safe on its own; printf("%f") and friends allocate.
void __malloc_lock(struct _reent*) {
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        vTaskSuspendAll();
    }
}

void __malloc_unlock(struct _reent*) {
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        (void)xTaskResumeAll();
    }
}

}  // extern "C"
