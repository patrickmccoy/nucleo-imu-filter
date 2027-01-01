// nucleo-imu-filter: toolchain bring-up.
// Blinks LD2 and prints a heartbeat over the ST-LINK virtual COM port (921600 8N1, DMA transmit)
// from FreeRTOS tasks, samples the ICM-20948 IMU on its data-ready interrupt (see sensor_task.cpp)
// and takes commands on the same port (see commands.cpp), including the binary log mode.
// The heartbeat (every 10 s) reports how long the previous print call took.

#include <cstdint>

#include "FreeRTOS.h"
#include "board.hpp"
#include "console.hpp"
#include "baro_task.hpp"
#include "commands.hpp"
#include "i2c_scan.hpp"
#include "fusion_task.hpp"
#include "imu2_task.hpp"
#include "sensor_task.hpp"
#include "stm32f4xx.h"
#include "task.h"

namespace {

constexpr UBaseType_t kBlinkPriority = tskIDLE_PRIORITY + 1;
constexpr UBaseType_t kHeartbeatPriority = tskIDLE_PRIORITY + 1;

void blink_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        bsp::led::toggle();
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(500));
    }
}

void heartbeat_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint32_t last_print_cycles = 0;
    for (uint32_t n = 0;; ++n) {
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(10'000));
        const double uptime_s = static_cast<double>(xTaskGetTickCount()) / configTICK_RATE_HZ;
        const uint32_t t0 = bsp::cycles::now();
        console::print("[%4lu] uptime %8.3f s | free heap %u B | stack headroom %lu words | "
                       "last print %lu us | dropped %lu B | rx %lu B, %lu errors\n",
                       static_cast<unsigned long>(n), uptime_s,
                       static_cast<unsigned>(xPortGetFreeHeapSize()),
                       static_cast<unsigned long>(uxTaskGetStackHighWaterMark(nullptr)),
                       static_cast<unsigned long>(bsp::cycles::to_us(last_print_cycles)),
                       static_cast<unsigned long>(bsp::uart::dropped_bytes()),
                       static_cast<unsigned long>(bsp::uart::rx_bytes()),
                       static_cast<unsigned long>(bsp::uart::rx_errors()));
        last_print_cycles = bsp::cycles::now() - t0;
    }
}

}  // namespace

int main() {
    NVIC_SetPriorityGrouping(0);  // all priority bits are preemption priority (required by FreeRTOS)
    bsp::clock::init();
    bsp::cycles::init();
    bsp::timer::init();
    bsp::led::init();
    bsp::uart::init(921600);  // fast enough for the binary log (~15 kB/s)

    console::print("\nnucleo-imu-filter | SYSCLK %lu Hz | FreeRTOS %s\n",
                   static_cast<unsigned long>(SystemCoreClock), tskKERNEL_VERSION_NUMBER);
    i2c_scan();
    bsp::i2c::init(kI2cSpeed);

    BaseType_t ok = xTaskCreate(blink_task, "blink", configMINIMAL_STACK_SIZE, nullptr, kBlinkPriority, nullptr);
    configASSERT(ok == pdPASS);
    ok = xTaskCreate(heartbeat_task, "heartbeat", 512, nullptr, kHeartbeatPriority, nullptr);
    configASSERT(ok == pdPASS);
    ok = xTaskCreate(command_task, "commands", kCommandTaskStackWords, nullptr, kCommandTaskPriority, nullptr);
    configASSERT(ok == pdPASS);
    ok = xTaskCreate(sensor_task, "sensor", kSensorTaskStackWords, nullptr, kSensorTaskPriority, nullptr);
    configASSERT(ok == pdPASS);
    ok = xTaskCreate(baro_task::task, "baro", baro_task::kStackWords, nullptr, baro_task::kPriority, nullptr);
    configASSERT(ok == pdPASS);
    ok = xTaskCreate(imu2_task, "imu2", kImu2TaskStackWords, nullptr, kImu2TaskPriority, nullptr);
    configASSERT(ok == pdPASS);
    ok = xTaskCreate(fusion_task::task, "fusion", fusion_task::kStackWords, nullptr, fusion_task::kPriority, nullptr);
    configASSERT(ok == pdPASS);

    vTaskStartScheduler();  // does not return unless the idle/timer tasks cannot be created
    configASSERT(false);
    for (;;) {
    }
}
