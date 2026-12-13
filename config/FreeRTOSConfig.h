// FreeRTOS kernel configuration for the STM32F411RE (Cortex-M4F @ 100 MHz).
// Reference: https://www.freertos.org/a00110.html
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
extern uint32_t SystemCoreClock;
void vAssertCalled(const char* file, int line);
#ifdef __cplusplus
}
#endif

/* ---- Scheduler ------------------------------------------------------------ */
#define configUSE_PREEMPTION                      1
#define configUSE_TIME_SLICING                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION   1
#define configUSE_TICKLESS_IDLE                   0
#define configCPU_CLOCK_HZ                        (SystemCoreClock)
#define configTICK_RATE_HZ                        ((TickType_t)1000)
#define configMAX_PRIORITIES                      8
#define configMINIMAL_STACK_SIZE                  ((uint16_t)128)  /* words */
#define configMAX_TASK_NAME_LEN                   16
#define configTICK_TYPE_WIDTH_IN_BITS             TICK_TYPE_WIDTH_32_BITS
#define configIDLE_SHOULD_YIELD                   1

/* ---- Memory --------------------------------------------------------------- */
#define configSUPPORT_DYNAMIC_ALLOCATION          1
#define configSUPPORT_STATIC_ALLOCATION           0
#define configTOTAL_HEAP_SIZE                     ((size_t)(48 * 1024))  /* heap_4 */
#define configUSE_NEWLIB_REENTRANT                1  /* per-task struct _reent for printf etc. */

/* ---- Synchronisation primitives ------------------------------------------ */
#define configUSE_MUTEXES                         1
#define configUSE_RECURSIVE_MUTEXES               1
#define configUSE_COUNTING_SEMAPHORES             1
#define configUSE_TASK_NOTIFICATIONS              1
#define configQUEUE_REGISTRY_SIZE                 8

/* ---- Software timers ------------------------------------------------------ */
#define configUSE_TIMERS                          1
#define configTIMER_TASK_PRIORITY                 (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH                  10
#define configTIMER_TASK_STACK_DEPTH              256

/* ---- Hooks and debugging -------------------------------------------------- */
#define configUSE_IDLE_HOOK                       0
#define configUSE_TICK_HOOK                       0
#define configUSE_MALLOC_FAILED_HOOK              1
#define configCHECK_FOR_STACK_OVERFLOW            2
#define configUSE_TRACE_FACILITY                  1
#define configRECORD_STACK_HIGH_ADDRESS           1
#define configGENERATE_RUN_TIME_STATS             0
#define configASSERT(x)                           do { if (!(x)) vAssertCalled(__FILE__, __LINE__); } while (0)

/* ---- API inclusion -------------------------------------------------------- */
#define INCLUDE_vTaskPrioritySet                  1
#define INCLUDE_uxTaskPriorityGet                 1
#define INCLUDE_vTaskDelete                       1
#define INCLUDE_vTaskSuspend                      1
#define INCLUDE_xTaskDelayUntil                   1
#define INCLUDE_vTaskDelay                        1
#define INCLUDE_xTaskGetSchedulerState            1
#define INCLUDE_xTaskGetCurrentTaskHandle         1
#define INCLUDE_uxTaskGetStackHighWaterMark       1

/* ---- Cortex-M interrupt priorities ---------------------------------------- */
/* STM32F4 implements 4 priority bits (0 = highest, 15 = lowest). */
#define configPRIO_BITS                           4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY   15
/* ISRs that call FreeRTOS "FromISR" APIs must have priority >= 5 (numerically).
   ISRs at 0..4 are never masked by the kernel, but must not call FreeRTOS. */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* Map the port's handlers onto the CMSIS vector table names. */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
