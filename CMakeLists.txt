cmake_minimum_required(VERSION 3.25)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi.cmake")
endif()

project(nucleo_imu_filter LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_C_FLAGS_DEBUG          "-Og -g3")
set(CMAKE_CXX_FLAGS_DEBUG        "-Og -g3")
set(CMAKE_C_FLAGS_RELEASE        "-O2 -g -DNDEBUG")
set(CMAKE_CXX_FLAGS_RELEASE      "-O2 -g -DNDEBUG")
set(CMAKE_C_FLAGS_RELWITHDEBINFO   "-O2 -g")
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O2 -g")

set(TP ${CMAKE_CURRENT_SOURCE_DIR}/third_party)
foreach(dep FreeRTOS-Kernel cmsis_device_f4 cmsis_core)
    if(NOT EXISTS ${TP}/${dep}/.git)
        message(FATAL_ERROR "third_party/${dep} is missing: run `git submodule update --init`")
    endif()
endforeach()

# ---------------------------------------------------------------------------
# CMSIS: core + STM32F411xE device headers, startup and SystemInit
# ---------------------------------------------------------------------------
add_library(cmsis STATIC
    ${TP}/cmsis_device_f4/Source/Templates/gcc/startup_stm32f411xe.s
    ${TP}/cmsis_device_f4/Source/Templates/system_stm32f4xx.c)
target_include_directories(cmsis SYSTEM PUBLIC
    ${TP}/cmsis_core/Include
    ${TP}/cmsis_device_f4/Include)
target_compile_definitions(cmsis PUBLIC
    STM32F411xE
    HSE_VALUE=8000000U)   # Nucleo: 8 MHz MCO from the ST-LINK (unused, we run from HSI)

# ---------------------------------------------------------------------------
# FreeRTOS kernel (Cortex-M4F port, heap_4)
# ---------------------------------------------------------------------------
add_library(freertos_config INTERFACE)
target_include_directories(freertos_config SYSTEM INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/config)
target_link_libraries(freertos_config INTERFACE cmsis)

set(FREERTOS_PORT GCC_ARM_CM4F CACHE STRING "FreeRTOS port")
set(FREERTOS_HEAP 4 CACHE STRING "FreeRTOS heap implementation")
add_subdirectory(${TP}/FreeRTOS-Kernel ${CMAKE_BINARY_DIR}/freertos EXCLUDE_FROM_ALL)

# imu-fusion: the estimator library (its tests and host tools are skipped when it is a subproject).
# IMU_FUSION_DIR can point at another checkout to try library changes before they are committed.
set(IMU_FUSION_DIR ${TP}/imu-fusion CACHE PATH "imu-fusion source directory")
add_subdirectory(${IMU_FUSION_DIR} ${CMAKE_BINARY_DIR}/imu-fusion EXCLUDE_FROM_ALL)
target_compile_options(imu_fusion PRIVATE -fno-exceptions -fno-rtti -fno-threadsafe-statics)

# ---------------------------------------------------------------------------
# Firmware
# ---------------------------------------------------------------------------
set(LINKER_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/bsp/STM32F411RETx_FLASH.ld)

add_executable(firmware
    bsp/clock.cpp
    bsp/gpio.cpp
    bsp/i2c.cpp
    bsp/timer.cpp
    bsp/imu_int.cpp
    bsp/uart.cpp
    bsp/syscalls.c
    src/main.cpp
    src/console.cpp
    src/i2c_scan.cpp
    src/sensor_task.cpp
    src/commands.cpp
    src/telemetry.cpp
    src/drivers/icm20948.cpp
    src/drivers/bmp388.cpp
    src/drivers/lsm6dsox.cpp
    src/drivers/lis3mdl.cpp
    src/imu2_task.cpp
    src/baro_task.cpp
    src/bus_window.cpp
    src/fusion_task.cpp
    src/rtos_hooks.cpp
    src/cpp_runtime.cpp)
set_target_properties(firmware PROPERTIES OUTPUT_NAME nucleo-imu-filter)
target_include_directories(firmware PRIVATE bsp src)
target_link_libraries(firmware PRIVATE cmsis freertos_kernel imu_fusion::imu_fusion)

target_compile_options(firmware PRIVATE
    -Wall -Wextra -Wshadow -Wdouble-promotion -Wundef
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit>)

target_link_options(firmware PRIVATE
    -T${LINKER_SCRIPT}
    -u _printf_float                       # %f support in newlib-nano printf
    -Wl,-Map=$<TARGET_FILE_DIR:firmware>/nucleo-imu-filter.map,--cref
    -Wl,--print-memory-usage
    -Wl,--no-warn-rwx-segments)
set_property(TARGET firmware APPEND PROPERTY LINK_DEPENDS ${LINKER_SCRIPT})

add_custom_command(TARGET firmware POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:firmware> $<TARGET_FILE_DIR:firmware>/nucleo-imu-filter.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:firmware> $<TARGET_FILE_DIR:firmware>/nucleo-imu-filter.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:firmware>
    VERBATIM)

# ---------------------------------------------------------------------------
# OpenOCD helpers:  cmake --build --preset debug --target flash | gdbserver
# ---------------------------------------------------------------------------
find_program(OPENOCD openocd)
if(OPENOCD)
    set(OPENOCD_CFG ${CMAKE_CURRENT_SOURCE_DIR}/tools/openocd.cfg)
    add_custom_target(flash
        COMMAND ${OPENOCD} -f ${OPENOCD_CFG} -c "program $<TARGET_FILE:firmware> verify reset exit"
        DEPENDS firmware USES_TERMINAL VERBATIM)
    add_custom_target(gdbserver
        COMMAND ${OPENOCD} -f ${OPENOCD_CFG}
        USES_TERMINAL VERBATIM)
else()
    message(WARNING "openocd not found: the flash/gdbserver targets are unavailable")
endif()
