# CMake toolchain file for the Arm GNU Toolchain (arm-none-eabi) targeting a
# Cortex-M4F (STM32F411RE). Use via CMakePresets.json or
#   cmake -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake ...
#
# The toolchain is looked up on PATH, then in $ARM_TOOLCHAIN_DIR, then in the
# default install locations of ARM's macOS installer.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Cross-compiling: CMake's compiler checks must not try to link a host executable.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

file(GLOB _arm_default_dirs
    "/Applications/ArmGNUToolchain/*/arm-none-eabi/bin"
    "/opt/homebrew/bin"
    "/usr/local/bin")
list(SORT _arm_default_dirs ORDER DESCENDING) # newest version first

find_program(ARM_GCC arm-none-eabi-gcc
    HINTS ENV ARM_TOOLCHAIN_DIR "$ENV{ARM_TOOLCHAIN_DIR}/bin"
    PATHS ${_arm_default_dirs}
    REQUIRED)
get_filename_component(ARM_TOOLCHAIN_BIN "${ARM_GCC}" DIRECTORY)

set(CMAKE_C_COMPILER   "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-gcc")
set(CMAKE_CXX_COMPILER "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-g++")
set(CMAKE_ASM_COMPILER "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-gcc")
set(CMAKE_OBJCOPY      "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-objcopy" CACHE FILEPATH "")
set(CMAKE_SIZE         "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-size"    CACHE FILEPATH "")
set(CMAKE_GDB          "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-gdb"     CACHE FILEPATH "")

# Cortex-M4 with single-precision FPU, hard-float ABI.
set(MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")

set(CMAKE_C_FLAGS_INIT   "${MCU_FLAGS} -ffunction-sections -fdata-sections")
set(CMAKE_CXX_FLAGS_INIT "${MCU_FLAGS} -ffunction-sections -fdata-sections")
set(CMAKE_ASM_FLAGS_INIT "${MCU_FLAGS} -x assembler-with-cpp")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${MCU_FLAGS} --specs=nano.specs -Wl,--gc-sections")

set(CMAKE_EXECUTABLE_SUFFIX_C   ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_CXX ".elf")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
