# Host tests for the firmware: the parts that run without the hardware (log framing,
# calibration models, the sensor drivers against simulated chips on a fake I2C bus).
#   cmake -S tests/host -B build/tests && cmake --build build/tests && ctest --test-dir build/tests
cmake_minimum_required(VERSION 3.24)
project(firmware_host_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)

option(HOST_TESTS_SANITIZE "Build with AddressSanitizer and UBSan" OFF)
option(HOST_TESTS_COVERAGE "Build with source-based coverage (Clang)" OFF)
if(HOST_TESTS_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
    add_link_options(-fsanitize=address,undefined)
endif()
if(HOST_TESTS_COVERAGE)
    add_compile_options(-fprofile-instr-generate -fcoverage-mapping)
    add_link_options(-fprofile-instr-generate)
endif()

include(FetchContent)
FetchContent_Declare(Catch2
    URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.7.1.tar.gz
    URL_HASH SHA256=c991b247a1a0d7bb9c39aa35faf0fe9e19764213f28ffba3109388e62ee0269c
    DOWNLOAD_EXTRACT_TIMESTAMP ON)
FetchContent_MakeAvailable(Catch2)

add_executable(host_tests
    test_log_protocol.cpp
    test_calibration.cpp
    test_icm20948.cpp
    test_bmp388.cpp
    test_lsm6dsox_lis3mdl.cpp
    test_sample_check.cpp
    fakes/fake_i2c.cpp
    ${REPO}/src/drivers/icm20948.cpp
    ${REPO}/src/drivers/bmp388.cpp
    ${REPO}/src/drivers/lsm6dsox.cpp
    ${REPO}/src/drivers/lis3mdl.cpp)
# fakes/ first, so the drivers' FreeRTOS includes find the stand-ins.
target_include_directories(host_tests PRIVATE fakes ${CMAKE_CURRENT_SOURCE_DIR} ${REPO}/src ${REPO}/bsp)
target_compile_definitions(host_tests PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../data")
# The firmware's warning set, as errors.
target_compile_options(host_tests PRIVATE -Wall -Wextra -Wshadow -Wdouble-promotion -Werror)
target_link_libraries(host_tests PRIVATE Catch2::Catch2WithMain)

enable_testing()
include(Catch)
catch_discover_tests(host_tests)
