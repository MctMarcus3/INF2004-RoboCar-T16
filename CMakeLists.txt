cmake_minimum_required(VERSION 3.13)

if (DEFINED ENV{PICO_SDK_PATH})
    include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
else()
    message(FATAL_ERROR "PICO_SDK_PATH is not set")
endif()

project(buddy4_lsm303dlhc C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(buddy4_lsm303dlhc
    src/main.c
    src/buddy4.c
    src/imu_monitor.c
    src/lsm303dlhc.c
)

target_include_directories(buddy4_lsm303dlhc PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/include
)

target_compile_options(buddy4_lsm303dlhc PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

target_link_libraries(buddy4_lsm303dlhc
    pico_stdlib
    hardware_i2c
    m
)

pico_enable_stdio_usb(buddy4_lsm303dlhc 1)
pico_enable_stdio_uart(buddy4_lsm303dlhc 0)
pico_add_extra_outputs(buddy4_lsm303dlhc)
