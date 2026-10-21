#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
# Real kernel headers; stubs supply only dummy local configuration headers.
compiler_path=${CC:-cc}
extra_args=()
if [[ $(uname -s) == Darwin ]]; then
  compiler_path=$(xcrun --sdk macosx --find clang)
  extra_args=(-isysroot "$(xcrun --sdk macosx --show-sdk-path)")
fi
for smp in 0 1; do
 for ultrasonic_enabled in 0 1; do
  "$compiler_path" "${extra_args[@]}" -std=gnu11 -Wall -Wextra -Werror \
    -Wno-unused-parameter -DROBOT_ULTRASONIC_ENABLED="$ultrasonic_enabled" -D_PICO_RP2040_ -DCNF_SMP="$smp" -DTM_CONSOLE_USB_CDC=1 \
    -Iinclude -Iconfig -Ikernel/knlinc -Iapp_program -Itests/stubs -fsyntax-only \
    app_program/app_main.c app_program/buddy4_runtime.c app_program/buddy4_utk.c \
    app_program/robot_shared.c app_program/mqtt_client.c app_program/lsm303dlhc_utk.c \
    app_program/robot_state.c app_program/task_motion.c app_program/task_perception.c \
    app_program/task_telemetry.c app_program/task_display.c app_program/servo.c \
    app_program/ultrasonic.c app_program/sh1106.c app_program/imu.c
 done
done
printf '%s\n' 'Merged tasks: single-core and SMP syntax passed with real kernel headers.'
