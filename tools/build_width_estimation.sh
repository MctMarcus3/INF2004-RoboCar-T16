#!/usr/bin/env bash
# Separate experimental image; canonical firmware and saved settings untouched.
set -euo pipefail
task_root="$(cd "$(dirname "$0")/.." && pwd)"
export PATH="$task_root/.toolchains/arm-gnu-toolchain-15.2.rel1-darwin-arm64-arm-none-eabi/bin:$PATH"
sdk_path="${PICO_SDK_PATH:-$task_root/sdk/pico-sdk}"
host_developer_dir="$(xcode-select -p)"
image_name="${1:-robocar_width_estimation}"
servo_wide_trial="${SERVO_WIDE_TRIAL:-0}"
servo_restricted_trial="${SERVO_RESTRICTED_TRIAL:-0}"
body_scan="${BODY_SCAN:-0}"
body_pwm_limit="${BODY_PWM_LIMIT:-25}"
if [[ "$body_pwm_limit" != 25 && "$body_pwm_limit" != 35 ]]; then
    echo 'BODY_PWM_LIMIT must be 25 or 35.' >&2
    exit 1
fi
if [[ "$body_scan" != 0 && "$body_scan" != 1 && "$body_scan" != 2 ]]; then
    echo 'BODY_SCAN must be 0, 1 or 2.' >&2
    exit 1
fi
if [[ "$servo_wide_trial" != 0 && "$servo_wide_trial" != 1 ]]; then
    echo 'SERVO_WIDE_TRIAL must be 0 or 1.' >&2
    exit 1
fi
if [[ "$servo_restricted_trial" != 0 && "$servo_restricted_trial" != 1 ]]; then
    echo 'SERVO_RESTRICTED_TRIAL must be 0 or 1.' >&2
    exit 1
fi
if [[ "$servo_wide_trial" == 1 && "$servo_restricted_trial" == 1 ]]; then
    echo 'Select only one servo diagnostic profile.' >&2
    exit 1
fi
if [[ ! "$image_name" =~ ^robocar_[a-z0-9_]+$ ]]; then
    echo 'Choose a robocar_ image name using lowercase letters, digits and underscores.' >&2
    exit 1
fi
# macOS make 3.81 may choose the generic libtm rule before the USB-specific
# rule that normally creates this new output directory.
mkdir -p "$task_root/build_make/mtkernel_3/lib/libtm/sysdepend/pico_rp2040/usb"
exec make -C "$task_root/build_make" -j8 SMP=1 CONSOLE=usb_cdc \
    WIFI=cyw43 WIFI_JOIN=1 WIFI_NETIF=1 WIFI_DHCP=1 WIFI_DNS=1 \
    WIFI_UDP=0 WIFI_TCP=0 BUDDY1=1 MQTT_MANUAL_TEST=0 LINE_FOLLOW_TEST=0 \
    SERVO_WIDE_TRIAL="$servo_wide_trial" SERVO_RESTRICTED_TRIAL="$servo_restricted_trial" \
    BODY_SCAN="$body_scan" BODY_PWM_LIMIT="$body_pwm_limit" \
    EXE_FILE="$image_name" PICO_SDK_PATH="$sdk_path" \
    HOST_DEVELOPER_DIR="$host_developer_dir"
