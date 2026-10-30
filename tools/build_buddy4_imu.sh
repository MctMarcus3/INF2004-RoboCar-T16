#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd "$(dirname "$0")/.." && pwd)
command -v arm-none-eabi-gcc >/dev/null || { echo 'Missing arm-none-eabi-gcc' >&2; exit 1; }
sdk_path=${PICO_SDK_PATH:-"$HOME/pico/pico-sdk"}
make -C "$project_dir/build_make" SMP=1 CONSOLE=usb_cdc WIFI=none \
    WIFI_JOIN=0 WIFI_NETIF=0 WIFI_STATIC=0 WIFI_DHCP=0 WIFI_DNS=0 \
    WIFI_UDP=0 WIFI_TCP=0 WIFI_TCPBULK=0 BUDDY1=0 MQTT_MANUAL_TEST=0 BUDDY4_IMU_TEST=1 \
    PICO_SDK_PATH="$sdk_path" -j8
printf '\nFlash this IMU-only image:\n%s\n' "$project_dir/build_make/mtk3pico_smp1_usb_cdc_imu_test.uf2"
