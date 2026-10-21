#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd "$(dirname "$0")/.." && pwd)
if ! command -v arm-none-eabi-gcc >/dev/null; then
    echo 'arm-none-eabi-gcc is missing; use the course ARM toolchain.' >&2; exit 1
fi
sdk_path=${PICO_SDK_PATH:-"$HOME/pico/pico-sdk"}
for config_name in wifi_credentials mqtt_broker udp_test_config tcp_test_config; do
    if [[ ! -f "$project_dir/config/$config_name.h" ]]; then
        echo "Missing config/$config_name.h; copy its .example.h and edit your local settings." >&2
        exit 1
    fi
done
make -C "$project_dir/build_make" SMP=1 CONSOLE=usb_cdc \
    WIFI=cyw43 WIFI_JOIN=1 WIFI_NETIF=1 WIFI_DHCP=1 WIFI_DNS=1 WIFI_UDP=1 WIFI_TCP=1 \
    PICO_SDK_PATH="$sdk_path" -j8
printf '\nUF2 outputs:\n'
find "$project_dir/build_make" -maxdepth 1 -name 'mtk3pico_smp1_usb_cdc*.uf2' -print
