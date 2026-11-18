#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK_DIR="${PICO_SDK_PATH:-$REPO_ROOT/sdk/pico-sdk}"
JOBS="$(nproc)"

if [ ! -d "$SDK_DIR/lib/tinyusb" ]; then
    echo "Pico SDK not initialized at $SDK_DIR. Run ./setup_endeavouros.sh first." >&2
    exit 1
fi

echo "[1/2] Building full-system RP2040 SMP firmware..."
make -C "$REPO_ROOT/build_make" -j"$JOBS" \
    SMP=1 \
    CONSOLE=usb_cdc \
    WIFI=cyw43 \
    WIFI_JOIN=1 \
    WIFI_NETIF=1 \
    WIFI_DHCP=1 \
    WIFI_DNS=1 \
    BUDDY1=1 \
    PICO_SDK_PATH="$SDK_DIR"

UF2_OUT="$(ls -t "$REPO_ROOT"/build_make/mtk3pico_*.uf2 | head -n1)"
mkdir -p "$REPO_ROOT/firmware"
cp "$UF2_OUT" "$REPO_ROOT/firmware/robocar_full_system.uf2"
echo "Built: $UF2_OUT"

echo "[2/2] Checking for Pico W BOOTSEL drive..."
PICO_MOUNT="/run/media/$USER/RPI-RP2"
if [ -d "$PICO_MOUNT" ]; then
    cp "$UF2_OUT" "$PICO_MOUNT/"
    sync
    echo "Flashed to $PICO_MOUNT!"
else
    echo "RPI-RP2 not mounted. Hold BOOTSEL while plugging in Pico W, then copy:"
    echo "  cp \"$UF2_OUT\" \"/run/media/$USER/RPI-RP2/\""
fi