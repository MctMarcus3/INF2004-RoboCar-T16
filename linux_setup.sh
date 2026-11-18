#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK_DIR="${PICO_SDK_PATH:-$REPO_ROOT/sdk/pico-sdk}"

echo "[1/4] Installing EndeavourOS build, MQTT, and Python (uv) packages..."
sudo pacman -S --needed --noconfirm \
    base-devel git cmake \
    arm-none-eabi-gcc arm-none-eabi-newlib \
    mosquitto uv tk

echo "[2/4] Granting serial port access (/dev/ttyACM*) via uucp group..."
if ! id -nG "$USER" | grep -qw uucp; then
    sudo usermod -aG uucp "$USER"
    echo "Added $USER to uucp (log out and back in once if /dev/ttyACM0 says Permission denied)."
fi

echo "[3/4] Setting up Raspberry Pi Pico SDK at $SDK_DIR..."
if [ ! -d "$SDK_DIR/.git" ]; then
    mkdir -p "$(dirname "$SDK_DIR")"
    git clone --branch 2.1.1 --depth 1 https://github.com/raspberrypi/pico-sdk.git "$SDK_DIR"
fi
git -C "$SDK_DIR" submodule update --init --depth 1 lib/tinyusb lib/cyw43-driver lib/lwip

echo "[4/4] Making helper scripts executable..."
chmod +x "$REPO_ROOT/linux_setup.sh" \
         "$REPO_ROOT/linux_build.sh" \
         "$REPO_ROOT/run_dashboard_uv.sh" \
         "$REPO_ROOT/barcode_mapper.py"

echo "Done! Next: run ./build_endeavouros.sh to compile the firmware."