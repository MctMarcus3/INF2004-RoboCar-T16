#!/usr/bin/env bash
# Download official build dependencies into this checkout; no system install.
set -euo pipefail
task_root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$task_root"
toolchain=arm-gnu-toolchain-15.2.rel1-darwin-arm64-arm-none-eabi
if [[ "$(uname -s)-$(uname -m)" != Darwin-arm64 ]]; then
    echo 'This dependency helper targets Apple Silicon macOS.' >&2
    exit 1
fi
mkdir -p .toolchains
if [[ ! -x ".toolchains/$toolchain/bin/arm-none-eabi-gcc" ]]; then
    curl --fail --location --retry 2 \
        "https://armkeil.blob.core.windows.net/developer/files/downloads/gnu/15.2.rel1/binrel/$toolchain.tar.xz" \
        --output ".toolchains/$toolchain.tar.xz"
    tar -xJf ".toolchains/$toolchain.tar.xz" -C .toolchains
fi
if [[ ! -d sdk/pico-sdk ]]; then
    git clone --depth 1 --branch 2.3.1 https://github.com/raspberrypi/pico-sdk.git sdk/pico-sdk
fi
git -C sdk/pico-sdk submodule update --init --depth 1 lib/tinyusb lib/cyw43-driver lib/lwip
".toolchains/$toolchain/bin/arm-none-eabi-gcc" --version
