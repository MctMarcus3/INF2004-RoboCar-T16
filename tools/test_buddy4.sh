#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd "$(dirname "$0")/.." && pwd)
if [[ $(uname -s) == Darwin ]]; then
    sdk_path=$(xcrun --sdk macosx --show-sdk-path)
    compiler_path=$(xcrun --sdk macosx --find clang)
    make -C "$project_dir/tests" clean
    make -C "$project_dir/tests" test CC="$compiler_path" \
        CFLAGS="-std=c11 -Wall -Wextra -Wpedantic -Werror -O2 -isysroot $sdk_path"
else
    make -C "$project_dir/tests" clean
    make -C "$project_dir/tests" test
fi
