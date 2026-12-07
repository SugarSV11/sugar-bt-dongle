#!/usr/bin/env bash
# Compila el firmware del RP2040 usando el SDK y el compilador que trae arduino-pico.
# Cambia las rutas con PICO_SDK_PATH / PICO_TOOLCHAIN_PATH / PICOTOOL_BIN_DIR si hace falta.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
AP="$HOME/.arduino15/packages/rp2040"
export PICO_SDK_PATH="${PICO_SDK_PATH:-$(ls -d "$AP"/hardware/rp2040/*/pico-sdk | sort -V | tail -1)}"
export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-$(ls -d "$AP"/tools/pqt-gcc/*/ | sort -V | tail -1)}"
export PICOTOOL_BIN_DIR="${PICOTOOL_BIN_DIR:-$(ls -d "$AP"/tools/pqt-picotool/*/ | sort -V | tail -1)}"
cmake -S . -B build -G "Unix Makefiles" -DCMAKE_BUILD_TYPE=Release \
      -Dpicotool_DIR="$PWD/cmake/picotool"
cmake --build build -j"$(nproc)"
cp build/sugar_bt_rp2040.uf2 .
echo "Listo: $PWD/sugar_bt_rp2040.uf2"
