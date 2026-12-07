#!/usr/bin/env bash
# Graba el firmware del ESP32. Conecta el ESP32 a la PC por SU propio USB
# (desconecta antes el cable 5V del RP2040). Uso: ./flash_esp32.sh [/dev/ttyUSB0]
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/firmware"
PORT="${1:-/dev/ttyUSB0}"
ESPTOOL="${ESPTOOL:-$(command -v esptool || echo "$HOME/.platformio/packages/tool-esptool/esptool")}"
"$ESPTOOL" --chip esp32 --port "$PORT" --baud 115200 write-flash -z \
    0x1000 esp32_bootloader.bin 0x8000 esp32_partitions.bin 0x10000 esp32_app.bin
echo "ESP32 grabado. Ahora desconectalo de la PC y cablealo al RP2040."
