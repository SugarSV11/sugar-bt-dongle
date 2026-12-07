#!/usr/bin/env bash
# Muestra el diagnostico en vivo del dongle (Ctrl+C para salir).
set -euo pipefail
PORT=$(ls /dev/serial/by-id/*Sugar* 2>/dev/null | head -1)
[ -n "$PORT" ] || { echo "No veo el puerto de diagnostico del dongle."; exit 1; }
echo "Leyendo $PORT ..."
stty -F "$PORT" raw -echo 115200
exec cat "$PORT"
