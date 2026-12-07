#!/usr/bin/env bash
# Graba el firmware del RP2040. Si el dongle ya corre la v4.0.1+, lo pone solo
# en modo grabacion; si no, conectalo con el boton BOOT apretado.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/firmware"

find_dev() { lsblk -rno PATH,LABEL | awk '$2=="RPI-RP2"{print $1; exit}'; }

DEV=$(find_dev)
if [ -z "$DEV" ]; then
    PORT=$(ls /dev/serial/by-id/*Sugar_BT_Dongle* 2>/dev/null | head -1 || true)
    if [ -n "$PORT" ]; then
        echo "Pidiendo al dongle que entre en modo grabacion..."
        stty -F "$PORT" 115200 raw -echo 2>/dev/null || true
        printf 'bootsel' > "$PORT" || true
    fi
    for _ in $(seq 1 50); do DEV=$(find_dev); [ -n "$DEV" ] && break; sleep 0.2; done
fi
[ -n "$DEV" ] || { echo "No veo la unidad RPI-RP2: conecta el RP2040 con BOOT apretado."; exit 1; }
sleep 0.5
MNT=$(findmnt -rno TARGET "$DEV" || true)
[ -n "$MNT" ] || MNT=$(udisksctl mount -b "$DEV" | sed -n 's/.* at //p')
cp sugar_bt_rp2040.uf2 "$MNT"/ && sync
echo "RP2040 grabado: se reinicia solo como Sugar BT Dongle."
