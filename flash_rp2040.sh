#!/usr/bin/env bash
# Graba el firmware del RP2040. Conectalo manteniendo BOOT apretado (aparece
# la unidad RPI-RP2) y corre este script.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/firmware"
DEV=$(lsblk -rno PATH,LABEL | awk '$2=="RPI-RP2"{print $1; exit}')
[ -n "$DEV" ] || { echo "No veo la unidad RPI-RP2: conecta el RP2040 con BOOT apretado."; exit 1; }
MNT=$(findmnt -rno TARGET "$DEV" || true)
[ -n "$MNT" ] || MNT=$(udisksctl mount -b "$DEV" | sed -n 's/.* at //p')
cp sugar_bt_rp2040.uf2 "$MNT"/ && sync
echo "RP2040 grabado: se reinicia solo como Sugar BT Dongle."
