#!/bin/bash
# Capture a golden camera-module image from an SD card in this Mac's reader.
#   sudo ./capture_image.sh [output.img.gz]
# Use a card from a working module (e.g. scout). Its own module.txt and SSH keys
# are removed by flash_module.sh when the image is written to a new card.
set -euo pipefail
OUT=${1:-$HOME/pi-images/camera-module-$(date +%Y%m%d).img.gz}
DISKS=$(diskutil list external physical | awk '/^\/dev\/disk/ {print $1}')
[ "$(echo "$DISKS" | grep -c disk)" = 1 ] || { echo "need exactly one external disk, found: $DISKS"; exit 1; }
D=$DISKS; diskutil list $D | grep -q bootfs || { echo "$D has no bootfs partition, not a module card"; exit 1; }
diskutil list $D
read -r -p "Capture $D to $OUT ? [y/N] " a; [ "$a" = y ] || exit 1
mkdir -p "$(dirname "$OUT")"
diskutil unmountDisk $D
dd if=${D/disk/rdisk} bs=4m status=progress | gzip -1 > "$OUT"
chown "${SUDO_USER:-$USER}" "$OUT"
shasum -a 256 "$OUT" | tee "$OUT.sha256"
diskutil eject $D
echo "golden image: $OUT"
