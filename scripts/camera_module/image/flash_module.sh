#!/bin/bash
# Make a new camera module card from the golden image.
#   sudo ./flash_module.sh <image.img.gz> <id> [flip]
# Then put the card in a Pi Zero 2 W with an imx219, plug it into the switch:
#   rtsp://<id>.local:8554/cam   http://<id>.local:8889/cam
set -euo pipefail
IMG=${1:?usage: flash_module.sh <image.img.gz> <id> [flip]}; ID=${2:?id}; FLIP=no; [ "${3:-}" = flip ] && FLIP=yes
echo "$ID" | grep -qE '^[a-z0-9-]+$' || { echo "id: lowercase letters, digits, dashes only"; exit 1; }
HERE=$(cd "$(dirname "$0")" && pwd)
DISKS=$(diskutil list external physical | awk '/^\/dev\/disk/ {print $1}')
[ "$(echo "$DISKS" | grep -c disk)" = 1 ] || { echo "need exactly one external disk, found: $DISKS"; exit 1; }
D=$DISKS
diskutil list $D
read -r -p "ERASE $D and write module '$ID' (flip=$FLIP)? [y/N] " a; [ "$a" = y ] || exit 1
diskutil unmountDisk $D
gunzip -c "$IMG" | dd of=${D/disk/rdisk} bs=4m status=progress
sync; sleep 2; diskutil mountDisk $D >/dev/null 2>&1 || true
B=$(diskutil info ${D}s1 | awk -F': *' '/Mount Point/ {print $2}')
[ -d "$B" ] || { sleep 3; diskutil mount ${D}s1 >/dev/null; B=$(diskutil info ${D}s1 | awk -F': *' '/Mount Point/ {print $2}'); }
rm -rf "$B/module-keys" "$B/module-status.txt"
cp "$HERE/module.txt" "$B/module.txt"
sed -i '' "s/^id=.*/id=$ID/; s/^flip=.*/flip=$FLIP/" "$B/module.txt"
grep -E '^(id|flip)=' "$B/module.txt"
sync; diskutil eject $D
echo "done: card for '$ID' is ready"
