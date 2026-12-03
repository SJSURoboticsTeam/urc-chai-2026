#!/usr/bin/env bash
# Install the camera-module service on a Pi with the read-only overlay root.
# Usage: install.sh <pi-host> [flip]   (needs mediamtx arm64 binary at $MTX; SSH password via SSH_ASKPASS)
#   flip = rotate image 180 deg (HFlip+VFlip)
set -euo pipefail
HOST=${1:?pi host}; FLIP=${2:-}; HERE=$(cd "$(dirname "$0")" && pwd)
MTX=${MTX:-$HERE/mediamtx}          # download linux_arm64 from github.com/bluenviron/mediamtx/releases
[ -x "$MTX" ] || { echo "need mediamtx arm64 binary at $MTX"; exit 1; }
CFG=$(mktemp); cp "$HERE/mediamtx-cam.yml" "$CFG"
[ "$FLIP" = flip ] && sed -i.bak 's/HFlip: false/HFlip: true/; s/VFlip: false/VFlip: true/' "$CFG"
scp "$MTX" "$CFG" "$HERE/mediamtx-cam.service" "$HERE/README.md" "robo@[$HOST]:/home/robo/"
ssh "robo@$HOST" 'set -e; R=/media/root-ro; sudo systemctl stop cam-stream 2>/dev/null || true
sudo mount -o remount,rw $R
sudo install -m755 mediamtx $R/usr/local/bin/mediamtx
sudo install -m644 $(basename '"$CFG"') $R/etc/mediamtx-cam.yml
sudo install -m644 mediamtx-cam.service $R/etc/systemd/system/mediamtx-cam.service
sudo install -m644 README.md $R/etc/CAMERA_MODULE.md
sudo ln -sf /etc/systemd/system/mediamtx-cam.service $R/etc/systemd/system/multi-user.target.wants/mediamtx-cam.service
sudo rm -f $R/etc/systemd/system/multi-user.target.wants/cam-stream.service
sync; sudo mount -o remount,ro $R; sudo reboot'
