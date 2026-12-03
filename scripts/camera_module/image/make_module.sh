#!/bin/bash
# Turn a camera Pi into the generic "golden" module. Run ON THE PI as root:
#   sudo bash make_module.sh <id> [flip]
# Installs module-boot (reads /boot/firmware/module.txt every boot), disables
# cloud-init and the old VLAN/push setup, and writes module.txt for this card.
# Needs (same folder): module-boot.sh module-boot.service mediamtx-cam.yml.in
# and /usr/local/bin/mediamtx already installed (scripts/camera_module/install.sh).
set -e
ID=${1:?usage: make_module.sh <id> [flip]}; FLIP=no; [ "$2" = flip ] && FLIP=yes
H=$(cd "$(dirname "$0")" && pwd)
R=/media/root-ro; [ -d $R/etc ] || R=""
[ -x $R/usr/local/bin/mediamtx ] || { echo "mediamtx missing: run install.sh first"; exit 1; }
[ -n "$R" ] && mount -o remount,rw $R
install -m755 $H/module-boot.sh       $R/usr/local/sbin/module-boot
install -m644 $H/module-boot.service  $R/etc/systemd/system/module-boot.service
install -m644 $H/mediamtx-cam.yml.in  $R/etc/mediamtx-cam.yml.in
mkdir -p $R/etc/systemd/system/sysinit.target.wants
ln -sf /etc/systemd/system/module-boot.service $R/etc/systemd/system/sysinit.target.wants/module-boot.service
ln -sf /usr/lib/systemd/system/ssh.service $R/etc/systemd/system/multi-user.target.wants/ssh.service
ln -sf /usr/lib/systemd/system/avahi-daemon.service $R/etc/systemd/system/multi-user.target.wants/avahi-daemon.service
ln -sf /etc/systemd/system/mediamtx-cam.service $R/etc/systemd/system/multi-user.target.wants/mediamtx-cam.service
rm -f $R/etc/systemd/system/multi-user.target.wants/cam-stream.service
# one generic image: no per-card state in the root filesystem
touch $R/etc/cloud/cloud-init.disabled 2>/dev/null || true
rm -f $R/etc/NetworkManager/system-connections/10.nmconnection \
      $R/etc/NetworkManager/system-connections/50.nmconnection \
      $R/etc/NetworkManager/system-connections/flat.nmconnection \
      $R/etc/netplan/90-NM-*.yaml $R/etc/avahi/services/rover-module.service
F=$R/etc/avahi/avahi-daemon.conf
grep -qE "^allow-interfaces=" $F && sed -i 's/^allow-interfaces=.*/allow-interfaces=eth0/' $F \
  || sed -i 's/^#allow-interfaces=.*/allow-interfaces=eth0/' $F
: > $R/etc/machine-id
echo newcam > $R/etc/hostname
sync; [ -n "$R" ] && { mount -o remount,ro $R 2>/dev/null || echo "(root-ro busy; reboot finishes it)"; }
# this card's settings (boot partition is mounted read-only)
mount -o remount,rw /boot/firmware
cp $H/module.txt /boot/firmware/module.txt
sed -i "s/^id=.*/id=$ID/; s/^flip=.*/flip=$FLIP/" /boot/firmware/module.txt
sync; mount -o remount,ro /boot/firmware || true
grep -E "^(id|flip)=" /boot/firmware/module.txt
echo "done: reboot to apply"
