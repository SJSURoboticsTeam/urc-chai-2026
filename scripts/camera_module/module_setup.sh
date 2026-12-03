#!/bin/bash
# Make a camera module plug-and-play. Run ON THE PI as root:
#   sudo bash module_setup.sh <id> [ssh-pubkey]
# - flat network: plain eth0 profile (DHCP, link-local IPv4 fallback, IPv6 link-local),
#   removes the netplan profile that disables eth0 (old VLAN profiles are kept as fallback)
# - ID record: avahi service _rover-module._tcp (id/type/path/proto)
# - avahi only on eth0 (VLAN sub-interfaces made it rename itself "<id>-2")
# - optional SSH public key for robo
# Writes through /media/root-ro (overlayroot) so it survives reboot; reboot to apply.
set -e
ID=${1:?usage: module_setup.sh <id> [ssh-pubkey]}; KEY=${2:-}
R=/media/root-ro; [ -d $R/etc ] || R=""          # also works on a non-overlay Pi
MAC=$(cat /sys/class/net/eth0/address)
LL="169.254.$((16#$(echo $MAC | cut -d: -f5))).$((16#$(echo $MAC | cut -d: -f6)))"
[ -n "$R" ] && mount -o remount,rw $R

NMC=$R/etc/NetworkManager/system-connections/flat.nmconnection
cat > $NMC <<NM
[connection]
id=flat
uuid=$(cat /proc/sys/kernel/random/uuid)
type=ethernet
interface-name=eth0
autoconnect-priority=100

[ethernet]

[ipv4]
method=auto
may-fail=true
dhcp-timeout=10
address1=$LL/16

[ipv6]
method=link-local
addr-gen-mode=default

[proxy]
NM
chmod 600 $NMC
mkdir -p $R/root/netcfg-backup && cp -a $R/etc/netplan $R/root/netcfg-backup/ 2>/dev/null || true
rm -f $R/etc/netplan/90-NM-*.yaml

mkdir -p $R/etc/avahi/services
cat > $R/etc/avahi/services/rover-module.service <<AV
<?xml version="1.0" standalone='no'?>
<!DOCTYPE service-group SYSTEM "avahi-service.dtd">
<service-group>
  <name replace-wildcards="no">$ID</name>
  <service>
    <type>_rover-module._tcp</type>
    <port>8554</port>
    <txt-record>id=$ID</txt-record>
    <txt-record>type=camera</txt-record>
    <txt-record>path=/cam</txt-record>
    <txt-record>proto=rtsp</txt-record>
  </service>
</service-group>
AV
F=$R/etc/avahi/avahi-daemon.conf
grep -qE "^allow-interfaces=" $F && sed -i 's/^allow-interfaces=.*/allow-interfaces=eth0/' $F \
  || sed -i 's/^#allow-interfaces=.*/allow-interfaces=eth0/' $F

if [ -n "$KEY" ]; then
  mkdir -p $R/home/robo/.ssh
  echo "$KEY" >> $R/home/robo/.ssh/authorized_keys
  sort -u $R/home/robo/.ssh/authorized_keys -o $R/home/robo/.ssh/authorized_keys
  chown -R 1000:1000 $R/home/robo/.ssh; chmod 700 $R/home/robo/.ssh; chmod 600 $R/home/robo/.ssh/authorized_keys
fi
echo "$ID" > $R/etc/hostname
sync
[ -n "$R" ] && { mount -o remount,ro $R 2>/dev/null || echo "(root-ro busy; reboot finishes it)"; }
echo "module $ID: link-local $LL; reboot to apply"
