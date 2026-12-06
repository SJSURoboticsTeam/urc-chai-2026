#!/bin/bash
# /usr/local/sbin/module-boot : runs every boot, before networking.
# Reads /boot/firmware/module.txt and configures this camera module.
# Everything it writes lands in the RAM overlay, so the boot file is the only
# source of truth (the root filesystem stays read-only and identical on every card).
CFG=/boot/firmware/module.txt
BOOT=/boot/firmware
# eth0 is a USB adapter: it can appear seconds after this runs. Wait for it, or every
# module would derive the same address from an all-zero MAC (seen: all at 169.254.0.0).
MAC=""
for i in $(seq 1 60); do
  MAC=$(cat /sys/class/net/eth0/address 2>/dev/null)
  [ -n "$MAC" ] && [ "$MAC" != 00:00:00:00:00:00 ] && break
  MAC=""; sleep 0.5
done
if [ -z "$MAC" ]; then   # no eth0 after 30 s: derive from the Pi's serial (still unique)
  S=$(awk '/^Serial/{print $3}' /proc/cpuinfo | tail -c 7)
  MAC="02:00:00:${S:0:2}:${S:2:2}:${S:4:2}"
  echo "module-boot: eth0 not found, using serial $MAC" > /dev/kmsg 2>/dev/null || true
fi
M5=$((16#$(echo $MAC | cut -d: -f5))); M6=$((16#$(echo $MAC | cut -d: -f6)))
# 169.254.0.x and 169.254.255.x are reserved (RFC 3927)
[ $M5 -eq 0 ] && M5=1; [ $M5 -eq 255 ] && M5=254
id=""; flip=no; width=1280; height=960; fps=30; bitrate=2500000
if [ -f "$CFG" ]; then
  while IFS='=' read -r k v; do
    k=$(echo "$k" | tr -d ' \r'); v=$(echo "$v" | tr -d ' \r')
    case "$k" in id|flip|width|height|fps|bitrate) eval "$k=\"\$v\"";; esac
  done < <(grep -E '^[a-z]+=' "$CFG")
fi
id=$(echo "$id" | tr -cd 'a-zA-Z0-9-' | tr A-Z a-z)
[ -z "$id" ] || [ "$id" = newcam ] && id="cam-$(printf %02x%02x $M5 $M6)"

# hostname = module ID
echo "$id" > /etc/hostname; hostname "$id"
sed -i "/^127.0.1.1/d" /etc/hosts; echo "127.0.1.1 $id" >> /etc/hosts

# SSH host keys: made once per card, kept on the boot partition (mounted ro; remount briefly)
if [ ! -s $BOOT/module-keys/ssh_host_ed25519_key ]; then
  mount -o remount,rw $BOOT && RW=1
  mkdir -p $BOOT/module-keys
fi
for t in ed25519 rsa ecdsa; do
  [ -s $BOOT/module-keys/ssh_host_${t}_key ] || ssh-keygen -q -t $t -N "" -C "$id" -f $BOOT/module-keys/ssh_host_${t}_key
  cp $BOOT/module-keys/ssh_host_${t}_key $BOOT/module-keys/ssh_host_${t}_key.pub /etc/ssh/
  chmod 600 /etc/ssh/ssh_host_${t}_key; chmod 644 /etc/ssh/ssh_host_${t}_key.pub
done

# network: plain eth0, DHCP if available, else link-local from the MAC, + IPv6 link-local
cat > /etc/NetworkManager/system-connections/flat.nmconnection <<NM
[connection]
id=flat
uuid=6d0c6b6e-0000-4000-8000-$(echo $MAC | tr -d :)
type=ethernet
interface-name=eth0
autoconnect-priority=100

[ethernet]

[ipv4]
method=auto
may-fail=true
dhcp-timeout=10
address1=169.254.$M5.$M6/16

[ipv6]
method=link-local

[proxy]
NM
chmod 600 /etc/NetworkManager/system-connections/flat.nmconnection

# discovery record
cat > /etc/avahi/services/rover-module.service <<AV
<?xml version="1.0" standalone='no'?>
<!DOCTYPE service-group SYSTEM "avahi-service.dtd">
<service-group>
  <name replace-wildcards="no">$id</name>
  <service>
    <type>_rover-module._tcp</type>
    <port>8554</port>
    <txt-record>id=$id</txt-record>
    <txt-record>type=camera</txt-record>
    <txt-record>path=/cam</txt-record>
    <txt-record>proto=rtsp</txt-record>
    <txt-record>web=8889</txt-record>
  </service>
</service-group>
AV

# stream config
F=false; [ "$flip" = yes ] || [ "$flip" = true ] || [ "$flip" = 1 ] && F=true
sed -e "s/@WIDTH@/$width/; s/@HEIGHT@/$height/; s/@FPS@/$fps/; s/@BITRATE@/$bitrate/; s/@FLIP@/$F/g" \
  /etc/mediamtx-cam.yml.in > /etc/mediamtx-cam.yml
echo "module-boot: id=$id flip=$F ll=169.254.$M5.$M6" > /dev/kmsg 2>/dev/null || true
[ -n "$RW" ] && { sync; mount -o remount,ro $BOOT; }
exit 0
