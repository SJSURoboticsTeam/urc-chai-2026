# Camera modules (Pi Zero 2 W + imx219 over PoE)

Updated 2026-12-02. Goal: **plug and play through a network switch.** The Pi
serves, consumers pull, modules are found by name (mDNS), no server, no static IPs.

    rtsp://<hostname>.local:8554/cam    H.264 1280x960 @30

Switch settings: see `docs/NETWORK_SWITCH.md`.

## Design
- Old: each Pi pinged `192.168.5.2` then *pushed* RTSP to a server there
  (`cam.sh` + ffmpeg). No server/alias = no camera; consumers needed IPs from a table.
- New: each Pi runs MediaMTX with the built-in `rpiCamera` source
  (`mediamtx-cam.service`). Self-contained, works on a bare switch.
- Pi Zero 2 W, aarch64, Pi OS (pi-gen 2025-12-04), cloud-init on the boot partition.

## Status (2026-12-02)
| Module | State |
|---|---|
| scout | Converted + verified 30 fps, survives reboot. Image rotated 90 deg (camera only flips 180) -> rotate in consumer |
| feet | Converted + verified, HFlip+VFlip. mDNS name `feet-2.local` (collision with `feet`); advertises both after reboot |
| module2 | Stream works (new setup, 30 fps, `192.168.1.46`/`192.168.5.46`) but **SSH is closed**: card needs a cloud-init pass that persists `ssh`/`avahi` enables (see below) |

## Read-only root (IMPORTANT)
Pis boot `overlayroot=tmpfs`: writes to `/` are lost on reboot. Persist via the
lower layer: `mount -o remount,rw /media/root-ro`, write under that tree, sync,
remount ro (remount ro may report "busy"; a reboot finishes it).
`scripts/camera_module/install.sh <host> [flip]` does this. The Pis have no
internet; copy the linux_arm64 `mediamtx` binary from a laptop.

## Network findings
- Pis had `eth0.10` (192.168.1.x) and `eth0.50` (192.168.5.x) VLAN interfaces via
  NetworkManager (`/etc/NetworkManager/system-connections/10|50.nmconnection`),
  base `eth0` IP disabled. Hostnames and the IP table: team doc.
- Flattening `scout` live (DHCP + link-local on plain `eth0`, VLANs deleted) was
  tried while the switch was in Basic 802.1Q (Mac on a trunk port); it was
  unreachable and a power cycle restored it. Cause: switch VLAN mode, not the Pi.
  Re-test with the switch in NO VLANS. Safe test pattern: change live (RAM only),
  verify, then persist via `/media/root-ro`; a power cycle undoes it.
- Pi clocks are wrong (no RTC, no NTP reachable).
- cloud-init `network-config` on module2's card is `eth0 dhcp4/dhcp6` + wifi.

## module2 card notes (cloud-init)
`user-data` on the boot partition sets hostname `module2`, user `robo` (password
and the operator Mac's SSH key). cloud-init re-runs only when `meta-data`
`instance-id` changes. cloud-init's `enable_ssh` and avahi enables land in the
overlay (RAM), so they vanish on the next reboot unless persisted via
`/media/root-ro` (symlinks in `multi-user.target.wants`). Procedure used:
bump `instance-id`, boot, log in, persist shadow/hostname/ssh host keys/ssh.service/
avahi-daemon into `/media/root-ro`, copy `/var/lib/cloud`.
Original cloud-init files: `module2-card/` in the session scratchpad (not in git).

## Files (`scripts/camera_module/`)
`mediamtx-cam.yml`, `mediamtx-cam.service`, `install.sh <host> [flip]`, `README.md`
(installed on each Pi as `/etc/CAMERA_MODULE.md`, referenced from motd).

## Test from a laptop
    ffprobe -rtsp_transport tcp rtsp://scout.local:8554/cam
    ffplay  -rtsp_transport tcp rtsp://scout.local:8554/cam

## Remaining
1. module2: persist SSH/avahi, then `install.sh`-equivalent already live; add key auth.
2. Re-test flat network on `scout` with switch in NO VLANS; then feet, module2.
3. ID service record (`_rover-module._tcp`, TXT id/type/path) via avahi, one file/module.
4. Time sync (chrony to Base Pi/Jetson), hardware watchdog, key-only SSH.
5. Dashboard / ROS: browse `_rover-module._tcp` and pull (Jetson must be on the switch;
   container needs host networking for `.local`, else DHCP reservation).
6. Rotate `scout` 90 deg in the consumer; fix `feet` mDNS name clash.
7. Golden SD image from a tested module; clone for spares. A raw image of scout
   was pulled to `~/pi-images/scout-2026-12-02.img.gz` (not in git).
8. Retire `cam-stream.service`/`cam.sh` (disabled on all three, scripts still on disk).
