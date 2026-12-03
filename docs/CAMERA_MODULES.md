# Camera modules (Pi Zero 2 W + imx219 over PoE)

Updated 2026-12-02. **Plug and play:** plug a module and a laptop into the switch,
then read the stream by name. No server, no static IPs, no VLANs, no password to view.

    rtsp://<id>.local:8554/cam      H.264 1280x960 @30, no login
    dns-sd -B _rover-module._tcp    lists every module on the network (macOS)
    avahi-browse -rt _rover-module._tcp   (Linux / Jetson)

Switch settings: `docs/NETWORK_SWITCH.md` (must be in **NO VLANS** for this).

## Status (verified 2026-12-02, switch NO VLANS, laptop on port 8)
| ID | Stream | Notes |
|---|---|---|
| `scout` | OK, 32 fps by name | image rotated 90 deg (camera only flips 180): rotate in the consumer |
| `feet` | OK, 32 fps by name | HFlip+VFlip on. Was `feet-2.local` (avahi name clash), fixed |
| `module2` | **camera not detected** | network/ID/SSH OK. `rpicam-hello --list-cameras` -> "No cameras available!". Ribbon likely loose after SD swaps: reseat it |

## How a module works
- **Network:** NetworkManager profile `flat` on `eth0`: DHCP if a server exists,
  else a fixed link-local IPv4 `169.254.<mac5>.<mac6>`, plus IPv6 link-local.
  Works on a bare switch with nothing else on it. The old `eth0.10`/`eth0.50`
  VLAN profiles are still present as a fallback (idle on a flat switch); remove
  them once nobody needs the old network.
- **Name/ID:** hostname = ID. avahi publishes `<id>.local` and a service record
  `_rover-module._tcp` (TXT `id`, `type=camera`, `path=/cam`, `proto=rtsp`).
  avahi is limited to `eth0` (`allow-interfaces=eth0`): with VLAN sub-interfaces
  it heard itself and renamed to `<id>-2`.
- **Stream:** `mediamtx-cam.service` runs MediaMTX v1.22.0 (arm64) with the
  built-in `rpiCamera` source. Config `/etc/mediamtx-cam.yml`. The old push design
  (`cam.sh` -> RTSP server at `192.168.5.2`) is disabled, script kept on disk.
- **Read-only root:** `overlayroot=tmpfs`. Writes to `/` vanish on reboot.
  Persist through `/media/root-ro` (remount rw, write, sync, remount ro).

## Passwords
- Viewing a stream needs **no password** (RTSP is open on the robot network).
  MediaMTX can require a read password later if needed.
- SSH (admin only): user `robo`, password in the team doc. The operator Mac's key
  is installed but key login does not work yet (to investigate). Goal: key-only SSH.

## Add / repair a module
1. Pi with the camera module image (see "Golden image" below), or an existing Pi.
2. `scp scripts/camera_module/module_setup.sh robo@<host>:` then
   `sudo bash module_setup.sh <id> "$(cat ~/.ssh/id_ed25519.pub)"`, then reboot.
   It writes the flat profile, ID record, avahi fix, hostname and key through
   `/media/root-ro`.
3. Camera service: `scripts/camera_module/install.sh <host> [flip]` (copies the
   MediaMTX binary, config, unit). Needs the linux_arm64 MediaMTX binary; the Pis
   have no internet.
4. Check: `dns-sd -B _rover-module._tcp`, `ffplay -rtsp_transport tcp rtsp://<id>.local:8554/cam`.

To reach a Pi that still only has VLAN networking: switch to Basic 802.1Q and put
the laptop on port 1 (VLAN 10), then use `192.168.1.4x`.

## Lessons (2026-12-02)
- **cloud-init** (module2's card has `user-data`/`meta-data`/`network-config` on the
  boot partition) only re-runs when `meta-data` `instance-id` changes, and on an
  overlay root its changes (SSH enable, host keys, password) live in RAM and are
  lost on the next boot. module2 ended up with **0-byte SSH host keys**, so sshd
  never started. Fixed offline: card in a Mac, `debugfs -w` (e2fsprogs) wrote new
  host keys, removed the VLAN/netplan profiles, added the flat profile.
  macOS resets raw-disk permissions often; run debugfs as root in one script.
  Afterwards `e2fsck -fp` fixed free-block counters debugfs left stale.
- First SSH to a new host: use `-oStrictHostKeyChecking=accept-new` when scripting
  with SSH_ASKPASS, otherwise the host-key question gets the password and loops.
- Pi clocks are wrong (no RTC, no NTP): add time sync.
- A raw image of scout (pre-flat) is in `~/pi-images/` on the operator Mac (not in git).

## Next (easier and faster)
1. Reseat module2's camera ribbon; verify `rtsp://module2.local:8554/cam`.
2. **Golden SD image** from scout (flat net, MediaMTX, avahi record, cloud-init
   disabled). New module = flash, set ID, plug in.
3. ID from the boot partition (`module.txt`: id, rotation) so no SSH is needed.
4. **Browser viewing:** enable MediaMTX WebRTC -> `http://<id>.local:8889/cam`.
5. Small laptop command: list modules, open streams.
6. Key-only SSH; time sync (chrony); hardware watchdog.
7. Dashboard / ROS: browse `_rover-module._tcp` and pull (Jetson on the switch;
   container needs host networking for `.local`).
8. Remove the old VLAN profiles and `cam.sh` once all modules are proven.
