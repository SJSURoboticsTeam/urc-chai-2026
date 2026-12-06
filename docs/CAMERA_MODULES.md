# Camera modules (Pi Zero 2 W + imx219 over PoE)

Updated 2026-12-02. **Plug and play:** plug a module and a laptop into the switch,
then read the stream by name. No server, no static IPs, no VLANs, no password to view.

    rtsp://<id>.local:8554/cam      H.264 1280x960 @30, no login
    http://<id>.local:8889/cam      same stream in a browser (WebRTC; HLS on :8888)
    dns-sd -B _rover-module._tcp    lists every module on the network (macOS)
    avahi-browse -rt _rover-module._tcp   (Linux / Jetson)

Switch settings: `docs/NETWORK_SWITCH.md` (must be in **NO VLANS** for this).

**Make a new module: `scripts/camera_module/image/README.md`** (flash the golden
image with `flash_module.sh <image> <id> [flip]`, plug in). All three modules run
the same generic image; per-module settings live in `bootfs/module.txt`.

## Status (verified 2026-12-02, switch NO VLANS, laptop on port 8)
| ID | Stream | Notes |
|---|---|---|
| `scout` | OK, 32 fps by name, browser OK | image rotated 90 deg (camera only flips 180): rotate in the consumer |
| `feet` | OK, 32 fps by name | HFlip+VFlip on. Was `feet-2.local` (avahi name clash), fixed |
| `module2` | OK by name (17 fps measured in a dim room) | camera was not detected until the ribbon was reseated (it worked loose during SD swaps) |

## How a module works (details: `scripts/camera_module/image/README.md`)
- **Boot:** `module-boot.service` reads `bootfs/module.txt` every boot and writes
  hostname, network profile, discovery record, stream config and SSH host keys
  (keys generated once, kept in `bootfs/module-keys/`). cloud-init is disabled.
- **Network:** NetworkManager profile `flat` on `eth0`: DHCP if a server exists,
  else a fixed link-local IPv4 `169.254.<mac5>.<mac6>`, plus IPv6 link-local.
  Works on a bare switch with nothing else on it. The old VLAN profiles are removed.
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
- **All modules were at 169.254.0.0 (fixed 2026-12-05).** module-boot ran before the
  USB ethernet adapter appeared, read no MAC and derived the address from zeros, so
  every module claimed the same address. RTSP by name still worked (over IPv6), but
  WebRTC in the browser failed ("peer connection closed") because MediaMTX offered
  169.254.0.0. module-boot now waits up to 30 s for eth0 (fallback: Pi serial) and
  exits 0. Applied to feet (verified: 169.254.48.242, correct WebRTC candidate).
  **scout, module2 and the golden image still have the old script**: update them
  (copy `image/module-boot.sh` + `.service` into `/media/root-ro`, reboot) and recapture.
- Pi clocks are wrong (no RTC, no NTP): add time sync.
- A raw image of scout (pre-flat) is in `~/pi-images/` on the operator Mac (not in git).

## Next
1. Golden image captured 2026-12-02 from scout's 16 GB card:
   `~/pi-images/camera-module-20261202.img.gz` on the operator Mac (1.95 GB, not in git;
   sha256 `c1a7d5ed317657aca67dedb7e675200874776c2a91ed3260caaa59e80f438720`).
   `flash_module.sh` not yet tested on a spare card (the card reader wasn't detected).
2. Check module2's frame rate in normal light (17 fps vs 32 on the others).
3. Small laptop command: list modules, open streams.
6. Key-only SSH; time sync (chrony); hardware watchdog.
7. Dashboard / ROS: browse `_rover-module._tcp` and pull (Jetson on the switch;
   container needs host networking for `.local`).
8. Remove `cam.sh` from the image.
