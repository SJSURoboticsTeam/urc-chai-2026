# Camera module image: make a new camera in 3 steps

Every module runs the same read-only image. The only per-module settings are in
`module.txt` on the card's boot partition (shows up as `bootfs` on any laptop).

## Make a new module
1. Flash: `sudo ./flash_module.sh ~/pi-images/camera-module-YYYYMMDD.img.gz <id> [flip]`
   (or flash the image with any tool, then edit `bootfs/module.txt`: `id=`, `flip=`).
2. Put the card in a Pi Zero 2 W with an imx219 camera, plug it into the PoE switch
   (switch in NO VLANS, see `docs/NETWORK_SWITCH.md`).
3. Watch it (about 40 s after power):
   - list modules: `dns-sd -B _rover-module._tcp` (macOS), `avahi-browse -rt _rover-module._tcp` (Linux)
   - browser: `http://<id>.local:8889/cam`   (HLS: `http://<id>.local:8888/cam`)
   - VLC/ffplay: `rtsp://<id>.local:8554/cam`

No password to view. To change a module's ID or flip later: edit `module.txt` on
its card (or over SSH, remount `/boot/firmware` rw) and reboot.

## module.txt
    id=scout        # lowercase letters/digits/dashes; becomes <id>.local
    flip=no         # yes = rotate 180 (camera mounted upside down)
    width=1280  height=960  fps=30  bitrate=2500000   (optional, one per line)

Missing or `id=newcam` -> the module names itself `cam-<last 4 MAC hex>`.

## What runs on the Pi
- `module-boot.service` (every boot, before networking): reads `module.txt`, sets
  hostname, SSH host keys (generated once, stored in `bootfs/module-keys/`), a
  plain `eth0` network profile (DHCP, else link-local `169.254.<mac>`; IPv6
  link-local), the `_rover-module._tcp` discovery record, and the stream config.
  It writes `bootfs/` only when making keys.
- `mediamtx-cam.service`: MediaMTX with the Pi camera: RTSP :8554, WebRTC :8889, HLS :8888.
- avahi (`<id>.local`, eth0 only), ssh. cloud-init is disabled.
- Root is read-only (`overlayroot=tmpfs`): power can be cut any time.

## Make or update the golden image
- Change a working module (persist through `/media/root-ro`, see `make_module.sh`),
  then put its card in the Mac: `sudo ./capture_image.sh` -> `~/pi-images/camera-module-<date>.img.gz`.
- `make_module.sh <id> [flip]` (run on a Pi as root) converts an existing camera Pi to this
  design; needs MediaMTX installed first (`../install.sh`).
- Image size = source card size (16 GB from scout): target cards must be >= 16 GB.

## Admin
SSH: `robo@<id>.local` (password in the team doc). Logs: `journalctl -u module-boot -u mediamtx-cam`.
