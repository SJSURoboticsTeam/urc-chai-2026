# Camera module (Pi Zero 2 W + imx219)

Dumb module: the Pi serves its own camera. Consumers pull; nothing pushes.

    rtsp://<hostname>.local:8554/cam      H.264, 1280x960, 30 fps

## How it works
- Service:  mediamtx-cam.service  (systemd, enabled, Restart=always)
- Binary:   /usr/local/bin/mediamtx   (v1.22.0 arm64, built-in rpiCamera source)
- Config:   /etc/mediamtx-cam.yml     (resolution, fps, bitrate, HFlip/VFlip)
- Logs:     journalctl -u mediamtx-cam -f
- Retired:  cam-stream.service + /home/robo/cam.sh (old push-to-192.168.5.2
            design). Not enabled; script kept as a fallback.
- Network:  untouched (still eth0.10 / eth0.50 VLANs). Plan: flat net + names.

## Read-only root (IMPORTANT)
Root is an overlay (overlayroot=tmpfs): edits to / are lost at reboot.
To make a change persistent, write through the lower layer:

    sudo mount -o remount,rw /media/root-ro
    sudo cp <file> /media/root-ro/etc/mediamtx-cam.yml     # same path under root-ro
    sync; sudo mount -o remount,ro /media/root-ro
    sudo reboot            # live copy is updated only after reboot

To try a change live first, edit /etc/mediamtx-cam.yml (RAM) and
`sudo systemctl restart mediamtx-cam`; copy to /media/root-ro once happy.

## Per-module settings
| Module | Orientation fix |
|--------|-----------------|
| scout  | image rotated 90 deg - camera only flips 180; fix in the consumer |
| feet   | HFlip+VFlip true (mounted upside-down) |

## Check
    ffprobe rtsp://<hostname>.local:8554/cam
    ffplay  -rtsp_transport tcp rtsp://<hostname>.local:8554/cam

## New module from scratch
Flash same image, set hostname, copy mediamtx + mediamtx-cam.yml +
mediamtx-cam.service via /media/root-ro, enable (symlink in
multi-user.target.wants), reboot. Full recipe: intel_sys docs/CAMERA_MODULES.md
(changed 2026-12-02)
