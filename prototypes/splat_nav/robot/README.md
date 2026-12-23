# Splat-map navigation for the rover

The rover localizes in the phone-scanned room map (camera + L2 LiDAR), plans with a PRM, avoids objects that are not in the map, and shows it all in Foxglove.

| Folder | What is in it |
|---|---|
| `onboard/` | Runs on the robot. `drive_node.py` (state machine, stops), `planner.py` (obstacle map + PRM), `brain.py` (planner process), `safety.py` (whole-body collision check), `lidar_track.py` (L2 position), `ground_pose.py` (camera mount, pose solver), `viz_node.py` (dashboard topics) |
| `offboard/` | Runs on the Mac. `vps_client.py` turns camera frames into positions |
| `calibration/` | Sensor mounts: scripts, recorded inputs in `data/`, accepted values in `results/` and `mounts.json`, robot model before/after in `urdf/` |
| `dashboard/` | Foxglove layout |
| `tools/` | `deploy.sh`, `drive.sh`, run plots, can measurements |
| `tests/` | Accuracy, wrong-place, edge-noise, can-strike replay, and round-trip simulation |
| `runs/` | One folder per drive: `log.json`, `map.npz`, `camera_fixes.log`, camera `frames/`, `route.png` |
| `data/` | Recorded frames and scans the tests and calibration use |
| `archive/` | Superseded scripts, kept for reference |

## Setup
Copy `local.env.example` to `local.env` and fill in the robot's SSH address and the LED Pi's. It stays out of git.

## Drive
```
tools/deploy.sh                       # after any change to onboard/ or calibration/results, or a robot reboot
tools/drive.sh look                   # wheels off: localize and plan only
tools/drive.sh trip --live            # wheels-off check, then weights and back
tools/drive.sh hop --live --leg .3    # short test move
```
`tools/stop.sh` stops the dashboard publisher. Run it before the Point-LIO stack: both publish the robot's position.
Keep someone at the physical stop. Foxglove's E-STOP and teleop also stop it. `--need-led` refuses to move unless the strip confirms blue.
Goal, facing point and home are in metres in the map frame (`--goal`, `--face`, `--home`).

## Watch it
Foxglove: connect to `ws://<robot tailscale address>:8765`, import `dashboard/foxglove_splat_layout.json`.
Green = route, blue = trail, red = objects not in the map, magenta = weights.

## Recalibrate (after moving a sensor)
1. Measure the lens height; record a frame (`tools/camera_grab.py`) and a scan (`onboard/scan_rec.py`) at 3 or more standing spots with different headings.
2. Set height and x/y in `onboard/ground_pose.py`, then run `calibration/pivot.py` (offset should be about 0) and `calibration/lidar_val.py` (each held-out spot within about 3 cm).
3. Accept: copy `results/lcal_new.npz` over `results/lcal.npz`, update `mounts.json`, run `calibration/update_urdf.py <robot.urdf.xacro>`.

## Known limits
- Camera positions are computed on the Mac, so the Wi-Fi link is needed.
- Obstacles come from the forward camera only: nothing to the sides or behind, and little below about 3 cm.
- The L2 reads about 11.5 cm long. Corrected here (`lcal.npz`), not in the team's `/lidar/points`.
- The simulator did not reproduce the 2026-12-22 can strike (run `full1`); `tests/replay_hit.py` replays the real one.
- `tests/test_core.py`, `test_ground.py`, `test_planner.py`, `test_gap.py` and `sim_trip.py` cover earlier versions and were not rerun after the reorganisation.
