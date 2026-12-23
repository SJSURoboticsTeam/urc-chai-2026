# Changelog

## 2026-12-22: mapping, calibration and first autonomous drives

### Result
The rover drove from its start to the weights and back three times, using the phone-scanned map, its camera and its L2 LiDAR.

| Trip | Route | Contact |
|---|---|---|
| 1 | Out through the cans, back around the end | Pushed one can about 21 cm; it stayed upright |
| 2 | Around the end both ways (cans rearranged) | None; closest 3.0 cm to a mapped obstacle |
| 3 | Out through the cans, back around the end | None; closest 4.8 cm to a mapped obstacle |

### Maps
- Two living-room scans (day and night) aligned into one map; a separate bedroom map.
- Final splats trained for all three scans. These use every photo, so they have no held-out score.
- On held-out night views, the LiDAR prior beat camera-only: depth error 2.3 cm against 7.0 cm, coverage 83% against 58%, PSNR 20.1 against 19.4.
- Localization uses the feature map and the LiDAR cloud. The splats are not used while driving.

### Calibration
| | Robot model before | Measured |
|---|---|---|
| Camera height above floor | 20.7 cm | 10.5 cm |
| Camera ahead of / left of the turn pivot | 2.9 / 0 cm | 14.5 / 5.2 cm |
| L2 ahead of / left of the pivot, height | 9.6 / 0 / 13.3 cm | 11.0 / -0.6 / 12.0 cm |
| L2 tilt | | 6.5° from the old value |
| L2 range error | | reads 11.5 cm long |
| D435i depth | | 1/z_true = 1/z - 0.0411 |

L2 positions held out of the fit landed within 3 cm and 1° of the camera's.

### Driving software (`robot/`)
- PRM planner with an exhaustive grid search as backup, on a 2 cm obstacle map updated from live depth.
- Camera and LiDAR positions fused with the gyro; planning and LiDAR matching run in their own processes.
- Whole-body collision check on every command, slower in tight gaps, and stops for: e-stop, teleop, stale camera, lost link, lost position, gyro mismatch, time limit.
- Foxglove view: coloured room, route, trail, new obstacles, robot.
- `tools/drive.sh` always checks with the wheels off before a live drive.

### Problems found and fixed
- Planning stalled the control loop for up to 0.5 s, so the heading lagged and obstacles smeared. Moved to its own process.
- The wrong camera position in the robot model put the planned body about 13 cm off.
- An uneven floor leans the robot about 1°, which made good camera fixes fail. The solver now allows a small lean.
- Trip 1 can strike: only the strip straight ahead was checked, not the corners during a turn. Added the whole-body check.
- Trip 2 detour: the openings were 44-48 cm for a 22 cm body, but the planner's margin on a 4 cm map ruled them out. Now 2 cm cells and a margin that matches the body.
- The camera's false depth points behind objects closed real openings. Now filtered.
- A colon in a robot-model comment crash-looped `robot-description` for about two minutes. `update_urdf.py` now refuses colons.

### Still open
- **LED:** the strip was never blue. Its Pi was unreachable at both known addresses. The driver sends blue as soon as it can reach it.
- Camera positions are computed on the Mac, so the robot is not yet independent of Wi-Fi.
- Only the forward camera sees obstacles: nothing beside or behind, and little below about 3 cm.
- The L2 range error is corrected only in this project, not in the team's `/lidar/points`.
- The team's Point-LIO, RTAB-Map and Nav2 have not been run with the new sensor mounts.
- The L2's network profile and the house Wi-Fi share an address range. It worked today; it can break the connection.
- Finished pose is 6-7 cm from the requested home.
- The simulator did not reproduce the can strike, so its pass rate is weak evidence.
