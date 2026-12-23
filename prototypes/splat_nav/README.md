> Prototype from 2026-12-22, separate from the Point-LIO, RTAB-Map and Nav2 chain; colcon skips this folder. Do not run both at once: each publishes the robot's position.
> Not in git because the repo is public: phone scans, room maps (`atlas/`), recorded frames (`robot/data/`), drive logs (`robot/runs/`), `robot/archive/`, and `robot/calibration/results/lcal.npz`, which contains the room map. Ask Ahmad for them; driving and most tests need them.

# Splat/LiDAR maps for robot localization

    ./make_map.sh <scene> [--splat]     # scans per scene are listed in scenes.json

Put a new scan folder in `data/`, add it to `scenes.json` (new scene, or another session of an existing one), and run it.
Output: `atlas/<scene>.npz` (keyframes, metric landmarks, LiDAR cloud, floor height) and optional `work/splat_<scan>_final/final.ply`.

## On the robot
Driving, calibration, dashboard, tests and run logs: [robot/README.md](robot/README.md). What changed and when: [CHANGELOG.md](CHANGELOG.md).
`robot/archive/vps_node.py` is an earlier ROS node that was never run on the robot; `robot/onboard/drive_node.py` replaced it.

## Pose checks before a fix is used
These are for the map tools in `src/`; the driving client has its own, in `robot/offboard/vps_client.py`.
>=40 inliers at ratio >.25, upright, at floor height, >=50% of measured depth on mapped surfaces, consistent with the filter.
Start-up and recovery need 3 agreeing fixes. Landmarks seen through repeatedly are retired; well-localized new views are added
(in memory only: a restart returns to the saved bundle).

## Tests
`src/eval_loc.py` day->night localization, `src/eval_low.py` floor-height views, `src/eval_change.py` adaptation,
`src/eval_scene.py` room recognition, `src/calib_verify.py` pose check, `src/lidar_loc.py` simulated L2, `robot/tests/` driving.
