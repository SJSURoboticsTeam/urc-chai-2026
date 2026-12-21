# Robot Dashboard

A small web page for watching and driving the robot during tests. It runs in the rover container and serves a single page with status, a capped drive pad, and an e-stop.

For 3D views and sensor plots, use Foxglove (`ws://<robot>:8765`, layout in `src/intel_sys_bringup/config/foxglove_layout.json`). The dashboard covers status and control.

## Start and stop

```bash
scripts/dashboard.sh            # starts it in the background, prints the URL
scripts/dashboard.sh --stop     # stops it; the wheels are zeroed on the way out
docker logs robot-dashboard 2>&1 | grep token     # the access token
```

The STM32 stack must be running for live data and drive commands:

```bash
scripts/robot.sh up drivers      # STM32, LiDAR, camera, description, health, Foxglove
```

## Reaching it

Two tokens, both in `~/.config/robot-dashboard/` on the robot (mode 600, stable across restarts):

- `token`: **control**. Drive, path, autonomy, e-stop.
- `view_token`: **view-only**. Status and map. Use it to watch the robot without being able to move it. Control buttons are disabled in the page.

Get ready-to-open links on the robot, or from a laptop with the `jetson` ssh alias:

```bash
ssh jetson '~/intel_sys_workspaces/scripts/dashboard_url.sh'           # both
ssh jetson '~/intel_sys_workspaces/scripts/dashboard_url.sh control'
```

Opening a `?token=` link stores the token for that browser tab and removes it from the address bar. "Forget token on this device" clears it. A rejected token shows a message on the page and changes nothing on the robot.


- **Tailscale:** `http://<tailscale-ip>:8080/`, where the IP is `tailscale ip -4` on the robot. By default the dashboard binds to this address only, so other interfaces cannot reach it. The tailnet also includes other people's devices, so keep the token private.
- **SSH tunnel:** `ssh -L 8080:localhost:8080 <user>@<robot>`, then `http://localhost:8080/`.
- Pass the token in the page, or as `?token=...` the first time. The page stores it for the session only.

Env overrides: `DASHBOARD_HOST`, `DASHBOARD_PORT` (default 8080), `DASHBOARD_TOKEN` (generated at startup if unset).

## Safety

- **Caps:** linear 0.10 m/s, angular 0.5 rad/s. Requests over the cap are rejected with HTTP 400, not clamped.
- **Dead-man:** a drive command expires 0.3 s after the last refresh, and the node then sends zeros. The pad refreshes at 10 Hz while held and stops on release, on blur, and on page hide.
- **Nav2 coexistence:** the dashboard publishes to `/cmd_vel` only while driving, stopping, or in e-stop. It is silent when idle.
- **E-stop:** software only. It publishes zero at 10 Hz until reset. It is not a hardware e-stop, so keep the physical stop within reach.
- **Controller watchdog:** the mecanum controller zeroes the wheels if `/cmd_vel` is silent for 0.5 s, independent of the dashboard.
- **Executor failure:** if the ROS executor dies, `spin_error` is shown in status and drive requests return HTTP 503.

## Autonomous exploration

Reactive LiDAR exploration runs inside the dashboard node (logic in `scripts/autonomy/explorer.py`), so the dashboard stays the only `/cmd_vel` publisher. Modes: `off`, `dry` (decides and shows commands, publishes nothing), and `live` (needs `{"mode":"live","confirm":"TETHERED"}`, a clear e-stop, and fresh LiDAR). Manual drive is refused while autonomy is armed.

The Unitree L2 is mounted tilted and only sees the front half (azimuth -90° to +90°). The rear sector is never observed (shown as `blind`), and only the front half of each side sector is. The LiDAR's view points at the rover's physical rear, so a `+vx` on `/cmd_vel` drives away from what it sees. The explorer decides in the LiDAR's frame ("forward" = toward what it sees), and the dashboard rotates its command 180° (`vx`, `vy` negated, `wz` unchanged) before publishing. `/api/status` shows both (`autonomy.vx/vy/wz` and `autonomy.cmd_vel`). Set `DASHBOARD_LIDAR_FACES_REAR=0` if the LiDAR is remounted facing forward. Manual drive is not flipped.

The visual servo (ArUco target) sends its command through `servo_to_cmd_vel`, with forward and yaw flipped separately: `DASHBOARD_SERVO_FLIP_FORWARD` and `DASHBOARD_SERVO_FLIP_YAW`, both default 0 with the sensor-side-front convention (the old stack needed forward 1). Set each to match what the robot actually does after a tethered test.

Scene capture is done offline from recorded bags (`record_data.sh`), so the explorer aims to reach unvisited space, sweep surfaces sideways so the LiDAR sees them from many positions, and keep motion slow. It keeps a coarse visit grid (0.5 m cells) from wheel odometry and uses it to rank headings and strafe directions. Wheel odometry drifts, especially when strafing, so the grid is only a hint over a run of a few minutes.

| State | Behavior |
|---|---|
| `LOOK` | Spin one full turn in place at 0.3 rad/s so the LiDAR sweeps all around. Each heading is scored by front room (up to 5 m) plus the share of unvisited cells along it; headings with less than 0.9 m of room rank last. Runs at start, after each `SCAN`, and every 3 m of travel (60 s fallback). Needs odometry. |
| `ORIENT` | Turn to the best heading from `LOOK`. |
| `FORWARD` | 0.10 m/s, slowing linearly inside 1.5 m. Drifts sideways (vy 0.04 m/s) away from a side closer than 0.30 m without changing heading. |
| `SCAN` | Surface ahead (≤ 1.0 m) and a side has ≥ 0.6 m: strafe along it at 0.08 m/s toward the side with more unvisited ground, holding 0.9 m from the surface by approaching only (never backing into the blind rear). Ends after 2 m, when the side closes to 0.30 m, or when the surface ends (front opens past 2 m); then `LOOK`. |
| `REVERSE` | Off by default (`rear_observed=False`), since the rear is blind. |
| `TURN` | Front ≤ 0.6 m and no side room: turn in place toward the more open side until the front clears. |
| `STUCK` | A turn ran past 10 s. Latched until Reset. |
| `STALE` | No LiDAR for 0.5 s: stop. |

`/api/status` reports run stats under `autonomy.stats`: cells visited, area covered, distance driven, scan and look counts, and time per state. They reset when the mode changes. Tune from `Config` in `explorer.py`.

Before running `live`, check each sector in `dry`: hold an object about 0.5 m in front and to each side and confirm the distance shows up.

## Map and waypoints

The page has a map of the area the robot has seen, plus point-to-point waypoints.

- **Frame:** odometry. The origin is where wheel odometry started (boot, or a reset of the odometry). Odometry drifts, so the map is a local picture for short runs, not a survey. There is no SLAM or Nav2 yet (see `docs/ROADMAP.md`, Phases 4 and 8).
- **Map:** LiDAR returns counted per 0.1 m cell (hits only), plus the wheel-odometry trail. Dark squares are returns, the blue line is the path travelled, and the arrow is the robot's LiDAR-forward heading (the same convention as autonomous exploration).
- **Waypoints:** tap the map to add a goal (up to 50, within 100 m of the origin). The robot turns to face each goal, drives forward at up to 0.10 m/s, slows near the goal, and counts it reached within 0.10 m. It stops for anything at or inside 0.45 m in front and resumes when the path clears. It also stops for good if a goal takes longer than 60 s, or if LiDAR data goes stale (0.5 s).
- **Dry run** computes and shows the commands without publishing. **Live (tethered)** needs `{"mode":"live","confirm":"TETHERED"}`, fresh LiDAR, and odometry. Keep the tether taut and your hand near the e-stop.
- While the path is armed, manual drive and autonomous exploration are refused. E-stop and reset disarm it. Waypoints are kept across a reset.

Before the first live run, check the frame in dry mode: push the robot by hand and confirm that the map's arrow turns and moves the way the robot does, and that obstacles appear where they are. If the arrow moves the wrong way relative to the robot, the LiDAR flip (`DASHBOARD_LIDAR_FACES_REAR`) is wrong, and waypoint runs would drive the wrong way.

Endpoints (token required): `GET /api/map`, `POST /api/waypoints` with `{"points": [[x, y], ...]}`, `POST /api/nav` with `{"mode": "off" | "dry" | "live"}`, `POST /api/map/clear`.

## Status

`GET /api/status` returns JSON with: e-stop state, last drive command and age, caps, battery (raw), odometry pose and twist, topic rates (IMU, odom, set_motor, LiDAR, camera), commands sent, rejections, and the last 20 WARN/ERROR lines from `/rosout`.

## Response test

`scripts/dashboard/response_test.py` drives each axis (forward, back, left, right, turn L and R) at the capped speed for one second, samples odometry, and prints rise time, displacement, and command rate:

```bash
TOKEN=<token> python3 scripts/dashboard/response_test.py --url http://<tailscale-ip>:8080 --duration 1.0 --out results/response.json
```

It needs the robot suspended or on blocks. The displacement is integrated from commanded wheel speeds, so it checks the software path, not physical motion.

## Tests

```bash
COMPOSE_FILE=docker-compose.robot.yml docker compose run --rm --no-deps dashboard bash -c \
  'cd /workspaces/intel_sys && python3 -m pytest -q scripts/dashboard scripts/autonomy -p no:launch_testing -p no:launch_ros'
```

The tests cover the command gating: deadman expiry, stop-zero delivery, e-stop, caps, and the rosout level regression.


## Voice

The Voice card shows what the operator's microphone heard and what the rover replied. The microphone and the speech models run on the **operator's computer** (the [audio_recog](../audio_recog/README.md) submodule), not on the robot; the robot's side shows the events and runs recognized commands through the chat path below (motion only while the arming switch is on).

```bash
# on the operator's computer (Apple Silicon Mac), after audio_recog's scripts/setup.sh
cd audio_recog
scripts/run --json | python3 ../scripts/voice_bridge.py 'http://<tailscale-ip>:8080/?token=<control token>'
```

`scripts/dashboard_url.sh` prints the control link. The bridge posts each event to `/api/voice`, which needs the control token.

### Voice on the Jetson (LED strip demo)

A separate setup runs the microphone on the Jetson itself: the reSpeaker's XIAO plugged into the Jetson's USB, a `voice` container (ROS 2 Jazzy) and a `whisper-gpu` container (Whisper on the Orin GPU). Spoken commands and colors set the Pi Zero's LED strip (stop red, auto blue, follow green, come cyan, fetch orange, give purple). It does not feed this dashboard. Both containers restart on boot. Setup, ports and the network gotchas (the Pi stays on the Wi-Fi it joined at boot; NETGEAR31 isolates Wi-Fi clients, so use the hotspot) are in [audio_recog/docs/led.md](../audio_recog/docs/led.md) and [audio_recog/docs/respeaker.md](../audio_recog/docs/respeaker.md).

## Convention

`/cmd_vel` +x is the sensor side (ROADMAP, "The front is the sensor side"), and `mecanum_controller` applies the flip. So the dashboard publishes unflipped (`DASHBOARD_LIDAR_FACES_REAR=0`, `DASHBOARD_SERVO_FLIP_FORWARD=0`). The tag servo and explorer directions have **not** been checked on the robot since that change: do a tethered test first. The dashboard's e-stop also sets `/e_stop`.


## Chat and voice commands

The right-hand sidebar is a chat window. A line that matches a command runs it: **follow** (tag hold at 1 m), **come** (0.6 m), **explore** (or wander, roam, patrol, survey, scan, map, look around; "floor" and "explorer" alone from voice), **stay**, **stop**, **e-stop**, **status**. Anything else goes to a local LLM on the robot (the `llm` service, Ollama, `DASHBOARD_LLM_URL` / `DASHBOARD_LLM_MODEL`); the LLM only talks and never picks an action. Voice commands from the Voice bridge (`scripts/voice_bridge.py`) take the same path and appear in the chat with a microphone mark; Fetch and Give are not implemented.

- Stopping always works. Motion (follow, come, explore) works only while **let chat and voice move the robot (tethered)** is ticked; it clears on e-stop and on every dashboard restart.
- Follow and come are the ArUco tag servo; explore is the LiDAR explorer. Both have the tethered-test caveat in Convention above.
- `docker exec robot-llm ollama pull qwen2.5:1.5b` once; start with `COMPOSE_FILE=docker-compose.robot.yml docker compose --profile dashboard up -d llm`.
