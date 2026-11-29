"""Reactive LiDAR exploration for a mecanum base, tuned for scene capture.

Pure decision logic (no ROS), so it can be unit tested. The dashboard node feeds it
clearance distances and the odometry pose, both in the LiDAR's frame ("forward" is
toward what the LiDAR sees), and publishes the result as (vx, vy, wz).

The Unitree L2 is mounted tilted and only sees its front half-plane (azimuth -90..+90).
The rear sector is never observed, and only the front half of each side sector is.
An empty sector (math.inf) therefore means "clear" for front and sides, but "unknown"
for the rear, so reversing is off unless rear_observed is set.

Scene capture is done offline from recorded bags, so the explorer aims to (1) reach
space it has not visited, (2) sweep surfaces sideways so the LiDAR sees them from many
positions, and (3) keep motion slow and smooth. A coarse visit grid built from odometry
steers heading choice toward unvisited ground.

Behaviour
  * start, after each SCAN, and every
    look_every_m of travel             : LOOK - spin one full turn in place so the LiDAR
                                        sweeps all around, scoring each heading by room
                                        plus unvisited ground; then ORIENT to the best
  * clear ahead (d_front >= slow_dist) : FORWARD at fwd_speed
  * object ahead (scan < d <= slow)    : FORWARD, speed ramps down linearly
  * a side closer than side_min        : FORWARD with a small sideways drift (vy) away
                                        from it, without changing heading
  * surface ahead (d_front <= scan_dist)
    and a side has side_clear room     : SCAN - strafe along the surface toward the side
                                        with more unvisited ground, holding scan_standoff
                                        ahead, for scan_len, until the side closes in or
                                        the surface ends; then LOOK
  * too close (d_front <= stop_dist)
    and no side room                   : REVERSE (only if rear_observed and clear),
                                        else TURN in place toward the more open side
  * turn timed out                     : STUCK (latched until reset)
  * no sensor data for stale_s         : STALE, stop

Distances are the 3rd-closest return in each sector (see dashboard.py), so one stray point
does not change behaviour. Speeds are capped in Config; the caller must not exceed the
dashboard caps.

Known limitations and next steps: docs/ROADMAP.md, "Exploration (scene capture)".
"""
import math
from dataclasses import dataclass


@dataclass
class Config:
    slow_dist: float = 1.5      # start slowing below this (m)
    scan_dist: float = 1.0      # start a SCAN pass below this (m)
    scan_standoff: float = 0.9  # front distance held during SCAN (m)
    stop_dist: float = 0.6      # too close below this (m)
    clear_dist: float = 0.9     # front clear again above this (m)
    side_min: float = 0.30      # drift away from / stop strafing toward a side below this (m)
    side_clear: float = 0.60    # side room needed to start a SCAN (m)
    rear_stop: float = 0.4      # rear clearance needed to reverse (m)
    rear_observed: bool = False  # L2 cannot see behind: never reverse blind
    fwd_speed: float = 0.10     # m/s, cap
    rev_speed: float = 0.08     # m/s, cap
    scan_speed: float = 0.08    # m/s sideways during SCAN, cap
    scan_approach: float = 0.04  # m/s max forward correction toward the standoff
    scan_gain: float = 0.5      # 1/s, standoff P gain
    scan_len: float = 2.0       # m of sideways travel per SCAN pass
    scan_end_dist: float = 2.0  # front opens past this: the surface ended (m)
    drift_speed: float = 0.04   # m/s sideways drift while driving forward
    turn_speed: float = 0.40    # rad/s, cap 0.5
    look_speed: float = 0.30    # rad/s during LOOK (slower = less smear in the scan)
    look_every_m: float = 3.0   # travel between LOOK spins (m)
    look_every_s: float = 60.0  # fallback when odometry distance is unavailable
    look_range: float = 5.0     # clip front distance when ranking headings (m)
    novelty_weight: float = 1.0  # weight of unvisited ground vs room when ranking headings
    cell: float = 0.5           # visit grid cell size (m)
    orient_tol: float = 0.15    # rad
    reverse_max_s: float = 4.0
    scan_max_s: float = 40.0
    turn_max_s: float = 10.0
    look_max_s: float = 30.0
    orient_max_s: float = 12.0
    stale_s: float = 0.5
    max_lin: float = 0.10       # dashboard caps these speeds must stay under (m/s, rad/s)
    max_ang: float = 0.50

    def validate(self):
        if not (0 < self.stop_dist < self.clear_dist <= self.slow_dist):
            raise ValueError('need 0 < stop_dist < clear_dist <= slow_dist')
        if not (self.stop_dist < self.scan_standoff <= self.scan_dist <= self.slow_dist):
            raise ValueError('need stop_dist < scan_standoff <= scan_dist <= slow_dist')
        if not (0 < self.side_min < self.side_clear):
            raise ValueError('need 0 < side_min < side_clear')
        lin = (self.fwd_speed, self.rev_speed, self.drift_speed,
               math.hypot(self.scan_speed, self.scan_approach))
        if max(lin) > self.max_lin:
            raise ValueError('linear speed above dashboard cap')
        if max(self.turn_speed, self.look_speed) > self.max_ang:
            raise ValueError('angular speed above dashboard cap')


def angdiff(a, b):
    """a - b wrapped to [-pi, pi)."""
    return (a - b + math.pi) % (2 * math.pi) - math.pi


class VisitGrid:
    """Cells the robot has been in, from odometry. Coarse on purpose: wheel odom drifts."""

    def __init__(self, cell):
        self.cell = cell
        self.cells = set()

    def key(self, x, y):
        return (math.floor(x / self.cell), math.floor(y / self.cell))

    def mark(self, x, y):
        self.cells.add(self.key(x, y))

    def novelty(self, x, y, heading, dist):
        """Fraction of unvisited cells along a ray from (x, y), out to dist.

        The robot's own cell is skipped: it is always visited."""
        step = self.cell / 2
        c, s = math.cos(heading), math.sin(heading)
        here = self.key(x, y)
        keys = [self.key(x + c * i * step, y + s * i * step) for i in range(1, int(dist / step) + 1)]
        keys = [k for k in keys if k != here]
        if not keys:
            return 0.0
        return sum(1 for k in keys if k not in self.cells) / len(keys)


class Explorer:
    IDLE, FORWARD, REVERSE, SCAN, TURN = 'IDLE', 'FORWARD', 'REVERSE', 'SCAN', 'TURN'
    LOOK, ORIENT, STUCK, STALE = 'LOOK', 'ORIENT', 'STUCK', 'STALE'

    def __init__(self, cfg: Config):
        cfg.validate()
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.state = self.IDLE
        self.t_state = 0.0
        self.turn_sign = 0.0    # +1 turn left (CCW), -1 turn right
        self.scan_sign = 0.0    # +1 strafe left (+y), -1 strafe right
        self.scan_start = None  # pose (x, y) where the current SCAN began
        self.t_last_look = None
        self.dist_since_look = 0.0
        self.look_prev_yaw = None
        self.look_turned = 0.0
        self.look_best = (-math.inf, 0.0)  # (score, yaw)
        self.target_yaw = None
        self.grid = VisitGrid(self.cfg.cell)
        self.prev_pose = None
        self.t_prev = None
        self.distance = 0.0
        self.state_time = {}
        self.scans = 0
        self.looks = 0

    def stats(self):
        return {
            'cells_visited': len(self.grid.cells),
            'area_m2': round(len(self.grid.cells) * self.cfg.cell ** 2, 2),
            'distance_m': round(self.distance, 2),
            'scans': self.scans,
            'looks': self.looks,
            'state_s': {k: round(v, 1) for k, v in self.state_time.items()},
        }

    def decide(self, now, d_front, d_rear, d_left, d_right, age_s, pose=None):
        """Return (state, vx, vy, wz). pose is (x, y, yaw) in the LiDAR frame, or None."""
        self._track(now, pose)
        out = self._decide(now, d_front, d_rear, d_left, d_right, age_s, pose)
        self.state = out[0]
        return out

    def _decide(self, now, d_front, d_rear, d_left, d_right, age_s, pose):
        c = self.cfg
        yaw = None if pose is None else pose[2]
        if self.state == self.STUCK:   # latched until reset, also through a LiDAR dropout
            return self.state, 0.0, 0.0, 0.0

        if age_s is None or age_s > c.stale_s:
            self.state = self.STALE
            return self.state, 0.0, 0.0, 0.0

        if self.state in (self.IDLE, self.STALE) and pose is not None and self.t_last_look is None:
            return self._start_look(now, d_front, pose)

        if self.state == self.LOOK:
            if pose is None:
                self._enter(self.FORWARD, now)
            else:
                self.look_turned += abs(angdiff(yaw, self.look_prev_yaw))
                self.look_prev_yaw = yaw
                self._record_heading(d_front, pose)
                if self.look_turned < 2 * math.pi and now - self.t_state <= c.look_max_s:
                    return self.state, 0.0, 0.0, c.look_speed
                self.t_last_look = now
                self.dist_since_look = 0.0
                self.target_yaw = self.look_best[1]
                self._enter(self.ORIENT, now)

        if self.state == self.ORIENT:
            err = None if yaw is None else angdiff(self.target_yaw, yaw)
            if err is not None and abs(err) > c.orient_tol and now - self.t_state <= c.orient_max_s:
                return self.state, 0.0, 0.0, math.copysign(c.turn_speed, err)
            self._enter(self.FORWARD, now)

        front_clear = d_front >= c.clear_dist

        if self.state == self.TURN:
            if front_clear:
                self._enter(self.FORWARD, now)
            elif now - self.t_state > c.turn_max_s:
                self._enter(self.STUCK, now)
                return self.state, 0.0, 0.0, 0.0
            else:
                return self.state, 0.0, 0.0, self.turn_sign * c.turn_speed

        if self.state == self.SCAN:
            return self._scan(now, d_front, d_left, d_right, pose)

        if self.state == self.REVERSE:
            if front_clear:
                self._enter(self.FORWARD, now)
            elif self._rear_clear(d_rear) and now - self.t_state <= c.reverse_max_s:
                return self.state, -c.rev_speed, 0.0, 0.0
            else:
                return self._start_turn(now, d_left, d_right)

        if d_front <= c.scan_dist:
            if max(d_left, d_right) >= c.side_clear:
                return self._start_scan(now, d_front, d_left, d_right, pose)
            if d_front <= c.stop_dist:
                if self._rear_clear(d_rear):
                    self._enter(self.REVERSE, now)
                    return self.state, -c.rev_speed, 0.0, 0.0
                return self._start_turn(now, d_left, d_right)

        if self._look_due(now, pose):
            return self._start_look(now, d_front, pose)

        self._enter(self.FORWARD, now)
        vx = c.fwd_speed
        if d_front < c.slow_dist:
            frac = (d_front - c.stop_dist) / (c.slow_dist - c.stop_dist)
            vx = c.fwd_speed * max(0.0, min(1.0, frac))
        vy = self._drift(d_left, d_right)
        # Keep the combined speed within fwd_speed.
        vx = min(vx, math.sqrt(max(0.0, c.fwd_speed ** 2 - vy ** 2)))
        return self.state, vx, vy, 0.0

    # ---- SCAN -----------------------------------------------------------------
    def _start_scan(self, now, d_front, d_left, d_right, pose):
        c = self.cfg
        room = {1.0: d_left, -1.0: d_right}
        sides = [s for s in (1.0, -1.0) if room[s] >= c.side_clear]
        if pose is not None and len(sides) == 2:
            x, y, yaw = pose
            nov = {s: self.grid.novelty(x, y, yaw + s * math.pi / 2, min(room[s], c.scan_len))
                   for s in sides}
            # Prefer unvisited ground; break ties toward more room.
            self.scan_sign = max(sides, key=lambda s: (round(nov[s], 2), room[s]))
        else:
            self.scan_sign = max(sides, key=lambda s: room[s])
        self.scan_start = None if pose is None else (pose[0], pose[1])
        self.scans += 1
        self._enter(self.SCAN, now)
        return self._scan(now, d_front, d_left, d_right, pose)

    def _scan(self, now, d_front, d_left, d_right, pose):
        c = self.cfg
        toward = d_left if self.scan_sign > 0 else d_right
        if pose is not None and self.scan_start is not None:
            moved = math.hypot(pose[0] - self.scan_start[0], pose[1] - self.scan_start[1])
        else:
            moved = (now - self.t_state) * c.scan_speed
        done = (moved >= c.scan_len or d_front >= c.scan_end_dist
                or now - self.t_state > c.scan_max_s)
        if toward <= c.side_min or done:
            if pose is not None:
                return self._start_look(now, d_front, pose)
            if d_front > c.stop_dist:
                self._enter(self.FORWARD, now)
                return self.state, 0.0, 0.0, 0.0
            return self._start_turn(now, d_left, d_right)
        # Hold the standoff by approaching only: backing off would move into the blind rear.
        vx = max(0.0, min(c.scan_approach, c.scan_gain * (d_front - c.scan_standoff)))
        if d_front <= c.stop_dist:
            vx = 0.0
        return self.state, vx, self.scan_sign * c.scan_speed, 0.0

    # ---- helpers ------------------------------------------------------------
    def _track(self, now, pose):
        if self.t_prev is not None:
            self.state_time[self.state] = self.state_time.get(self.state, 0.0) + (now - self.t_prev)
        self.t_prev = now
        if pose is None:
            return
        self.grid.mark(pose[0], pose[1])
        if self.prev_pose is not None:
            d = math.hypot(pose[0] - self.prev_pose[0], pose[1] - self.prev_pose[1])
            self.distance += d
            self.dist_since_look += d
        self.prev_pose = pose

    def _look_due(self, now, pose):
        c = self.cfg
        if pose is None or self.t_last_look is None:
            return False
        return self.dist_since_look >= c.look_every_m or now - self.t_last_look >= c.look_every_s

    def _enter(self, state, now):
        if state != self.state:
            self.state = state
            self.t_state = now

    def _rear_clear(self, d_rear):
        # An empty rear sector is only "clear" if the rear is actually observed.
        return self.cfg.rear_observed and d_rear > self.cfg.rear_stop

    def _drift(self, d_left, d_right):
        c = self.cfg
        left_close, right_close = d_left < c.side_min, d_right < c.side_min
        if left_close and not right_close:
            return -c.drift_speed
        if right_close and not left_close:
            return c.drift_speed
        return 0.0  # neither, or a narrow gap: hold the line

    def _start_turn(self, now, d_left, d_right):
        # Turn toward the side with more room. Left is +y, which is CCW (+wz).
        left = d_left if math.isfinite(d_left) else 99.0
        right = d_right if math.isfinite(d_right) else 99.0
        self.turn_sign = 1.0 if left >= right else -1.0
        self._enter(self.TURN, now)
        return self.state, 0.0, 0.0, self.turn_sign * self.cfg.turn_speed

    def _start_look(self, now, d_front, pose):
        self.look_prev_yaw = pose[2]
        self.look_turned = 0.0
        self.look_best = (-math.inf, pose[2])
        self.looks += 1
        self._enter(self.LOOK, now)
        self._record_heading(d_front, pose)
        return self.state, 0.0, 0.0, self.cfg.look_speed

    def _record_heading(self, d_front, pose):
        c = self.cfg
        x, y, yaw = pose
        d = min(d_front, c.look_range)
        # Headings without room to drive rank below every heading that has it.
        score = d / c.look_range + c.novelty_weight * self.grid.novelty(x, y, yaw, d)
        if d < c.clear_dist:
            score -= 10.0
        if score > self.look_best[0]:
            self.look_best = (score, yaw)
