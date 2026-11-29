"""Unit tests for the reactive explorer (pure logic, no ROS).

  python3 -m pytest -q scripts/autonomy/test_explorer.py
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
from explorer import Config, Explorer, VisitGrid  # noqa: E402

INF = math.inf


def step(ex, now, df, dr=INF, dl=INF, dr_side=INF, age=0.05, pose=None):
    return ex.decide(now, df, dr, dl, dr_side, age, pose)


def test_no_data_stops():
    ex = Explorer(Config())
    assert step(ex, 0.0, 3.0, age=None) == ('STALE', 0.0, 0.0, 0.0)
    assert step(ex, 0.0, 3.0, age=2.0) == ('STALE', 0.0, 0.0, 0.0)


def test_open_space_forward_at_cap():
    ex = Explorer(Config())
    state, vx, vy, wz = step(ex, 0.0, 3.0)
    assert state == 'FORWARD' and vx == pytest.approx(0.10) and vy == 0.0 and wz == 0.0


def test_speed_ramps_down_monotonically():
    ex = Explorer(Config())
    vs = [step(ex, 0.0, d, dl=0.4, dr_side=0.4)[1] for d in (1.5, 1.3, 1.1, 0.9, 0.7)]
    assert vs[0] == pytest.approx(0.10)
    assert vs == sorted(vs, reverse=True)
    assert 0.0 < vs[-1] < 0.10


# ---- mecanum: drift ------------------------------------------------------

def test_drift_away_from_close_wall_keeps_heading():
    ex = Explorer(Config())
    state, vx, vy, wz = step(ex, 0.0, 3.0, dl=0.2)
    assert state == 'FORWARD' and vy < 0.0 and wz == 0.0
    assert math.hypot(vx, vy) <= 0.10 + 1e-9
    assert step(ex, 0.1, 3.0, dr_side=0.2)[2] > 0.0


def test_narrow_gap_holds_line():
    ex = Explorer(Config())
    assert step(ex, 0.0, 3.0, dl=0.25, dr_side=0.25)[2] == 0.0


# ---- SCAN: strafe along a surface ----------------------------------------

def test_surface_ahead_starts_scan_toward_open_side():
    ex = Explorer(Config())
    state, vx, vy, wz = step(ex, 0.0, 0.95, dl=0.4, dr_side=2.0)
    assert state == 'SCAN' and wz == 0.0
    assert vy == pytest.approx(-0.08)  # right (-y) has room
    assert Explorer(Config()).decide(0.0, 0.95, INF, 2.0, 0.4, 0.05)[2] == pytest.approx(0.08)


def test_scan_holds_standoff_without_backing_up():
    ex = Explorer(Config())
    step(ex, 0.0, 0.95, dl=2.0, dr_side=0.4)
    vx_far = step(ex, 0.1, 1.0, dl=2.0, dr_side=0.4)[1]
    vx_at = step(ex, 0.2, 0.9, dl=2.0, dr_side=0.4)[1]
    vx_near = step(ex, 0.3, 0.7, dl=2.0, dr_side=0.4)[1]
    vx_close = step(ex, 0.4, 0.5, dl=2.0, dr_side=0.4)[1]
    assert 0.0 < vx_far <= 0.04
    assert vx_at == 0.0 and vx_near == 0.0 and vx_close == 0.0


def test_scan_speed_within_cap():
    ex = Explorer(Config())
    for t, d in enumerate((1.0, 0.99, 0.98)):
        _, vx, vy, _ = step(ex, t * 0.1, d, dl=2.0, dr_side=0.4)
        assert math.hypot(vx, vy) <= 0.10 + 1e-9


def test_scan_ends_after_scan_len_then_looks():
    ex = Explorer(Config(scan_len=1.0))
    step(ex, 0.0, 0.95, dl=2.0, dr_side=0.4, pose=(0.0, 0.0, 0.0))
    ex.t_last_look = 0.0  # skip the start-up LOOK for this test
    ex.state = 'FORWARD'
    assert step(ex, 0.1, 0.95, dl=2.0, dr_side=0.4, pose=(0.0, 0.0, 0.0))[0] == 'SCAN'
    assert step(ex, 5.0, 0.95, dl=2.0, dr_side=0.4, pose=(0.0, 0.5, 0.0))[0] == 'SCAN'
    assert step(ex, 10.0, 0.95, dl=2.0, dr_side=0.4, pose=(0.0, 1.05, 0.0))[0] == 'LOOK'


def test_scan_ends_when_side_closes():
    ex = Explorer(Config())
    step(ex, 0.0, 0.95, dl=2.0, dr_side=0.4)
    state, vx, vy, wz = step(ex, 1.0, 0.95, dl=0.25, dr_side=0.4)
    assert state != 'SCAN' and vy == 0.0


def test_scan_ends_when_surface_ends():
    ex = Explorer(Config())
    step(ex, 0.0, 0.95, dl=2.0, dr_side=0.4)
    assert step(ex, 1.0, 3.0, dl=2.0, dr_side=0.4)[0] == 'FORWARD'


def test_scan_picks_side_with_unvisited_ground():
    ex = Explorer(Config())
    ex.t_last_look, ex.state = 0.0, 'FORWARD'
    for i in range(6):
        ex.grid.mark(0.0, 0.25 * i)  # been along +y (left) already
    state, vx, vy, wz = step(ex, 1.0, 0.95, dl=2.0, dr_side=1.5, pose=(0.0, 0.0, 0.0))
    assert state == 'SCAN' and vy < 0.0  # right, even though left has more room


# ---- blind rear, turn, stuck ---------------------------------------------

def test_never_reverses_blind():
    ex = Explorer(Config())  # rear_observed False: L2 cannot see behind
    state, vx, vy, wz = step(ex, 0.0, 0.5, dr=INF, dl=0.4, dr_side=0.3)
    assert state == 'TURN' and vx == 0.0


def test_reverses_when_rear_is_observed_and_clear():
    ex = Explorer(Config(rear_observed=True))
    state, vx, vy, wz = step(ex, 0.0, 0.5, dr=2.0, dl=0.4, dr_side=0.3)
    assert state == 'REVERSE' and vx == pytest.approx(-0.08)
    assert step(ex, 0.4, 0.95, dr=1.5, dl=0.4, dr_side=0.3)[0] == 'FORWARD'


def test_turn_toward_more_open_side():
    assert step(Explorer(Config()), 0.0, 0.5, dl=0.5, dr_side=0.3)[3] > 0.0
    assert Explorer(Config()).decide(0.0, 0.5, INF, 0.3, 0.5, 0.05)[3] < 0.0


def test_turn_continues_until_front_clears():
    ex = Explorer(Config())
    step(ex, 0.0, 0.5, dl=0.5, dr_side=0.3)
    assert step(ex, 0.5, 0.7, dl=0.5, dr_side=0.3)[0] == 'TURN'
    assert step(ex, 1.0, 0.95, dl=0.5, dr_side=0.3)[0] == 'FORWARD'


def test_turn_timeout_gets_stuck_until_reset():
    ex = Explorer(Config(turn_max_s=1.0))
    step(ex, 0.0, 0.5, dl=0.4, dr_side=0.3)
    assert step(ex, 2.0, 0.6, dl=0.4, dr_side=0.3)[0] == 'STUCK'
    assert step(ex, 3.0, 3.0) == ('STUCK', 0.0, 0.0, 0.0)  # sticky
    ex.reset()
    assert step(ex, 4.0, 3.0)[0] == 'FORWARD'


# ---- LOOK: heading choice ------------------------------------------------

def spin(ex, t0, clearance_at, pos=(0.0, 0.0), steps=60, rate=0.3, dt=0.5):
    """Feed a full LOOK spin; clearance_at(yaw) gives the front distance."""
    yaw, t, out = 0.0, t0, None
    for _ in range(steps):
        out = step(ex, t, clearance_at(yaw), pose=(pos[0], pos[1], yaw))
        if out[0] != 'LOOK':
            return out, yaw, t
        yaw = math.atan2(math.sin(yaw + rate * dt), math.cos(yaw + rate * dt))
        t += dt
    return out, yaw, t


def near(y, target, tol=0.12):
    return abs(math.atan2(math.sin(y - target), math.cos(y - target))) < tol


def test_look_at_start_spins_then_orients_to_most_open_heading():
    ex = Explorer(Config())
    state, vx, vy, wz = step(ex, 0.0, 1.0, pose=(0.0, 0.0, 0.0))
    assert state == 'LOOK' and wz == pytest.approx(0.30) and vx == 0.0 and vy == 0.0
    out, yaw, t = spin(ex, 0.5, lambda y: 4.0 if near(y, 2.0) else 1.0)
    assert out[0] == 'ORIENT'
    assert ex.target_yaw == pytest.approx(2.0, abs=0.2)
    assert step(ex, t + 0.5, 4.0, pose=(0.0, 0.0, 2.0))[0] == 'FORWARD'


def test_look_prefers_unvisited_over_slightly_more_room():
    ex = Explorer(Config())
    for i in range(1, 9):
        ex.grid.mark(0.25 * i, 0.0)  # already drove along +x (yaw 0)
    step(ex, 0.0, 3.0, pose=(0.0, 0.0, 0.0))
    spin(ex, 0.5, lambda y: 3.0 if near(y, 0.0) else (2.5 if near(y, 3.0) else 0.5))
    assert ex.target_yaw == pytest.approx(3.0, abs=0.2)


def test_look_never_picks_heading_without_room():
    ex = Explorer(Config())
    step(ex, 0.0, 0.5, pose=(0.0, 0.0, 0.0))
    spin(ex, 0.5, lambda y: 1.2 if near(y, -1.5) else 0.5)
    assert ex.target_yaw == pytest.approx(-1.5, abs=0.2)


def test_look_skipped_without_odometry():
    assert step(Explorer(Config()), 0.0, 3.0, pose=None)[0] == 'FORWARD'


def test_look_after_travel_distance():
    ex = Explorer(Config(look_every_m=1.0))
    step(ex, 0.0, 3.0, pose=(0.0, 0.0, 0.0))
    out, yaw, t = spin(ex, 0.5, lambda y: 3.0)
    step(ex, t + 0.1, 3.0, pose=(0.0, 0.0, ex.target_yaw))
    assert step(ex, t + 1.0, 3.0, pose=(0.5, 0.0, ex.target_yaw))[0] == 'FORWARD'
    assert step(ex, t + 2.0, 3.0, pose=(1.1, 0.0, ex.target_yaw))[0] == 'LOOK'


def test_obstacle_beats_look():
    ex = Explorer(Config(look_every_m=0.1))
    step(ex, 0.0, 3.0, pose=(0.0, 0.0, 0.0))
    out, yaw, t = spin(ex, 0.5, lambda y: 3.0)
    step(ex, t + 0.1, 3.0, pose=(0.0, 0.0, ex.target_yaw))
    state = step(ex, t + 1.0, 0.95, dl=2.0, dr_side=0.4, pose=(0.5, 0.0, ex.target_yaw))[0]
    assert state == 'SCAN'


# ---- grid and stats --------------------------------------------------------

def test_visit_grid_novelty():
    g = VisitGrid(0.5)
    assert g.novelty(0.0, 0.0, 0.0, 2.0) == 1.0
    for i in range(5):
        g.mark(0.5 * i, 0.0)
    assert g.novelty(0.0, 0.0, 0.0, 2.0) == 0.0
    assert g.novelty(0.0, 0.0, math.pi / 2, 2.0) == 1.0
    assert g.novelty(0.0, 0.0, 0.0, 0.1) == 0.0


def test_stats_track_distance_area_and_state_time():
    ex = Explorer(Config(look_every_s=1e9, look_every_m=1e9))
    ex.t_last_look, ex.state = 0.0, 'FORWARD'
    for i in range(11):
        step(ex, i * 1.0, 3.0, pose=(0.1 * i, 0.0, 0.0))
    s = ex.stats()
    assert s['distance_m'] == pytest.approx(1.0)
    assert s['cells_visited'] == 3
    assert s['state_s']['FORWARD'] == pytest.approx(10.0)


def test_config_rejects_bad_thresholds_and_caps():
    with pytest.raises(ValueError):
        Explorer(Config(stop_dist=1.0, clear_dist=0.9))
    with pytest.raises(ValueError):
        Explorer(Config(fwd_speed=0.2))
    with pytest.raises(ValueError):
        Explorer(Config(scan_speed=0.1, scan_approach=0.05))
    with pytest.raises(ValueError):
        Explorer(Config(scan_standoff=0.5))
    with pytest.raises(ValueError):
        Explorer(Config(side_min=0.7, side_clear=0.6))


def test_stuck_survives_a_lidar_dropout():
    ex = Explorer(Config())
    ex.state = ex.STUCK
    assert ex.decide(10.0, 2.0, math.inf, 2.0, 2.0, 5.0, (0, 0, 0))[0] == ex.STUCK     # stale data
    out = ex.decide(10.1, 2.0, math.inf, 2.0, 2.0, 0.0, (0, 0, 0))                     # fresh again
    assert out == (ex.STUCK, 0.0, 0.0, 0.0)
