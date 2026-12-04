from types import SimpleNamespace

import pytest

from intel_sys_hardware.health import ERROR, OK, WARN, Check, parse_check


def fed(check, hz, seconds, start=0.0):
    t = start
    while t < start + seconds:
        check.mark(t)
        t += 1.0 / hz
    return t


def test_healthy_stream_reports_its_rate():
    c = Check('lidar imu', '/lidar/imu', 'sensor_msgs/msg/Imu', min_hz=100, stale_s=1.0, window=500)
    end = fed(c, 250, 3.0)
    level, msg = c.status(end)
    assert level == OK and msg.startswith('250.')


def test_slow_stream_warns():
    c = Check('odom', '/odom', 'nav_msgs/msg/Odometry', min_hz=8, stale_s=2.0)
    end = fed(c, 4, 5.0)
    assert c.status(end)[0] == WARN


def test_silent_stream_is_an_error_unless_optional():
    c = Check('camera', '/camera/camera_info', 'sensor_msgs/msg/CameraInfo', 10, 1.0)
    end = fed(c, 15, 2.0)
    assert c.status(end + 5.0) == (ERROR, 'silent for 5 s')
    c.optional = True
    assert c.status(end + 5.0)[0] == WARN


def test_never_seen():
    assert Check('map', '/map', 'nav_msgs/msg/OccupancyGrid', 0.2, 10, optional=True).status(0)[0] == WARN
    assert Check('imu', '/imu_raw', 'sensor_msgs/msg/Imu', 50, 1).status(0) == (ERROR, 'no messages yet')


def test_parse_check():
    c = parse_check('map | /map | nav_msgs/msg/OccupancyGrid | 0.2 | 10 | optional')
    assert (c.name, c.topic, c.min_hz, c.stale_s, c.optional) == ('map', '/map', 0.2, 10.0, True)
    assert not parse_check('imu|/imu_raw|sensor_msgs/msg/Imu|50|1').optional
    with pytest.raises(ValueError):
        parse_check('too|few')


@pytest.fixture
def gps_check():
    return parse_check('GPS|/gps/fix|sensor_msgs/msg/NavSatFix|0.5|3|optional')


def fix_message(status, latitude, longitude):
    return SimpleNamespace(status=SimpleNamespace(status=status), latitude=latitude, longitude=longitude)


def test_gps_fix_reports_rate(gps_check):
    msg = fix_message(0, 37.0, -122.0)
    gps_check.mark(0, msg)
    gps_check.mark(1, msg)
    assert gps_check.status(1) == (OK, 'GPS fix: 1.0 Hz')


def test_gps_no_fix_warns_while_messages_arrive(gps_check):
    gps_check.mark(0, fix_message(0, 37.0, -122.0))
    gps_check.mark(1, fix_message(-1, float('nan'), float('nan')))
    assert gps_check.status(1) == (WARN, 'No satellite fix: 1.0 Hz')


def test_stale_gps_overrides_last_fix(gps_check):
    msg = fix_message(0, 37.0, -122.0)
    gps_check.mark(0, msg)
    gps_check.mark(1, msg)
    assert gps_check.status(5) == (WARN, 'silent for 4 s')


def test_gps_rejects_invalid_coordinates(gps_check):
    msg = fix_message(0, float('nan'), -122.0)
    gps_check.mark(0, msg)
    gps_check.mark(1, msg)
    assert gps_check.status(1) == (WARN, 'Invalid GPS coordinates: 1.0 Hz')
