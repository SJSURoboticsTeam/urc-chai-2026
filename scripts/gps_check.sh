#!/usr/bin/env bash
set -euo pipefail

gps_link=/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_7_-_GPS_GNSS_Receiver-if00
if [[ ! -c "$gps_link" ]]; then
  echo "u-blox GPS not found at $gps_link" >&2
  exit 1
fi
gps_device=$(readlink -f "$gps_link")
sudo -v
if sudo -n fuser -v "$gps_device"; then
  echo "GPS port is in use. Close the serial reader before running this test." >&2
  exit 1
fi

image=$(docker inspect --type container --format '{{.Image}}' robot-health)
ros_env=$(docker inspect --type container \
  --format '{{range .Config.Env}}{{println .}}{{end}}' robot-health |
  grep -E '^(RMW_IMPLEMENTATION|ROS_DOMAIN_ID|ZENOH_SESSION_CONFIG_URI|ZENOH_ROUTER_CHECK_ATTEMPTS)=')

echo "Reading $gps_device at 9600 baud. Check /gps/fix in Foxglove. Press Ctrl+C to stop."
docker run --rm -i --init --pull=never --name testbench-gps-check \
  --read-only --tmpfs /tmp --network host --ipc host \
  --volumes-from robot-health:ro \
  --env-file <(printf '%s\n' "$ros_env") --env ROS_LOG_DIR=/tmp/ros-log \
  --device "$gps_device:/dev/testbench-gps:r" \
  --entrypoint /bin/bash "$image" \
  -c 'source /opt/ros/humble/setup.bash && exec timeout -s INT -k 5s --preserve-status 120s python3 -u -' <<'PY'
import functools
import math
import operator
import os
import select
import termios
import tty

import rclpy
from rclpy.impl.implementation_singleton import rclpy_implementation
from sensor_msgs.msg import NavSatFix, NavSatStatus


def coordinate(raw, hemisphere, positive, negative, limit):
    degrees, minutes = divmod(float(raw), 100)
    value = degrees + minutes / 60
    if not (0 <= value <= limit and 0 <= minutes < 60):
        raise ValueError("invalid latitude or longitude")
    if hemisphere == positive:
        return value
    if hemisphere == negative:
        return -value
    raise ValueError("invalid hemisphere")


def read_gga(line):
    body, _, checksum = line.strip().partition(b"*")
    if body[:6] not in (b"$GPGGA", b"$GNGGA"):
        raise ValueError("not GGA")
    body = body[1:]
    if len(checksum) != 2 or functools.reduce(operator.xor, body, 0) != int(checksum, 16):
        raise ValueError("invalid NMEA checksum")
    fields = body.decode("ascii").split(",")
    if len(fields) < 13:
        raise ValueError("incomplete GGA")
    if fields[6] not in ("1", "2"):
        return None

    latitude = coordinate(fields[2], fields[3], "N", "S", 90)
    longitude = coordinate(fields[4], fields[5], "E", "W", 180)
    altitude = math.nan
    if fields[9] and fields[11] and fields[10] == fields[12] == "M":
        altitude = float(fields[9]) + float(fields[11])  # MSL plus geoid separation
    return latitude, longitude, altitude


def configure_port(fd):
    tty.setraw(fd, termios.TCSANOW)
    settings = termios.tcgetattr(fd)
    settings[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
    settings[2] |= termios.CLOCAL | termios.CREAD
    settings[4] = settings[5] = termios.B9600
    termios.tcsetattr(fd, termios.TCSANOW, settings)


def nmea_lines(fd):
    pending = b""
    while rclpy.ok():
        if not select.select([fd], [], [], 0.5)[0]:
            continue
        chunk = os.read(fd, 4096)
        if not chunk:
            raise OSError("GPS serial stream closed")
        *lines, pending = (pending + chunk).split(b"\n")
        yield from lines
        if len(pending) > 4096:
            pending = b""


def main():
    rclpy.init()
    node = rclpy.create_node("testbench_gps_check")
    publisher = node.create_publisher(NavSatFix, "/gps/fix", 10)
    previous_status = None
    try:
        fd = os.open("/dev/testbench-gps", os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            configure_port(fd)
            for line in nmea_lines(fd):
                try:
                    fix = read_gga(line)
                except ValueError:
                    continue
                msg = NavSatFix()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = "gps_link"
                msg.status.service = NavSatStatus.SERVICE_GPS
                msg.status.status = NavSatStatus.STATUS_FIX if fix else NavSatStatus.STATUS_NO_FIX
                msg.latitude, msg.longitude, msg.altitude = fix or (math.nan,) * 3
                publisher.publish(msg)
                if msg.status.status != previous_status:
                    print("Publishing /gps/fix: " + ("valid fix" if fix else "no satellite fix"))
                    previous_status = msg.status.status
        finally:
            os.close(fd)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except rclpy_implementation.RCLError as exc:
            # The Humble signal handler can shut down the context during cleanup.
            if "rcl_shutdown already called on the given context" not in str(exc):
                raise


if __name__ == "__main__":
    main()
PY
