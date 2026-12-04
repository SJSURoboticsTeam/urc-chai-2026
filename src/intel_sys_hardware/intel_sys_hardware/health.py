"""Stream health for robot_health (pure logic, no ROS).

A Check watches one topic: how often messages arrive and how long since the last one.
status() turns that into a diagnostic level and a short message for Foxglove's
Diagnostics panel.
"""
import collections
from collections.abc import Callable
from dataclasses import dataclass, field

OK, WARN, ERROR = 0, 1, 2


def navsat_fix_status(message):
    # NavSatStatus defines STATUS_FIX as 0 and STATUS_NO_FIX as -1.
    if message.status.status < 0:
        return WARN, 'No satellite fix'
    if not (-90 <= message.latitude <= 90 and -180 <= message.longitude <= 180):
        return WARN, 'Invalid GPS coordinates'
    return OK, 'GPS fix'


@dataclass
class Check:
    name: str
    topic: str
    msg_type: str            # e.g. sensor_msgs/msg/Imu
    min_hz: float            # below this rate: WARN
    stale_s: float           # nothing for this long: ERROR (or WARN if optional)
    optional: bool = False   # e.g. RTAB-Map, which only runs in some sessions
    window: int = 50
    check_message: Callable[[object], tuple[int, str]] | None = None
    _times: collections.deque = field(default_factory=collections.deque, repr=False)
    _message_status: tuple[int, str] | None = field(default=None, init=False, repr=False)

    def mark(self, t, message=None):
        self._times.append(t)
        while len(self._times) > self.window:
            self._times.popleft()
        if self.check_message is not None:
            self._message_status = self.check_message(message)

    def rate(self, now, horizon=5.0):
        """Messages per second over the last `horizon` seconds (0 if fewer than two)."""
        recent = [t for t in self._times if now - t <= horizon]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        return (len(recent) - 1) / span if span > 0 else 0.0

    def age(self, now):
        return now - self._times[-1] if self._times else None

    def status(self, now):
        """(level, message) for this check."""
        age = self.age(now)
        if age is None:
            return (WARN if self.optional else ERROR), 'no messages yet'
        if age > self.stale_s:
            return (WARN if self.optional else ERROR), f'silent for {age:.0f} s'
        hz = self.rate(now)
        level, message = self._message_status or (OK, '')
        rate = f'{hz:.1f} Hz'
        if hz < self.min_hz:
            level = max(level, WARN)
            rate += f' (expected at least {self.min_hz:g})'
        return level, f'{message}: {rate}' if message else rate


def parse_check(spec):
    """Check from 'name|topic|type|min_hz|stale_s[|optional]'."""
    parts = [p.strip() for p in spec.split('|')]
    if len(parts) not in (5, 6):
        raise ValueError(f'bad check spec {spec!r}: name|topic|type|min_hz|stale_s[|optional]')
    name, topic, msg_type, min_hz, stale_s = parts[:5]
    optional = len(parts) == 6 and parts[5].lower() in ('optional', 'true', '1')
    check_message = navsat_fix_status if msg_type == 'sensor_msgs/msg/NavSatFix' else None
    return Check(name, topic, msg_type, float(min_hz), float(stale_s), optional,
                 check_message=check_message)
