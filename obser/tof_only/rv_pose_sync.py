"""Align the RV's timestamped ESP snapshots with its ToF frames."""
from collections import deque
from dataclasses import dataclass
import math
import re


@dataclass
class Motion:
    stamp: float
    left: float
    right: float
    yaw: float
    pitch: float
    roll: float
    rate: float
    valid: bool


def esp_sample(line, radius):
    _, stamp, report = line.split(b',', 2)
    prefix, joints, rest = re.split(rb'joint_q=\[([^\]]+)\]', report, maxsplit=1)
    q = tuple(map(float, joints.split()))
    prefix = dict(token.split(b'=', 1) for token in prefix.split()[1:])
    attitude, acc, _ = re.split(rb'acc=\[([^\]]+)\]', rest, maxsplit=1)
    attitude = dict(token.split(b'=', 1) for token in attitude.split())
    pitch = float(attitude[b'pitch'])
    yaw_rate = float(attitude[b'yaw_rate']) - float(attitude[b'ybias'])
    _, ay, az = map(float, acc.split())
    valid = (prefix[b'seed'] == prefix[b'wheels'] == prefix[b'legs'] == b'1' and
             0 <= int(prefix[b'imu_age'][:-2]) < 100)
    # SENS q[2,5] are signed wheel angles. Hip and crank fields in SENS
    # are driver-relative; use the fixed-leg scan mode for these distances.
    return Motion(int(stamp)/1e6, q[2]*radius, q[5]*radius, 0., pitch,
                  math.atan2(ay, az), yaw_rate, valid)


class PoseSync:
    def __init__(self):
        self.previous = None
        self.last_tof = -1.
        self.pending = deque(maxlen=16)

    def tof(self, stamp, ranges):
        if stamp > self.last_tof:
            self.last_tof = stamp
            self.pending.append((stamp, ranges))

    def motion(self, current):
        prev = self.previous
        if prev is not None and current.stamp <= prev.stamp:
            return
        self.previous = current
        if prev is None:
            return
        dt = current.stamp - prev.stamp
        current.yaw = prev.yaw
        continuous = (dt <= .35 and prev.valid and current.valid and
                      max(abs(current.left-prev.left), abs(current.right-prev.right)) < .15)
        if continuous:
            current.yaw += (prev.rate + current.rate) * dt / 2
        while self.pending and self.pending[0][0] <= current.stamp:
            stamp, ranges = self.pending.popleft()
            if not continuous or stamp < prev.stamp:
                continue
            k = (stamp - prev.stamp) / dt
            yield stamp, ranges, tuple(getattr(prev, field)*(1-k) + getattr(current, field)*k
                                       for field in ('left', 'right', 'yaw', 'pitch', 'roll'))
