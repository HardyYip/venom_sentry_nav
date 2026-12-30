"""Timestamped, measured relative yaw for the continuous big-yaw joint."""
from collections import deque
import math
import time

import numpy as np


def rotate_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


class YawHistory:
    """Interpolate the shortest angular interval across encoder wraparound."""
    def __init__(self, max_gap_s=.15, timeout_s=.25):
        if not (0 < max_gap_s <= timeout_s):
            raise ValueError('invalid yaw interpolation/timeout interval')
        self.max_gap = max_gap_s
        self.timeout = timeout_s
        self.samples = deque(maxlen=1000)

    def add(self, stamp, angle, received):
        if not all(math.isfinite(x) for x in (stamp, angle, received)) or stamp <= 0:
            return False
        if self.samples and stamp <= self.samples[-1][0]:
            return False
        if self.samples:
            previous = self.samples[-1][1]
            angle = previous + math.atan2(math.sin(angle-previous), math.cos(angle-previous))
        self.samples.append((stamp, angle, received))
        return True

    def at(self, stamp):
        # Return None outside a valid bracket. Never reuse a latest angle for an older scan.
        if not self.samples:
            return None
        for a in reversed(self.samples):
            if abs(a[0] - stamp) <= 1e-7:
                return a[1]
        for a, b in zip(self.samples, list(self.samples)[1:]):
            if a[0] < stamp < b[0]:
                dt = b[0] - a[0]
                if dt > self.max_gap:
                    return None
                delta = math.atan2(math.sin(b[1] - a[1]), math.cos(b[1] - a[1]))
                return a[1] + delta * ((stamp - a[0]) / dt)
        return None

    def healthy(self, now_ros, now_wall):
        if not self.samples:
            return False
        stamp, _, received = self.samples[-1]
        return (-.1 <= now_ros - stamp <= self.timeout and
                0 <= now_wall - received <= self.timeout)


def imu_mount_at_yaw(rotation_zero, translation_zero, pivot, relative_yaw):
    rotation = rotate_z(relative_yaw)
    return rotation @ rotation_zero, pivot + rotation @ (translation_zero - pivot)

