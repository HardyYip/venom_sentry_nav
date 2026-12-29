"""Nero #44 relative observation requests, only at healthy unlocked idle."""
import math


class IdleAxis:
    # Joint angles are continuous on input. Never command a return to
    # mechanical zero. The reference is the measured joint on entering idle.
    def __init__(self):
        self.mode = None
        self.reference = None
        self.start = None
        self.last = None

    def observe(self, stamp, joint, mode):
        if not math.isfinite(joint) or not math.isfinite(stamp):
            raise RuntimeError('invalid idle feedback')
        if self.last is not None and stamp <= self.last:
            return
        self.last = stamp
        if self.mode != mode:
            self.mode, self.start = mode, stamp
            self.reference = None
        if mode == 'tracking':
            return
        # Let the previous commanded slew settle before latching a new pose.
        if self.reference is None:
            if stamp - self.start >= 1.0:
                self.reference = joint
            return
        # Continuous joint travel alone is not a navigation fault.
        # While locked this observer never sends an observation request.

    def correction(self, stamp, joint, healthy):
        if (not healthy or self.mode != 'idle' or self.reference is None
                or self.last is None or not 0 <= self.last-stamp < .2
                or stamp < self.start + 1.0):
            return None
        error = self.reference - joint
        # Do not chase a manual displacement or integrate stale error.
        if not math.isfinite(error) or abs(error) >= math.radians(5):
            return None
        return joint + max(-.012, min(.012, error))
