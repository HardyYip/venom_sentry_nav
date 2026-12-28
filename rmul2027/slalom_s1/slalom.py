"""RMUL task 1. Metres, seconds, radians. +x forward, +y left."""
import argparse
import cmath
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Settings:
    mode: str = "A"
    body: float = .30       # swept radius, must be measured
    marker: float = .08     # bounding radius, must be measured
    margin: float = .05
    speed: float = .35
    bend: float = .22
    accel: float = .35
    spin: float = .6
    preview: float = .08
    gain: float = 1.6
    width: float = 6.
    pitch: float = 1.
    extra_radius: float = 0.


def limit(value, maximum):
    return value if abs(value) <= maximum else value * (maximum / abs(value))


class Course:
    def __init__(self, cfg):
        self.cfg = cfg
        self.r = cfg.pitch / 2 + cfg.extra_radius
        self.clearance = cfg.body + cfg.marker + cfg.margin
        if not (0 < cfg.body and 0 < cfg.marker and 0 < cfg.margin
                and 0 <= cfg.extra_radius <= .2 and self.clearance < self.r and cfg.width > 2*self.r):
            raise ValueError("insufficient clearance or invalid geometry")
        if not (0 < cfg.bend <= cfg.speed <= .5 and 0 < cfg.accel <= .6
                and 0 <= cfg.spin <= 1 and 0 <= cfg.preview <= .12
                and 0 < cfg.gain <= 3 and cfg.mode in ("A", "B", "C")):
            raise ValueError("invalid controller limits")
        self.arc = math.pi * self.r
        self.step = cfg.width + self.arc
        self.length = 4*self.step + cfg.width
        self.poles = [complex(cfg.width if i % 2 else 0, i*cfg.pitch)
                      for i in range(1, 5)]
        self.finish = complex(cfg.width, 5*cfg.pitch)

    def sample(self, s):
        """Position, unit tangent, distance to next bend."""
        c = self.cfg
        s = min(max(0., s), self.length)
        lane = min(4, int(s / self.step))
        u = s - lane*self.step
        sign = (-1)**lane
        if u <= c.width or lane == 4:
            x = u if sign > 0 else c.width-u
            # Interpolate between consecutive arc ends with horizontal tangents.
            y0 = lane*c.pitch+self.r if lane else 0.
            y1 = (lane+1)*c.pitch-self.r if lane < 4 else self.finish.imag
            t = u/c.width
            y = y0+(y1-y0)*t*t*(3-2*t)
            slope = (y1-y0)*6*t*(1-t)/c.width
            direction = complex(sign, slope)
            return complex(x, y), direction/abs(direction), (
                c.width-u if lane < 4 else math.inf)
        angle = (u-c.width)/self.r
        offset = complex(sign*math.sin(angle), -math.cos(angle))
        tangent = complex(sign*math.cos(angle), math.sin(angle))
        return self.poles[lane] + self.r*offset, tangent, 0.


class Tracker:
    def __init__(self, course):
        self.path = course
        self.s = 0.
        self.v = 0j
        self.w = 0.
        self.settled = 0.
        self.done = False
        self.elapsed = 0.
        self.last_progress = 0.
        self.checkpoint = 0.
        self.passed = 0

    def tick(self, position, yaw, speed, gyro, dt):
        """Local start frame observation -> body velocity, angular velocity."""
        path = self.path
        c = path.cfg
        if self.done:
            return 0j, 0.
        if not all(map(math.isfinite, (position.real, position.imag, yaw, speed, gyro, dt))):
            raise ValueError("invalid feedback")
        if not 0 < dt <= .08 or speed > c.speed+.2 or abs(gyro) > c.spin+.5:
            raise ValueError("cycle or feedback out of range")
        self.elapsed += dt
        pos = position
        if min(abs(pos-p) for p in path.poles) <= path.clearance:
            raise ValueError("pole clearance")
        # Local projection prevents jumping to a neighbouring lane.
        candidates = [min(path.length, self.s + .002*i) for i in range(31)]
        self.s = min(candidates, key=lambda s: abs(path.sample(s)[0]-pos))
        target, tangent, distance = path.sample(self.s)
        if abs(pos-target) > .14:
            raise ValueError("tracking error")
        if self.s >= self.checkpoint+.03:
            self.last_progress, self.checkpoint = self.elapsed, self.s
        if self.elapsed-self.last_progress > 3 or self.elapsed > 300:
            raise ValueError("stalled or timed out")
        self.passed = min(4, int(self.s/path.step))
        remaining = path.length-self.s
        # Leave acceleration reserve for lateral correction and stop before overshoot.
        braking = c.accel*.65
        cruise = min(c.speed, math.sqrt(c.bend**2 + 2*braking*distance),
                     math.sqrt(2*braking*remaining), 2.5*remaining)
        look = min(c.preview, remaining)
        ahead = path.sample(self.s+look)[0]
        desired = tangent*cruise + c.gain*(ahead-look*tangent-pos)
        if remaining < .02:
            desired = 2.5*(path.finish-pos)
        self.v += limit(limit(desired, c.speed)-self.v, c.accel*dt)
        if c.mode == "A":
            angular = limit(-2*math.atan2(math.sin(yaw), math.cos(yaw)), .4)
        else:
            angular = c.spin
            if c.mode == "C":
                angular *= .45 + .55*min(1., distance/.5)
            angular = min(angular, remaining*2)
        self.w += limit(angular-self.w, 1.0*dt)
        if self.passed == 4 and abs(path.finish-pos) < .015:
            self.v, self.w = 0j, 0.
            self.settled = self.settled+dt if speed < .02 and abs(gyro) < .04 else 0.
            self.done = self.settled >= .35
        else:
            self.settled = 0.
        return self.v*cmath.exp(-1j*yaw), self.w


def simulate(cfg, lag=.08, scale=1., odom_bias=0.):
    path = Course(cfg)
    ctrl = Tracker(path)
    pos = velocity = 0j
    yaw = gyro = 0.
    nearest = math.inf
    dt = .02
    while not ctrl.done:
        body, angular = ctrl.tick(pos*(1+odom_bias), yaw, abs(velocity)*(1+odom_bias), gyro, dt)
        velocity += (scale*body-velocity)*min(1., dt/lag)
        gyro += (angular-gyro)*min(1., dt/lag)
        pos += velocity*cmath.exp(1j*(yaw+gyro*dt/2))*dt
        yaw += gyro*dt
        nearest = min(nearest, *(abs(pos-p) for p in path.poles))
    print(f"{cfg.mode} r={path.r} lag={lag} scale={scale} bias={odom_bias} poles={ctrl.passed} "
          f"time={ctrl.elapsed:.2f}s gap={nearest-cfg.body-cfg.marker:.3f}m "
          f"finish_error={abs(pos-path.finish):.4f}m")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Offline only")
    parser.add_argument("--mode", choices="ABC", default="A")
    parser.add_argument("--matrix", action="store_true")
    args = parser.parse_args()
    if args.matrix:
        for mode in "ABC":
            for lag, scale in [(.08, 1.), (.15, .92), (.28, .85)]:
                simulate(Settings(mode=mode), lag, scale)
        for extra in (0., .15):
            for bias in (0., .005, .01, .02, -.02):
                simulate(Settings(mode="C", extra_radius=extra), odom_bias=bias)
    else:
        simulate(Settings(mode=args.mode))
