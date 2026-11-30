"""Measure obstacles in the original travel corridor from local lidar scans."""

from collections import deque
from dataclasses import dataclass

import numpy as np

MAX_AGE_S = 0.25
CONFIRM_S = 0.15
STOP_WINDOW_S = 0.40
LOOKAHEAD_M = 4.5
STATIC_REJECTION_M = 0.16
MAX_LONGITUDINAL_GAP_M = 0.15
MAX_STATIONARY_SPREAD_M = 0.09


@dataclass(frozen=True)
class LaneReturn:
    stamp: float
    along: float
    lateral: float
    cells: int


class LidarLane:
    def __init__(self, start, goal, map_origin, static_distance, resolution, radius):
        self.start = np.asarray(start)
        route = np.asarray(goal) - self.start
        length = float(np.linalg.norm(route))
        self.forward = route / max(length, 1e-6)
        self.lateral = np.array([-self.forward[1], self.forward[0]])
        self.basis = np.stack((self.forward, self.lateral), axis=1)
        self.far = min(length, LOOKAHEAD_M)
        self.half_width = 2 * radius + 0.16
        self.map_origin = map_origin
        self.static_distance = static_distance
        self.resolution = resolution
        self.history = {sensor: deque(maxlen=50) for sensor in ('odin', 'mid')}

    def observe(self, sensor, stamp, points):
        history = self.history[sensor]
        if history and stamp <= history[-1][0]:
            return
        projected = (points - self.start) @ self.basis
        mask = ((projected[:, 0] >= -0.60) & (projected[:, 0] <= self.far)
                & (np.abs(projected[:, 1]) <= self.half_width))
        cells = np.floor((points[mask] - self.map_origin) / self.resolution).astype(int)
        lane = projected[mask]
        x, y = cells.T
        row_count, col_count = self.static_distance.shape
        valid = (x >= 0) & (x < col_count) & (y >= 0) & (y < row_count)
        free = self.static_distance[y[valid], x[valid]] >= STATIC_REJECTION_M
        lane = lane[valid][free]
        nearest = None
        if len(lane) >= 4:
            lane = lane[np.argsort(lane[:, 0])]
            boundaries = np.flatnonzero(np.diff(lane[:, 0]) > MAX_LONGITUDINAL_GAP_M) + 1
            for cluster in np.split(lane, boundaries):
                if len(cluster) < 4 or np.ptp(cluster[:, 0]) > 0.75:
                    continue
                along, lateral = np.median(cluster, axis=0)
                nearest = LaneReturn(stamp, float(along), float(lateral), len(cluster))
                break
        history.append((stamp, nearest))
        return nearest

    def _recent(self, now, duration, predicate, after=-np.inf):
        """Use a full, uninterrupted window from one sensor."""
        for sensor, history in self.history.items():
            if not history or not -0.02 <= now - history[-1][0] <= MAX_AGE_S:
                continue
            end = history[-1][0]
            window = []
            for stamp, hit in reversed(history):
                if stamp < after or hit is None or (window and window[-1].stamp - stamp > MAX_AGE_S):
                    break
                window.append(hit)
                if end - stamp >= duration:
                    if predicate(window):
                        yield sensor, window[0]
                    break

    def occupied_ahead(self, now):
        def ahead(window):
            return min(hit.along for hit in window) > 0.25
        return min(self._recent(now, CONFIRM_S, ahead),
                   key=lambda sample: sample[1].along, default=None)

    def approaching(self, sensor, first, now):
        history = self.history[sensor]
        latest = [hit for stamp, hit in history if 0 <= now - stamp <= MAX_AGE_S and hit is not None]
        return len(latest) >= 2 and all(
            0 < hit.along <= first.along - 0.14 and abs(hit.lateral - first.lateral) < 0.32
            for hit in latest[-2:]
        )

    def obstacle_unseen(self, now, duration):
        for history in self.history.values():
            if not history or not -0.02 <= now - history[-1][0] <= MAX_AGE_S:
                return False
            end = history[-1][0]
            previous = end
            for stamp, hit in reversed(history):
                if hit is not None or previous - stamp > MAX_AGE_S:
                    return False
                if end - stamp >= duration:
                    break
                previous = stamp
            else:
                return False
        return True

    def settled_near_passage(self, now, initial_along, after=-np.inf):
        def settled(window):
            xs = [hit.along for hit in window]
            ys = [hit.lateral for hit in window]
            return (
                max(xs) <= 0.25
                and initial_along - max(xs) >= 0.30
                and np.ptp(xs) <= MAX_STATIONARY_SPREAD_M
                and np.ptp(ys) <= MAX_STATIONARY_SPREAD_M
            )
        return next(self._recent(now, STOP_WINDOW_S, settled, after), None)

    def position(self, hit):
        return self.start + hit.along * self.forward + hit.lateral * self.lateral
