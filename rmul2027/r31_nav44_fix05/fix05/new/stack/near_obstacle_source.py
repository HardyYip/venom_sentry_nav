#!/usr/bin/env python3
"""Source-time MID360 geometry shared by live and offline raw evidence."""
from collections import deque
import json
import math
from pathlib import Path

import numpy as np


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def rotation_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def rotate_z(points, angles):
    c, s = np.cos(angles), np.sin(angles)
    return np.column_stack((c*points[:, 0]-s*points[:, 1],
                            s*points[:, 0]+c*points[:, 1],
                            points[:, 2]))


class TimedHistory:
    """Interpolate integer-nanosecond samples without extrapolating."""
    def __init__(self, max_gap_ns, angle_column, capacity=128):
        self.max_gap_ns = max_gap_ns
        self.angle_column = angle_column
        self.samples = deque(maxlen=capacity)

    def append(self, stamp, values):
        values = np.asarray(values, dtype=float)
        if stamp <= 0 or not np.isfinite(values).all():
            return
        if self.samples and stamp <= self.samples[-1][0]:
            return
        self.samples.append((stamp, values))

    @property
    def latest(self):
        return self.samples[-1][0] if self.samples else 0

    def interpolate(self, stamps):
        if not self.samples:
            return np.empty((len(stamps), 0)), np.zeros(len(stamps), dtype=bool)
        times = np.array([t for t, _ in self.samples], dtype=np.int64)
        values = np.array([v for _, v in self.samples])
        right = np.clip(np.searchsorted(times, stamps, side='left'), 0, len(times)-1)
        left = np.maximum(right-1, 0)
        exact = times[right] == stamps
        left = np.where(exact, right, left)
        gap = times[right] - times[left]
        valid = exact | ((gap > 0) & (gap <= self.max_gap_ns)
                         & (times[left] <= stamps) & (stamps <= times[right]))
        fraction = np.divide(stamps-times[left], gap, out=np.zeros(len(stamps)), where=gap>0)
        delta = values[right] - values[left]
        col = self.angle_column
        delta[:, col] = np.arctan2(np.sin(delta[:, col]), np.cos(delta[:, col]))
        return values[left] + fraction[:, None]*delta, valid


class CADMask:
    """Existing CAD-derived convex horizontal sections in each link's frame."""
    def __init__(self, path):
        source = json.loads(Path(path).read_text(encoding='utf-8-sig'))
        self.layers = {}
        for name in ('chassis', 'gimbal_yaw'):
            layers = []
            for lo, hi, planes in source[name]['layers']:
                p = np.asarray(planes, dtype=float)
                if (not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi
                    or p.ndim != 2 or p.shape[1] != 3 or len(p) < 3
                    or not np.isfinite(p).all()):
                    raise ValueError(f'invalid CAD mask layer for {name}')
                layers.append((lo, hi, p))
            if not layers:
                raise ValueError(f'empty CAD mask for {name}')
            self.layers[name] = layers


class NearGeometry:
    def __init__(self, mount, mask):
        self.mask = mask
        self.pivot = np.asarray(mount['yaw_feedback']['pivot_xyz_m'], dtype=float)
        self.imu_rotation = rotation_rpy(*np.radians(mount['rpy_deg']))
        self.imu_translation = np.asarray(mount['translation_xyz_m'], dtype=float)
        view = mount['view_control']
        self.scan_rotation = np.asarray(view['imu_from_scan_rotation'], dtype=float).reshape(3, 3)
        self.scan_translation = np.asarray(view['imu_from_scan_translation_m'], dtype=float)
        self.max_height = float(mount.get('obstacle_max_height_m', 2.))
        if not np.isfinite([*self.pivot, *self.imu_translation, *self.scan_translation]).all():
            raise ValueError('invalid measured mount')
        if not np.allclose(self.scan_rotation.T @ self.scan_rotation, np.eye(3), atol=1e-6):
            raise ValueError('invalid scan-to-IMU rotation')

    def link_coordinates(self, scan, yaw):
        imu = scan @ self.scan_rotation.T + self.scan_translation
        gimbal = imu @ self.imu_rotation.T + self.imu_translation - self.pivot
        return rotate_z(gimbal, yaw) + self.pivot, gimbal

    def ray_origins(self, yaw):
        # The optical origin in the yaw link is constant; rotate it once
        # per timestamp without multiplying a full zero-filled point array.
        imu_origin=self.scan_translation
        gimbal_origin=imu_origin@self.imu_rotation.T+self.imu_translation-self.pivot
        gimbal=np.broadcast_to(gimbal_origin,(len(yaw),3))
        return rotate_z(gimbal,yaw)+self.pivot,gimbal

    def measured_gimbal_clutter(self, scan, yaw, chassis=None):
        # A second echo population stays fixed in MID360 coordinates while
        # the gimbal turns: live yaw +0.295 -> -0.956 rad moved its chassis
        # coordinates, but not this narrow raw scan lobe. 120 live scans at
        # the second yaw put it at range .415-.493 m, azimuth -24.5..+17.3
        # deg and elevation +2.8..+12.0 deg; its chassis height was
        # .041-.082 m.  Keep small margins on that measured lobe and reject
        # only its low band, so higher/other-bearing near obstacles survive.
        radius = np.sqrt(np.sum(scan*scan, axis=1))
        azimuth = np.degrees(np.arctan2(scan[:, 1], scan[:, 0]))
        elevation = np.degrees(np.arcsin(np.clip(
            scan[:, 2] / np.maximum(radius, 1e-9), -1., 1.)))
        lobe = ((radius >= .405) & (radius <= .505)
                & (azimuth >= -28.) & (azimuth <= 24.)
                & (elevation >= 2.) & (elevation <= 14.))
        if not np.any(lobe):
            return lobe
        if chassis is None:
            chassis, _ = self.link_coordinates(scan, yaw)
        return lobe & (chassis[:, 2] >= .03) & (chassis[:, 2] <= .10)

    def measured_weak_near_clutter(self, scan, chassis):
        """Measured extension of the self-reflection lobe for tag 0x20.

        On 2026-12-21 the operator confirmed the region clear. The live
        false cluster had range .452-.524 m, azimuth -18.1..3.3 deg,
        elevation 14.27..21.27 deg and height .062..122 m. Restrict this
        additional mask to weak near marking; normal returns and higher
        parts of an obstacle continue through the existing safety filters.
        """
        radius=np.linalg.norm(scan,axis=1)
        azimuth=np.degrees(np.arctan2(scan[:,1],scan[:,0]))
        elevation=np.degrees(np.arctan2(scan[:,2],np.linalg.norm(scan[:,:2],axis=1)))
        return ((radius>=.445)&(radius<=.535)&(azimuth>=-20.)&(azimuth<=5.)
                &(elevation>=14.)&(elevation<=22.)&(chassis[:,2]>=.04)&(chassis[:,2]<=.135))


if __name__ == "__main__":
    # Legacy launch files may still select this filename.
    import runpy
    runpy.run_path(str(Path(__file__).with_name("evidence_source.py")), run_name="__main__")
