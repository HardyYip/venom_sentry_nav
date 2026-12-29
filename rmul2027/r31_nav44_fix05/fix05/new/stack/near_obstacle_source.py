#!/usr/bin/env python3
"""Mark near MID360 returns with source-time chassis and big-yaw geometry."""
from collections import deque
import json
import math
import struct
from pathlib import Path
import time

import numpy as np
import rclpy
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
import yaml

HERE = Path(__file__).resolve().parent
NS = 1_000_000_000
MIN_RANGE_M = .10
MAX_RANGE_M = .60  # overlap Point-LIO's existing 0.50 m blind distance
MAX_SCAN_AGE_NS = 350_000_000


def stamp_ns(stamp):
    return int(stamp.sec) * NS + int(stamp.nanosec)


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

    def inside(self, points, link):
        contained = np.zeros(len(points), dtype=bool)
        for lo, hi, planes in self.layers[link]:
            candidates = np.flatnonzero((points[:, 2] >= lo) & (points[:, 2] <= hi))
            if len(candidates):
                distances = points[candidates, :2] @ planes[:, :2].T + planes[:, 2]
                contained[candidates] |= np.all(distances <= 1e-6, axis=1)
        return contained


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

    def measured_short_range_echo(self, scan, yaw):
        # All measured near-end returns are within .25 m of the MID360.
        # Their chassis coordinates change with gimbal yaw; at -1.75 rad
        # they covered .08-.17 m in nearly every direction and mapped inside
        # the robot.  A chassis-oriented box therefore cannot follow them.
        # Raw range is the stable invariant: reject only this short near-end
        # band and leave every >=.25 m return to the normal geometry/CAD/
        # height checks (including the separately measured fixed lobe).
        return np.sum(scan*scan, axis=1) <= .25**2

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

    def transform(self, scan, yaw, pose):
        # Each return is first transformed into the zero-yaw gimbal frame.
        chassis, gimbal = self.link_coordinates(scan, yaw)
        self_points = self.mask.inside(chassis, 'chassis') | self.mask.inside(gimbal, 'gimbal_yaw')
        height_ok = (chassis[:, 2] >= .06) & (chassis[:, 2] <= self.max_height)
        keep = ~self_points & height_ok
        world = rotate_z(chassis[keep], pose[keep, 2])
        world[:, :2] += pose[keep, :2]
        return world, int(self_points.sum()), int((~self_points & ~height_ok).sum())


class NearSource(Node):
    def __init__(self):
        super().__init__('rmul_near_obstacle_source')
        mount = yaml.safe_load((HERE/'mount.yaml').read_text())
        yaw = mount['yaw_feedback']
        if not yaw.get('enabled'):
            raise ValueError('near CAD masking requires the actual big-yaw transform')
        gap = int(float(yaw['max_interpolation_gap_s'])*NS)
        self.yaw_name = yaw['joint_name']
        self.yaw_sign = float(yaw['encoder_sign'])
        self.yaw_zero = float(yaw['encoder_zero_rad'])
        self.geometry = NearGeometry(mount, CADMask(HERE/'cad_self_mask.json'))
        self.yaw_history = TimedHistory(gap, 0)
        self.pose_history = TimedHistory(gap, 2)
        self.pending = deque(maxlen=8)
        self.last_base = 0
        self.cloud_pub = self.create_publisher(PointCloud2, '/rmul_demo/near_obstacles', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/rmul_demo/near_obstacle_status', 10)
        self.create_subscription(CustomMsg, '/livox/lidar', self.on_scan, qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/rmul_demo/odometry', self.on_pose, 30)
        self.create_subscription(JointState, yaw['topic'], self.on_yaw, qos_profile_sensor_data)
        self.create_timer(.02, self.drain)

    def on_yaw(self, msg):
        if self.yaw_name not in msg.name:
            return
        index = msg.name.index(self.yaw_name)
        if index >= len(msg.position):
            return
        angle = self.yaw_sign*(msg.position[index]-self.yaw_zero)
        self.yaw_history.append(stamp_ns(msg.header.stamp), [angle])

    def on_pose(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.pose_history.append(stamp_ns(msg.header.stamp), [p.x, p.y, heading])

    def on_scan(self, raw):
        # Livox CustomMsg CDR: aligned Header, timebase, count, id/reserved,
        # sequence length, then 19-byte CustomPoint records aligned to 4 bytes.
        # Avoid creating thousands of Python objects per live 10 Hz scan.
        if len(raw) < 16:
            return
        endian = '<' if raw[1] & 1 else '>'
        sec, nsec, frame_len = struct.unpack_from(endian+'iII', raw, 4)
        header_end = 16+frame_len
        if raw[16:header_end] != b'livox_frame\x00':
            return
        aligned = (header_end-4+7)//8*8+4
        point_start = aligned+20
        if len(raw) < point_start:
            return
        base, count = struct.unpack_from(endian+'QI', raw, aligned)
        sequence_count = struct.unpack_from(endian+'I', raw, aligned+16)[0]
        now = self.get_clock().now().nanoseconds
        if (base != sec*NS+nsec or base <= self.last_base or count != sequence_count
                or not -100_000_000 <= now-base <= MAX_SCAN_AGE_NS
                or (count and len(raw) < point_start+(count-1)*20+19)):
            return
        self.last_base = base
        if count:
            offsets = np.ndarray((count,), dtype=endian+'u4', buffer=raw,
                                 offset=point_start, strides=(20,))
            xyz = np.ndarray((count, 3), dtype=endian+'f4', buffer=raw,
                             offset=point_start+4, strides=(20, 4)).astype(np.float64)
            tags = np.ndarray((count,), dtype='u1', buffer=raw,
                              offset=point_start+17, strides=(20,))
            lines = np.ndarray((count,), dtype='u1', buffer=raw,
                               offset=point_start+18, strides=(20,))
            distance2 = np.sum(xyz*xyz, axis=1)
            flags = tags & 0x30
            keep = ((lines < 4) & ((flags == 0) | (flags == 0x10))
                    & (offsets <= 200_000_000)
                    & (distance2 >= MIN_RANGE_M**2) & (distance2 <= MAX_RANGE_M**2))
            points = xyz[keep]
            stamps = base + offsets[keep].astype(np.int64)
        else:
            points = np.empty((0, 3))
            stamps = np.empty(0, dtype=np.int64)
        if not len(points):
            stamps = np.array([base], dtype=np.int64)
        self.pending.append((time.monotonic(), stamps, points, count))
        self.drain()

    def publish(self, world, stamp, input_count, candidate_count, aligned_count, self_removed, height_removed, short_echo_removed=0, gimbal_echo_removed=0, inside_body_scan=None):
        if len(world):
            # Retain all occupied heights; prefer an actual return over a centroid.
            cells = np.floor(world/.025).astype(np.int64)
            _, first = np.unique(cells, axis=0, return_index=True)
            world = world[first]
        header = Header(stamp=Time(nanoseconds=int(stamp)).to_msg(), frame_id='odom')
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, world.astype(np.float32)))
        self.status_pub.publish(String(data=json.dumps({
            'source_stamp_ns': int(stamp), 'input_points': input_count,
            'near_candidates': candidate_count, 'aligned_points': aligned_count,
            'cad_self_removed': self_removed,
            'short_echo_removed': short_echo_removed,
            'gimbal_echo_removed': gimbal_echo_removed,
            'sensor_echo_removed': short_echo_removed + gimbal_echo_removed,
            'height_removed': height_removed,
            'inside_body_scan': [] if inside_body_scan is None else inside_body_scan,
            'marking_points': len(world)})))

    def drain(self):
        while self.pending:
            received, stamps, points, input_count = self.pending[0]
            end = int(stamps.max())
            now = self.get_clock().now().nanoseconds
            if time.monotonic()-received > .35 or now-end > MAX_SCAN_AGE_NS:
                self.pending.popleft()
                self.status_pub.publish(String(data=json.dumps({
                    'source_stamp_ns': end, 'reason': 'source_pose_unavailable',
                    'near_candidates': len(points), 'marking_points': 0})))
                continue
            if not len(points):
                self.pending.popleft()
                self.publish(points, end, input_count, 0, 0, 0, 0)
                continue
            if end > min(self.pose_history.latest, self.yaw_history.latest):
                break
            self.pending.popleft()
            pose, pose_valid = self.pose_history.interpolate(stamps)
            yaw, yaw_valid = self.yaw_history.interpolate(stamps)
            valid = pose_valid & yaw_valid
            aligned_scan = points[valid]
            aligned_yaw = yaw[valid, 0]
            short_echo = self.geometry.measured_short_range_echo(aligned_scan, aligned_yaw)
            without_short = ~short_echo
            gimbal_echo = np.zeros(len(aligned_scan), dtype=bool)
            if np.any(without_short):
                gimbal_echo[without_short] = self.geometry.measured_gimbal_clutter(
                    aligned_scan[without_short], aligned_yaw[without_short])
            keep = without_short & ~gimbal_echo
            remaining_scan = aligned_scan[keep]
            remaining_yaw = aligned_yaw[keep]
            chassis, gimbal = self.geometry.link_coordinates(remaining_scan, remaining_yaw)
            own = self.geometry.mask.inside(chassis, 'chassis') | self.geometry.mask.inside(gimbal, 'gimbal_yaw')
            inner = (~own & (chassis[:, 2] >= .06) & (chassis[:, 2] <= self.geometry.max_height)
                     & (np.sum(chassis[:, :2]**2, axis=1) < .30**2))
            inner_diagnostic = np.column_stack((remaining_scan[inner], chassis[inner])).round(4).tolist()
            world, self_removed, height_removed = self.geometry.transform(
                remaining_scan, remaining_yaw, pose[valid][keep])
            self.publish(world, end, input_count, len(points), int(valid.sum()),
                         self_removed, height_removed, int(short_echo.sum()),
                         int(gimbal_echo.sum()), inner_diagnostic)


def main():
    rclpy.init()
    node = NearSource()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
