#!/usr/bin/env python3
"""Bridge Point-LIO poses to chassis odometry and check raw MID360 coverage."""
import argparse
from nav44 import FRAME_CHASSIS, FRAME_RADAR, Link, Monitor
from idle_axis import IdleAxis
import json
from collections import deque
import math
import signal
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, String
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from geometry_filter import FREE, HIT, WEAK_NEAR
from gimbal_transform import YawHistory, imu_mount_at_yaw
from gimbal_view import ActiveView, limited_planar_command


def rotation_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rotation_quaternion(q):
    x, y, z, w = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError('invalid Point-LIO quaternion')
    x, y, z, w = np.array([x, y, z, w]) / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def quaternion_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
            cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)


def yaw_of(matrix):
    return math.atan2(matrix[1, 0], matrix[0, 0])


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def transform(parent, child, stamp, translation, quaternion):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.header.stamp = stamp
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, translation)
    q = msg.transform.rotation
    q.x, q.y, q.z, q.w = map(float, quaternion)
    return msg


class Adapter(Node):
    def __init__(self, config, arm, lio_deskew=False, evidence_required=False):
        super().__init__('rmul_single_mid_adapter')
        self.arm = arm
        self.evidence_required = evidence_required
        self.evidence_stamp = None
        self.evidence_received = -math.inf
        limits = yaml.safe_load((Path(__file__).resolve().parent/'limits.yaml').read_text())
        self.speed_cap = float(limits['max_speed_mps'])
        self.accel_cap = float(limits['max_accel_mps2'])
        if not 0 < self.accel_cap <= 1.75:
            raise ValueError('invalid acceleration cap')
        self.last_output = np.zeros(2)
        self.last_tick = time.monotonic()
        self.raw_received = -math.inf
        if not (0 < self.speed_cap <= 2.):
            raise ValueError('invalid speed cap')
        self.mount = np.array(config['translation_xyz_m'], dtype=float)
        self.rpy = np.radians(config['rpy_deg'])
        self.base_from_imu = rotation_rpy(*self.rpy)
        self.radius = float(config['robot_radius_m'])
        if not np.isfinite([*self.mount, *self.rpy, self.radius]).all() or not 0 < self.radius < .5:
            raise ValueError('check measured mount and radius against filter bounds')
        if arm and config.get('mount_confirmed') is not True:
            raise ValueError('physical mount and radius must be confirmed before enabling chassis output')
        feedback = config.get('yaw_feedback', {})
        self.dynamic_yaw = feedback.get('enabled', False)
        self.yaw_history = None
        self.yaw_topic = feedback.get('topic', '/joint_states')
        self.yaw_joint = feedback.get('joint_name', 'gimbal_yaw_joint')
        self.yaw_pivot = np.array(feedback.get('pivot_xyz_m', [0., 0., 0.]), dtype=float)
        self.yaw_zero = float(feedback.get('encoder_zero_rad', 0.))
        self.yaw_sign = float(feedback.get('encoder_sign', 1.))
        self.yaw_time_offset = float(feedback.get('time_offset_s', 0.))
        if not math.isfinite(self.yaw_time_offset) or abs(self.yaw_time_offset) > .25:
            raise ValueError('invalid big-yaw time_offset_s')
        if self.dynamic_yaw:
            if self.yaw_pivot.shape != (3,) or not np.isfinite(self.yaw_pivot).all():
                raise ValueError('invalid yaw pivot')
            if not math.isfinite(self.yaw_zero) or self.yaw_sign not in (-1., 1.):
                raise ValueError('invalid big-yaw encoder zero or sign')
            if arm and feedback.get('confirmed') is not True:
                raise ValueError('measure big-yaw pivot, encoder zero and sign before enabling chassis output')
            self.yaw_history = YawHistory(float(feedback.get('max_interpolation_gap_s', .15)),
                                          float(feedback.get('timeout_s', .25)))
        imu = config.get('imu_health', {})
        self.imu_required = imu.get('enabled', False)
        self.imu_topic = imu.get('topic', '/livox/imu')
        self.imu_timeout = float(imu.get('timeout_s', .25))
        if not 0 < self.imu_timeout <= .5:
            raise ValueError('invalid IMU timeout')
        if arm and not self.imu_required:
            raise ValueError('real chassis output requires live primary IMU health monitoring')
        self.imu_stamp = None
        self.imu_received = -math.inf
        self.imu_gyro = math.inf
        self.external_stop = False
        self.recovery_stop = False
        self.scan_spin_rad_s = 0.0
        self.manual_stop = bool(arm)
        self.manual_stop_since = time.monotonic() if self.manual_stop else None
        self.chassis_coast = False
        self.active_goal_ids = []
        self.cancel_pending = None
        self.last_cancel_attempt = -math.inf
        view = config.get('view_control', {})
        # This is the physical Livox emitting origin in the IMU body frame.
        self.scan_origin = np.asarray(view.get('imu_from_scan_translation_m'), dtype=float)
        if self.scan_origin.shape != (3,) or not np.isfinite(self.scan_origin).all():
            raise ValueError('valid imu_from_scan_translation_m is required for clearing rays')
        self.view = ActiveView(view) if view.get('enabled',False) else None
        if self.view is not None and (not self.dynamic_yaw or not self.imu_required):
            raise ValueError('active observation requires measured big-yaw and IMU health')
        if arm and self.dynamic_yaw and (self.view is None or view.get('confirmed') is not True):
            raise ValueError('verify actual Nero gimbal command interface before enabling moving-yaw real navigation')
        self.last_view_log = -math.inf
        self.obstacle_diag = {}
        self.view_poses = deque(maxlen=64)
        self.raw_vector = np.zeros(2)
        self.pose_queue = deque(maxlen=64)
        self.last_pose_input = 0.
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.origin = None
        self.previous = None
        self.pose_stamp = None
        self.cloud_stamp = None
        self.pose_received = self.cloud_received = self.command_received = -math.inf
        self.command = Twist()
        self.fault = None
        self.last_status = None
        self.ready_since = math.inf
        self.odom_pub = self.create_publisher(Odometry, '/rmul_demo/odometry', 10)
        nav44=config['nav44']
        frame = {'chassis': FRAME_CHASSIS, 'radar': FRAME_RADAR}[nav44.get('velocity_frame','chassis')]
        source = nav44.get('feedback_source', 'monitor')
        if source not in ('monitor', 'can1_dm4310_024', 'nero_ipc_nrfb'):
            raise ValueError('unknown big yaw feedback source')
        self.nrfb = arm and source == 'nero_ipc_nrfb'
        self.monitor_ok = not self.nrfb
        self.last_monitor_check = -math.inf
        self.idle_axis = IdleAxis() if arm and nav44.get('supervised_idle_axis') is True else None
        if arm:
            if not (nav44.get('calibration_verified') is True and
                    nav44.get('monitor_timing_verified') is True and
                    self.dynamic_yaw and self.view is not None and evidence_required):
                raise ValueError('Nero #44 calibration and feedback verification required')
            if self.get_parameter('use_sim_time').value:
                raise ValueError('live IPC forbidden with simulation clock')
            if self.yaw_sign!=1. or self.yaw_zero!=0.:
                raise ValueError('expected calibrated big axis')
            if not nav44.get('socket') or not nav44.get('runtime_json'):
                raise ValueError('missing Nero socket or runtime path')
            self.monitor=Monitor(nav44['runtime_json'])
            if source=='can1_dm4310_024':
                from axis44 import Axis44
                self.monitor=Axis44(self.monitor)
            self.feedback_pub=self.create_publisher(JointState,self.yaw_topic,qos_profile_sensor_data)
            self.create_timer(.02,self.read_big_axis)
        else:
            self.preview_pub=self.create_publisher(Twist,'/rmul_demo/cmd_vel_preview',1)
        self.cmd_pub = Link(self, float(nav44['radar_in_base_at_joint_zero_rad']),
                            nav44['socket'] if arm else None,
                            float(nav44.get('chassis_yaw_in_base_rad', 0.)), frame,
                            feedback=self.nrfb)
        if self.nrfb:
            self.cmd_pub.subscribe_feedback(force=True)
        self.status_pub = self.create_publisher(String, '/rmul_demo/status', 10)
        latch_qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.manual_stop_pub = self.create_publisher(Bool,'/rmul_demo/emergency_stop_state',latch_qos)
        self.manual_stop_srv = self.create_service(SetBool,'/rmul_demo/emergency_stop',self.on_manual_stop)
        self.cancel_client = self.create_client(CancelGoal,'/navigate_to_pose/_action/cancel_goal')
        self.manual_stop_pub.publish(Bool(data=self.manual_stop))
        suffix = '_deskewed' if lio_deskew else ''
        self.create_subscription(Odometry, '/rmul_demo/lio/aft_mapped_to_init'+suffix, self.on_pose, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/rmul_demo/ray_evidence', self.on_cloud, qos_profile_sensor_data)
        if evidence_required:
            self.create_subscription(String,'/rmul_demo/ray_evidence_status',self.on_evidence,10)
        self.create_subscription(Twist, '/rmul_demo/cmd_vel_nav', self.on_command, 1)
        self.create_subscription(Twist, '/rmul_demo/cmd_vel_raw', self.on_raw, 1)
        if self.dynamic_yaw and not self.nrfb:
            self.create_subscription(JointState, self.yaw_topic, self.on_joint, qos_profile_sensor_data)
        if self.imu_required:
            self.create_subscription(Imu, self.imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Bool, '/safety_stop', self.on_external_stop, 10)
        self.create_subscription(Bool, '/recovery/stop', self.on_recovery_stop, 10)
        self.create_subscription(Float32, '/rmul_demo/scan_spin_rad_s', self.on_scan_spin, 10)
        if self.view is not None:
            if view.get('track_gaze',False):
                from rmul_c072_planner.msg import ObservedObstacles
                self.create_subscription(ObservedObstacles,'/c072/observed_obstacles',self.on_tracks,qos_profile_sensor_data)
            self.gimbal_topic='/rmul_demo/cmd_gimbal_joint_preview'
            if not arm:self.gimbal_pub=self.create_publisher(JointState,self.gimbal_topic,1)
            self.view_pub = self.create_publisher(String,'/rmul_demo/view_status',10)
            self.create_subscription(NavPath,'/plan',self.on_plan,2)
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',self.on_goals,qos)
        self.create_timer(.05, self.tick)

    def read_big_axis(self):
        try:
            if self.count_publishers(self.yaw_topic)>1:
                raise RuntimeError('duplicate joint feedback')
            now_ns = self.get_clock().now().nanoseconds
            if self.nrfb:
                samples = self.cmd_pub.drain_feedback(now_ns)
                now = time.monotonic()
                if now - self.last_monitor_check >= .1:
                    self.last_monitor_check = now
                    self.monitor_ok = False
                    self.monitor_ok = self.monitor.check_health(now_ns)
                if not self.monitor_ok:
                    return
            else:
                sample = self.monitor.read(now_ns)
                if sample is None:
                    return
                samples = [(*sample, None, None)]
            added = False
            last_pub = None
            for stamp, value, velocity, _ in samples:
                if self.nrfb:
                    # NRFB is calibrated. Feed every 200 Hz CAN sample to YawHistory,
                    # and publish only the newest sample at 50 Hz on /joint_states.
                    if (self.fault or not self.fresh_stamp(stamp*1e-9, self.yaw_history.timeout)
                            or not self.yaw_history.add(stamp*1e-9, value, now)):
                        continue
                    added = True
                if self.idle_axis is not None:
                    stopped = self.manual_stop or self.external_stop or self.recovery_stop or bool(self.fault)
                    spinning = abs(self.scan_spin_rad_s) > 1e-3
                    mode = 'locked' if stopped else ('tracking' if (self.active_goal_ids or spinning) else 'idle')
                    self.idle_axis.observe(stamp*1e-9, value, mode)
                last_pub = (stamp, value, velocity)
            if added:
                self.drain()
            if last_pub is not None:
                stamp, value, velocity = last_pub
                msg = JointState()
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
                msg.name = [self.yaw_joint]
                msg.position = [value]
                if velocity is not None:
                    msg.velocity = [velocity]
                self.feedback_pub.publish(msg)
        except RuntimeError as e:
            self.fault=str(e)
        except (OSError,KeyError,ValueError,TypeError,OverflowError):
            return  # no synthetic samples; existing freshness checks inhibit motion

    def fresh_stamp(self, stamp, max_age=.50):
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        return -.1 <= age <= max_age and stamp > 0

    def latch(self, message):
        if self.fault is None:
            self.fault = message
            self.get_logger().error(message)

    def on_evidence(self,msg):
        try:
            value=json.loads(msg.data)
            stamp=int(value['stamp_ns'])*1e-9
            if value.get('valid') is True and self.fresh_stamp(stamp):
                self.evidence_stamp=stamp
                self.evidence_received=time.monotonic()
        except (ValueError, TypeError, KeyError):
            return

    def on_external_stop(self,msg):
        self.external_stop = msg.data

    def on_recovery_stop(self,msg):
        self.recovery_stop = msg.data

    def on_scan_spin(self,msg):
        val = float(msg.data)
        if not math.isfinite(val):
            return
        val = float(np.clip(val, -4.0, 4.0))
        if abs(val) < 0.05:
            val = 0.0
        self.scan_spin_rad_s = val
        self.get_logger().info(f'scan_spin_rad_s set to {val:.2f} rad/s')

    def on_goals(self,msg):
        self.active_goal_ids = [bytes(x.goal_info.goal_id.uuid).hex() for x in msg.status_list if x.status in (1,2,3)]
        if self.view is not None:
            self.view.set_goals([bytes(x.goal_info.goal_id.uuid).hex() for x in msg.status_list if x.status in (1,2)])

    def cancel_navigation(self):
        if self.cancel_pending is not None and not self.cancel_pending.done():
            return
        if not self.cancel_client.service_is_ready():
            return
        if time.monotonic()-self.last_cancel_attempt<.5:
            return
        self.last_cancel_attempt = time.monotonic()
        # The zero GoalInfo cancels all goals on this demo's NavigateToPose action.
        self.cancel_pending = self.cancel_client.call_async(CancelGoal.Request())

    def on_manual_stop(self,request,response):
        if request.data:
            self.manual_stop=True
            self.scan_spin_rad_s=0.0
            self.manual_stop_since=time.monotonic()
            self.chassis_coast=False
            self.last_output=np.zeros(2)
            self.raw_received=self.command_received=-math.inf
            self.ready_since=math.inf
            self.cmd_pub.publish(Twist())
            self.manual_stop_pub.publish(Bool(data=True))
            self.cancel_navigation()
            response.success=True
            response.message='Software stop latched; zero velocity published; navigation cancellation requested.'
        elif self.active_goal_ids or (self.cancel_pending is not None and not self.cancel_pending.done()):
            response.success=False
            response.message='Wait for the previous navigation goal to finish cancelling.'
        else:
            self.manual_stop=False
            self.manual_stop_since=None
            self.chassis_coast=False
            self.last_output=np.zeros(2)
            self.last_tick=time.monotonic()
            self.raw_received=self.command_received=-math.inf
            self.ready_since=math.inf
            self.manual_stop_pub.publish(Bool(data=False))
            response.success=True
            response.message='Software stop released; issue a new navigation goal.'
        return response

    def on_tracks(self,msg):
        if msg.header.frame_id=='odom' and self.fresh_stamp(stamp_seconds(msg.header.stamp)):
            self.view.tracks=[(stamp_seconds(t.stamp),t.center.x,t.center.y,t.velocity.x,t.velocity.y)
                              for t in msg.obstacles]

    def on_plan(self,msg):
        if msg.header.frame_id != 'odom':
            return
        pts=np.array([[p.pose.position.x,p.pose.position.y] for p in msg.poses])
        self.view.set_plan(stamp_seconds(msg.header.stamp),time.monotonic(),pts)

    def on_imu(self, msg):
        ts = stamp_seconds(msg.header.stamp)
        if not self.fresh_stamp(ts, self.imu_timeout) or (self.imu_stamp is not None and ts <= self.imu_stamp):
            return
        a = msg.linear_acceleration
        w = msg.angular_velocity
        values = np.array([a.x, a.y, a.z, w.x, w.y, w.z])
        if not np.isfinite(values).all() or np.linalg.norm(values[:3]) <= 1e-6:
            return
        self.imu_stamp = ts
        self.imu_received = time.monotonic()
        self.imu_gyro = float(np.linalg.norm(values[3:]))

    def on_joint(self, msg):
        if self.fault or self.yaw_joint not in msg.name:
            return
        index = msg.name.index(self.yaw_joint)
        if index >= len(msg.position):
            return
        stamp = stamp_seconds(msg.header.stamp)
        if not self.fresh_stamp(stamp, self.yaw_history.timeout):
            return
        angle = self.yaw_sign * (msg.position[index] - self.yaw_zero)
        if self.yaw_history.add(stamp, angle, time.monotonic()):
            self.drain()

    def mount_at(self, stamp):
        if not self.dynamic_yaw:
            return self.base_from_imu, self.mount, 0.
        yaw = self.yaw_history.at(stamp + self.yaw_time_offset)
        if yaw is None:
            return None
        rotation, translation = imu_mount_at_yaw(
            self.base_from_imu, self.mount, self.yaw_pivot, yaw)
        return rotation, translation, yaw

    def drain(self):
        if self.fault:
            self.pose_queue.clear()
            return
        # A sensor sample may arrive just before its bracketing joint sample.
        while self.pose_queue:
            stamp, msg = self.pose_queue[0]
            if not self.fresh_stamp(stamp):
                self.pose_queue.popleft()
                continue
            mount = self.mount_at(stamp)
            if mount is None:
                if self.yaw_history.samples and self.yaw_history.samples[-1][0] >= stamp + self.yaw_time_offset:
                    self.pose_queue.popleft()
                    continue
                break
            self.pose_queue.popleft()
            self.process_pose(msg, mount)
            if self.fault:
                return

    def on_pose(self, msg):
        ts = stamp_seconds(msg.header.stamp)
        if self.fault or not self.fresh_stamp(ts) or ts <= self.last_pose_input:
            return
        if msg.header.frame_id != 'camera_init' or msg.child_frame_id != 'body':
            return
        self.last_pose_input = ts
        if not self.dynamic_yaw:
            self.process_pose(msg, self.mount_at(ts))
            return
        self.pose_queue.append((ts, msg))
        self.drain()

    def process_pose(self, msg, mount):
        if self.fault:
            return
        try:
            ts = stamp_seconds(msg.header.stamp)
            if msg.header.frame_id != 'camera_init' or msg.child_frame_id != 'body' or not self.fresh_stamp(ts):
                return
            if self.pose_stamp is not None and ts <= self.pose_stamp:
                return
            p = msg.pose.pose.position
            pos = np.array([p.x, p.y, p.z])
            base_from_imu, translation, yaw_relative = mount
            rotation = rotation_quaternion(msg.pose.pose.orientation) @ base_from_imu.T
            base = pos - rotation @ translation
            if not np.isfinite(base).all() or rotation[2, 2] < math.cos(math.radians(15)):
                raise ValueError('base tilt or mounting calibration invalid for flat-floor demo')
            yaw = yaw_of(rotation)
            if self.origin is None:
                normal = rotation_rpy(0, 0, -yaw)
                self.origin = (normal, base)
                parent = 'gimbal_yaw' if self.dynamic_yaw else 'base_link'
                offset = self.mount - self.yaw_pivot if self.dynamic_yaw else self.mount
                self.static_tf.sendTransform([
                    transform('odom', 'camera_init', msg.header.stamp, -normal @ base, quaternion_rpy(0, 0, -yaw)),
                    transform(parent, 'mid_imu', msg.header.stamp, offset, quaternion_rpy(*self.rpy)),
                    # The origin frame is intentionally aligned with mid_imu. Nav2 uses
                    # its position and the existing cloud frame separately.
                    transform('mid_imu', 'mid_lidar_origin', msg.header.stamp,
                              self.scan_origin, (0., 0., 0., 1.))])
            normal, initial = self.origin
            xy = (normal @ (base - initial))[:2]
            heading = yaw_of(normal @ rotation)
            q = quaternion_rpy(0, 0, heading)
            odom = Odometry()
            odom.header.stamp = msg.header.stamp
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.y = map(float, xy)
            orientation = odom.pose.pose.orientation
            orientation.x, orientation.y, orientation.z, orientation.w = q
            if self.previous is not None:
                old_t, old_xy, old_heading = self.previous
                dt = ts - old_t
                delta = xy - old_xy
                dxy = float(np.linalg.norm(delta))
                dyaw = abs(math.atan2(math.sin(heading-old_heading), math.cos(heading-old_heading)))
                if dxy > .20 or dyaw > .35:
                    raise ValueError(f'odometry discontinuity (dxy={dxy:.3f}m dyaw={math.degrees(dyaw):.1f}deg dt={dt:.3f}s), restart after checking localization')
                if .01 <= dt <= .5:
                    body_speed = (rotation_rpy(0, 0, -heading) @ np.r_[delta/dt, 0.])[:2]
                    odom.twist.twist.linear.x, odom.twist.twist.linear.y = map(float, body_speed)
                    odom.twist.twist.angular.z = math.atan2(math.sin(heading-old_heading), math.cos(heading-old_heading))/dt
            self.previous = (ts, xy, heading)
            self.view_poses.append((ts,xy.copy(),heading,base_from_imu,translation,yaw_relative))
            self.pose_stamp = ts
            self.pose_received = time.monotonic()
            transforms = [transform('odom', 'base_link', msg.header.stamp, [*xy, 0.], q)]
            if self.dynamic_yaw:
                transforms.append(transform('base_link', 'gimbal_yaw', msg.header.stamp,
                                            self.yaw_pivot, quaternion_rpy(0., 0., yaw_relative)))
            self.tf.sendTransform(transforms)
            self.odom_pub.publish(odom)
        except (ValueError, TypeError, FloatingPointError) as exc:
            self.latch(str(exc))

    def on_cloud(self, msg):
        # Evidence endpoints already include per-point yaw and odometry.
        ts = stamp_seconds(msg.header.stamp)
        if (self.fault or msg.header.frame_id != 'odom' or not self.fresh_stamp(ts)
                or not msg.width * msg.height or self.pose_stamp is None
                or abs(ts - self.pose_stamp) > .40
                or (self.cloud_stamp is not None and ts <= self.cloud_stamp)):
            return
        try:
            fields = ('x', 'y', 'z', 'flags')
            values = point_cloud2.read_points(msg, field_names=fields, skip_nans=True)
            if isinstance(values, np.ndarray) and values.dtype.names:
                data = np.column_stack([values[name].reshape(-1) for name in fields])
            else:
                data = np.asarray(list(values)).reshape(-1, 4)
            data = data[np.isfinite(data).all(axis=1)]
            flags = data[:, 3].astype(np.uint8)
            # No-return, protection and weak-only points cannot grant motion.
            points = data[((flags & (HIT | FREE)) != 0) & ((flags & WEAK_NEAR) == 0), :3]
            if not len(points):
                return
            if self.view is not None:
                self.view.observe_odom(ts, points)
            self.obstacle_diag = dict(cloud_stamp=ts, measured_points=len(points),
                                      marking_points=int(np.count_nonzero(flags & HIT)))
            self.cloud_stamp = ts
            self.cloud_received = time.monotonic()
        except (ValueError, TypeError, AssertionError) as exc:
            self.latch(str(exc))

    def on_raw(self, msg):
        valid=all(math.isfinite(x) for x in (msg.linear.x,msg.linear.y,msg.angular.z))
        self.raw_received = time.monotonic() if valid else -math.inf
        self.raw_vector=np.array([msg.linear.x,msg.linear.y]) if valid else np.zeros(2)

    def on_command(self, msg):
        self.command = msg
        self.command_received = time.monotonic()

    def tick(self):
        now = time.monotonic()
        status = self.fault or 'ready'
        if not self.fault:
            if not self.monitor_ok:
                status = 'nero_monitor_unhealthy'
            elif self.dynamic_yaw and not self.yaw_history.healthy(
                    self.get_clock().now().nanoseconds * 1e-9, now):
                status = 'gimbal_feedback_stale'
            elif self.imu_required and (self.imu_stamp is None or
                    now-self.imu_received > self.imu_timeout or
                    not self.fresh_stamp(self.imu_stamp,self.imu_timeout)):
                status = 'primary_imu_stale'
            elif (self.pose_stamp is None or now - self.pose_received > .50 or
                not self.fresh_stamp(self.pose_stamp)):
                status = 'odometry_stale'
            elif (self.cloud_stamp is None or now - self.cloud_received > .50 or
                  not self.fresh_stamp(self.cloud_stamp)):
                status = 'obstacle_cloud_stale'
            elif self.evidence_required and (self.evidence_stamp is None or now-self.evidence_received>.50 or not self.fresh_stamp(self.evidence_stamp)):
                status = 'ray_evidence_stale'
        if self.external_stop or self.recovery_stop:
            status='external_or_recovery_stop'
        if self.manual_stop:
            status='manual_stop'
            if self.active_goal_ids:
                self.cancel_navigation()
        # Form the exact speed/acceleration-limited command before querying
        # the observation gate. Freshness and ready transitions are still
        # checked at publication, so this preview never authorizes motion.
        preview=np.zeros(2)
        if now-min(self.command_received,self.raw_received)<=.25 and math.isfinite(self.command.angular.z):
            preview=limited_planar_command(
                [self.command.linear.x,self.command.linear.y],self.last_output,
                now-self.last_tick,min(self.speed_cap,.18) if self.view and now<self.view.flank_until else self.speed_cap,self.accel_cap)
        view_permit = self.view is None
        if self.view is not None:
            ros=self.get_clock().now().nanoseconds*1e-9
            if self.view_poses:
                stamp,xy,heading,rotation,translation,yaw=self.view_poses[-1]
                self.cmd_pub.set_pose(stamp,heading,yaw)
                if self.arm and status=='ready' and not 0<=ros-stamp<.2:
                    status='nav44_pose_stale'
            else:
                xy,heading,rotation,translation,yaw=np.zeros(2),0.,self.base_from_imu,self.mount,0.
            healthy=status=='ready' and bool(self.view_poses) and (self.arm or self.count_publishers(self.gimbal_topic)<=1)
            raw=self.raw_vector if now-self.raw_received<=.25 else np.zeros(2)
            smooth=np.array([self.command.linear.x,self.command.linear.y]) if now-self.command_received<=.25 else np.zeros(2)
            if not np.isfinite(smooth).all():
                smooth=np.zeros(2)
                healthy=False
            view_permit,reason,target=self.view.tick(
                now,ros,healthy,np.r_[xy,0.],heading,rotation_rpy(0.,0.,heading),
                rotation,translation,yaw,self.imu_gyro,raw,smooth,preview)
            if self.idle_axis is not None and not self.active_goal_ids:
                target=None
                if (healthy and not self.manual_stop and not self.external_stop
                        and not self.recovery_stop and not self.fault
                        and not np.any(raw) and not np.any(smooth) and not np.any(self.last_output)):
                    target=self.idle_axis.correction(stamp,yaw,healthy)
            if abs(self.scan_spin_rad_s) > 1e-3:
                if (healthy and not self.manual_stop and not self.external_stop
                        and not self.recovery_stop and not self.fault):
                    target = yaw + float(np.clip(self.scan_spin_rad_s / 5.0, -.80, .80))
                else:
                    target = None
            if target is not None and healthy:
                try:
                    decoded=self.cmd_pub.aim(target)
                    if decoded is not None:
                        cmd=JointState()
                        cmd.header.stamp=self.get_clock().now().to_msg()
                        cmd.name=[self.yaw_joint]
                        cmd.position=[self.yaw_zero+self.yaw_sign*decoded]
                        self.gimbal_pub.publish(cmd)
                except (OSError,ValueError) as e:
                    self.fault=status='nav44_observation_failed: '+str(e)
            view_diagnostic = json.dumps(dict(self.view.last_diag, marking=self.obstacle_diag,
                                              scan_spin_rad_s=self.scan_spin_rad_s),
                                         separators=(',', ':'))
            self.view_pub.publish(String(data=view_diagnostic))
            if self.view.active_id and now - self.last_view_log >= 1.:
                self.get_logger().info('MID360 observation ' + view_diagnostic)
                self.last_view_log = now
            if status=='ready' and (self.view.active_id or self.view.multiple_goals) and not view_permit:
                status='view_'+reason
        if status == 'ready' and self.last_status != 'ready':
            self.ready_since = now
        elif status != 'ready':
            self.ready_since = math.inf
        output = Twist()
        if status == 'ready' and view_permit and self.ready_since <= min(self.command_received,self.raw_received) and now - min(self.command_received,self.raw_received) <= .25:
            output.linear.x,output.linear.y=map(float,preview)
            # The fixed-yaw holonomic demonstration uses zero angular speed.
        if self.manual_stop and self.manual_stop_since is not None:
            # Two-stage emergency stop: first publish zero and let the chassis
            # brake; after odometry confirms standstill, suppress the command
            # stream. Physical brake/coast behaviour is decided by official Nero.
            if not self.chassis_coast and now-self.manual_stop_since >= .8 and len(self.view_poses) >= 2:
                newest=self.view_poses[-1]
                cutoff=newest[0]-.8
                anchor=None
                for sample in reversed(self.view_poses):
                    if sample[0] <= cutoff:
                        anchor=sample; break
                if anchor is not None and newest[0]-anchor[0] >= .75:
                    displacement=float(np.linalg.norm(newest[1]-anchor[1]))
                    if displacement <= .06:
                        self.chassis_coast=True
                        self.get_logger().info(
                            f'manual stop confirmed stationary (net {displacement:.3f} m over '
                            f'{newest[0]-anchor[0]:.2f} s); suppressing navigation velocity while latched')
        # The final acceleration-limited direction needs its own observation
        # evidence, since it can lie between the raw and smoothed directions.
        if status=='ready' and self.view is not None and np.linalg.norm([output.linear.x,output.linear.y])>1e-6:
            final_direction=math.atan2(output.linear.y,output.linear.x)+heading
            if not self.view.output_permitted(final_direction,ros,np.r_[self.view_poses[-1][1],0.],rotation_rpy(0.,0.,heading),rotation,translation):
                output=Twist()
                status='view_final_direction_not_observed'
        self.last_output = np.array([output.linear.x, output.linear.y])
        self.last_tick = now
        if not self.chassis_coast:
            self.cmd_pub.publish(output)
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mount', type=Path, required=True)
    parser.add_argument('--arm', action='store_true', help='publish actual chassis commands after physical checks')
    parser.add_argument('--lio-deskew',action='store_true')
    parser.add_argument('--evidence-required',action='store_true')
    args, ros_args = parser.parse_known_args()
    cfg = yaml.safe_load(args.mount.read_text())
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = Adapter(cfg, args.arm, args.lio_deskew, args.evidence_required)
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
            print("NAV44 packets velocity,observation",node.cmd_pub.count,flush=True)
            # Allow the asynchronous publisher to deliver the final stop.
            time.sleep(.05)
        node.cmd_pub.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
