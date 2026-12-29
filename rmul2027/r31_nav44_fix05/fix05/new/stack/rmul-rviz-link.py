#!/usr/bin/env python3
"""Single authenticated SSH stream for RViz telemetry, goals and STOP."""
import argparse
from collections import OrderedDict, deque
import json
import shlex
import struct
import subprocess
import sys
import threading
import time
import uuid

import rclpy
from geometry_msgs.msg import PolygonStamped, PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage

TOPICS = {
    '/tf': (TFMessage, 'reliable', 0.),
    '/tf_static': (TFMessage, 'latched', 0.),
    '/rmul_demo/lio/cloud_registered': (PointCloud2, 'sensor', .5),
    '/rmul_demo/obstacles': (PointCloud2, 'sensor', .1),
    '/global_costmap/costmap': (OccupancyGrid, 'latched', .2),
    '/local_costmap/costmap': (OccupancyGrid, 'latched', .2),
    '/local_costmap/published_footprint': (PolygonStamped, 'reliable', .1),
    '/plan': (Path, 'reliable', .0),
    '/local_plan': (Path, 'reliable', .1),
    '/rmul_demo/odometry': (Odometry, 'reliable', .05),
    '/rmul_demo/status': (String, 'reliable', .1),
    '/rmul_demo/view_status': (String, 'reliable', .1),
    '/rmul_demo/emergency_stop_state': (Bool, 'latched', 0.),
    '/rmul_demo/nero/chassis_target': (TwistStamped, 'reliable', .1),
    '/joint_states': (JointState, 'sensor', .1),
}
GOAL = '/goal_pose'
STOP = '/rmul_demo/emergency_stop'
HEADER = struct.Struct('<II')


def qos(kind):
    return QoSProfile(depth=10 if kind == 'reliable' else 1,
        reliability=ReliabilityPolicy.BEST_EFFORT if kind == 'sensor' else ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if kind == 'latched' else DurabilityPolicy.VOLATILE)


class Wire:
    def __init__(self, reader, writer):
        self.reader, self.writer = reader, writer
        self.cv = threading.Condition()
        self.control, self.inbox = deque(), deque()
        self.latest, self.results = OrderedDict(), {}
        self.closed = False
        threading.Thread(target=self.read, daemon=True).start()
        threading.Thread(target=self.write, daemon=True).start()

    def close(self):
        with self.cv:
            self.closed = True
            self.cv.notify_all()

    def put(self, meta, data=b'', key=None):
        with self.cv:
            if key is None:
                self.control.append((meta, data))
            else:
                self.latest[key] = (meta, data)
            self.cv.notify_all()

    def read(self):
        try:
            while True:
                head = self.reader.read(HEADER.size)
                if len(head) != HEADER.size:
                    break
                n, m = HEADER.unpack(head)
                if n > 16384 or m > 64 * 1024 * 1024:
                    raise ValueError('Invalid relay frame')
                meta = json.loads(self.reader.read(n))
                data = self.reader.read(m)
                if len(data) != m:
                    break
                with self.cv:
                    if meta['kind'] == 'result':
                        self.results[meta['id']] = meta
                        self.cv.notify_all()
                    else:
                        self.inbox.append((meta, data))
        except (OSError, ValueError, KeyError) as exc:
            print(exc, file=sys.stderr)
        finally:
            self.close()

    def write(self):
        try:
            while True:
                with self.cv:
                    self.cv.wait_for(lambda: self.closed or self.control or self.latest)
                    if self.closed:
                        break
                    if self.control:
                        meta, data = self.control.popleft()
                    else:
                        _, (meta, data) = self.latest.popitem(last=False)
                encoded = json.dumps(meta).encode()
                self.writer.write(HEADER.pack(len(encoded), len(data)))
                self.writer.write(encoded)
                self.writer.write(data)
                self.writer.flush()
        except OSError as exc:
            print(exc, file=sys.stderr)
        finally:
            self.close()

    def take(self):
        with self.cv:
            entries = list(self.inbox)
            self.inbox.clear()
            return entries

    def stop(self, engaged):
        request_id = str(uuid.uuid4())
        self.put({'kind': 'stop', 'id': request_id, 'engaged': engaged})
        with self.cv:
            self.cv.wait_for(lambda: self.closed or request_id in self.results, 2.5)
            return self.results.pop(request_id, None)


class Relay(Node):
    def __init__(self, wire, remote, channel):
        super().__init__(('rmul_rviz_ssh_robot_' if remote else 'rmul_rviz_ssh_windows_')+channel)
        self.wire, self.remote = wire, remote
        self.pubs, self.last, self.statics = {}, {}, {}
        control = channel == 'control'
        topics = {topic: spec for topic, spec in TOPICS.items()
                  if (topic == '/rmul_demo/emergency_stop_state') == control}
        if remote:
            for topic, (cls, kind, interval) in topics.items():
                self.create_subscription(cls, topic, self.forward(topic, interval), qos(kind))
            if control:
                self.goals = self.create_publisher(PoseStamped, GOAL, 10)
                self.client = self.create_client(SetBool, STOP)
        else:
            for topic, (cls, kind, _) in topics.items():
                self.pubs[topic] = self.create_publisher(cls, topic, qos(kind))
            if control:
                self.create_subscription(PoseStamped, GOAL, self.forward(GOAL, 0.), 10)
                self.create_service(SetBool, STOP, self.stop_local)
        self.create_timer(.01, self.process)

    def forward(self, topic, interval):
        def callback(msg):
            now = time.monotonic()
            if now - self.last.get(topic, -100.) < interval:
                return
            self.last[topic] = now
            if topic == '/tf_static':
                for tf in msg.transforms:
                    self.statics[tf.child_frame_id] = tf
                msg = TFMessage(transforms=list(self.statics.values()))
            key = None if topic == GOAL else topic
            self.wire.put({'kind': 'topic', 'name': topic}, serialize_message(msg), key)
        return callback

    def stop_local(self, request, response):
        result = self.wire.stop(request.data)
        response.success = bool(result and result['success'])
        response.message = result['message'] if result else 'Orin STOP service did not acknowledge'
        return response

    def stop_remote(self, meta):
        reply = {'kind': 'result', 'id': meta['id']}
        if not self.client.service_is_ready():
            self.wire.put(dict(reply, success=False, message='Orin STOP service unavailable'))
            return
        future = self.client.call_async(SetBool.Request(data=bool(meta['engaged'])))

        def complete(done):
            try:
                result = done.result()
                self.wire.put(dict(reply, success=result.success, message=result.message))
            except Exception as exc:
                self.wire.put(dict(reply, success=False, message=str(exc)))

        future.add_done_callback(complete)

    def process(self):
        for meta, data in self.wire.take():
            if self.remote and meta['kind'] == 'stop':
                self.stop_remote(meta)
            elif meta['kind'] == 'topic':
                topic = meta['name']
                if self.remote and topic == GOAL:
                    goal = deserialize_message(data, PoseStamped)
                    goal.header.stamp = self.get_clock().now().to_msg()
                    self.goals.publish(goal)
                elif not self.remote and topic in self.pubs:
                    self.pubs[topic].publish(deserialize_message(data, TOPICS[topic][0]))


def run_session(wire, remote, channel):
    node = Relay(wire, remote, channel)
    try:
        while rclpy.ok() and not wire.closed:
            rclpy.spin_once(node, timeout_sec=.1)
        if remote and channel == 'control' and rclpy.ok() and wire.closed:
            if node.client.wait_for_service(timeout_sec=.5):
                future = node.client.call_async(SetBool.Request(data=True))
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
                if future.done():
                    print('Control link closed; robot software stop requested', file=sys.stderr)
    finally:
        node.destroy_node()
        wire.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--remote', action='store_true')
    parser.add_argument('--channel', choices=('telemetry','control'), required=True)
    parser.add_argument('--host', default='venom@192.168.31.11')
    parser.add_argument('--domain', type=int, default=0)
    parser.add_argument('--remote-script', default='~/rmul-single-mid-20261218/demo-1mps-operator-stop/rmul-rviz-link.py')
    args = parser.parse_args()
    rclpy.init()
    try:
        if args.remote:
            run_session(Wire(sys.stdin.buffer, sys.stdout.buffer), True, args.channel)
        else:
            path = args.remote_script
            path = '"$HOME"/' + shlex.quote(path[2:]) if path.startswith('~/') else shlex.quote(path)
            command = (f'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID={args.domain} '
                       f'ROS_LOCALHOST_ONLY=1 && exec python3 -u {path} --remote --channel {args.channel}')
            while rclpy.ok():
                child = subprocess.Popen(
                    ['/mnt/c/Windows/System32/OpenSSH/ssh.exe', '-T', '-o', 'BatchMode=yes',
                     '-o', 'ConnectTimeout=5', '-o', 'ServerAliveInterval=3',
                     '-o', 'ServerAliveCountMax=2', args.host, command],
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE)
                try:
                    run_session(Wire(child.stdout, child.stdin), False, args.channel)
                finally:
                    if child.poll() is None:
                        child.terminate()
                    try:
                        child.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait()
                if rclpy.ok():
                    print(f'{args.channel} SSH disconnected; reconnecting', file=sys.stderr, flush=True)
                    time.sleep(1.)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
