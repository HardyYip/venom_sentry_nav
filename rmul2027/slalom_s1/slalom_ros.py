"""ROS 2 Humble entry point. Isolated output, external guard required."""
import cmath
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from slalom import Course, Settings, Tracker


class Slalom(Node):
    def __init__(self):
        super().__init__("rmul_slalom")
        params = {k: self.declare_parameter(k, v).value
                  for k, v in vars(Settings()).items()}
        self.course = Course(Settings(**params))
        self.verified = self.declare_parameter("installation_verified", False).value
        self.pub = self.create_publisher(Twist, "/slalom/cmd_vel", 1)
        self.odom_sub = self.create_subscription(Odometry, "/slalom/odom", self.observe, qos_profile_sensor_data)
        self.permit_sub = self.create_subscription(Bool, "/slalom/permit", self.permit, 1)
        self.create_service(Trigger, "/slalom/start", self.start)
        self.create_service(Trigger, "/slalom/stop", self.stop)
        self.state = "LOCKED"
        self.obs = None
        self.stamp = 0
        self.permitted = self.received = self.still = -math.inf
        self.last_tick = time.monotonic()
        self.create_timer(.02, self.step)
        self.get_logger().info("LOCKED, mode " + self.course.cfg.mode)

    def latch(self, reason):
        self.state = reason
        self.pub.publish(Twist())
        self.get_logger().info(reason)

    def permit(self, msg):
        self.permitted = time.monotonic() if msg.data else -math.inf
        if not msg.data and self.state == "RUNNING":
            self.latch("STOP: permit revoked")

    def observe(self, msg):
        now = time.monotonic()
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v = msg.twist.twist
        valid = (msg.header.frame_id == "odom" and msg.child_frame_id == "base_link"
                 and stamp > self.stamp and 0 <= self.get_clock().now().nanoseconds-stamp < 100_000_000
                 and all(map(math.isfinite, (p.x, p.y, q.w, q.x, q.y, q.z,
                                              v.linear.x, v.linear.y, v.angular.z)))
                 and abs(math.hypot(q.x, q.y, q.z, q.w)-1) < .01)
        if not valid:
            self.obs = None
            self.still = -math.inf
            if self.state == "RUNNING":
                self.latch("STOP: invalid odometry")
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        speed = math.hypot(v.linear.x, v.linear.y)
        if self.obs is None or now-self.received > .1 or speed >= .01 or abs(v.angular.z) >= .02:
            self.still = now
        self.obs = (complex(p.x, p.y), yaw, speed, v.angular.z)
        self.received, self.stamp = now, stamp

    def healthy(self, now):
        return (self.verified and self.obs is not None and now-self.received < .1
                and 0 <= self.get_clock().now().nanoseconds-self.stamp < 100_000_000
                and now-self.permitted < .15
                and self.count_publishers(self.permit_sub.topic_name) == 1
                and self.count_publishers(self.odom_sub.topic_name) == 1
                and self.count_publishers(self.pub.topic_name) == 1
                and self.pub.get_subscription_count() > 0)

    def start(self, request, response):
        now = time.monotonic()
        if self.state != "LOCKED" or not self.healthy(now) or now-self.still < 1.:
            response.message = "Require verified setup, steady odometry, guard and exclusive output"
            return response
        self.origin, self.heading = self.obs[:2]
        self.ctrl = Tracker(self.course)
        self.last_tick = now
        self.state = "RUNNING"
        response.success = True
        response.message = self.state
        return response

    def stop(self, request, response):
        self.latch("STOP: operator")
        response.success = True
        response.message = self.state
        return response

    def step(self):
        if self.state != "RUNNING":
            self.pub.publish(Twist())
            return
        now = time.monotonic()
        if not self.healthy(now):
            self.latch("STOP: guard, odometry or output unavailable")
            return
        p, yaw, speed, gyro = self.obs
        passed = self.ctrl.passed
        try:
            body, angular = self.ctrl.tick((p-self.origin)*cmath.exp(-1j*self.heading),
                                           yaw-self.heading, speed, gyro, now-self.last_tick)
        except ValueError as exc:
            self.latch("STOP: " + str(exc))
            return
        self.last_tick = now
        if self.ctrl.passed != passed:
            self.get_logger().info(f"passed {self.ctrl.passed}/4 at {self.ctrl.elapsed:.2f}s")
        if self.ctrl.done:
            self.latch(f"DONE: settled at {self.ctrl.elapsed:.2f}s")
            return
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = body.real, body.imag, angular
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Slalom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
