"""Local-only DDS integration test. No hardware topics or bridge."""
import os
import time

if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.environ.get("ROS_DOMAIN_ID") != "187":
    raise SystemExit("requires ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187")

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from slalom_ros import Slalom, Bool, Twist, Odometry


def test(failure):
    # Remap all endpoints separately from the production namespace.
    topics = ("cmd_vel", "odom", "permit", "start", "stop")
    args = ["--ros-args", "-p", "installation_verified:=true", "-p", "mode:=C"]
    for name in topics:
        args.extend(["-r", f"/slalom/{name}:=/test_{failure}/{name}"])
    rclpy.init(args=args)
    node = Slalom()
    rig = Node("offline_rig")
    executor = SingleThreadedExecutor()
    executor.add_node(rig)
    executor.add_node(node)
    guard = rig.create_publisher(Bool, "/slalom/permit", 1)
    odom = rig.create_publisher(Odometry, "/slalom/odom", 1)
    out = []
    rig.create_subscription(Twist, "/slalom/cmd_vel", out.append, 1)
    start = rig.create_client(Trigger, "/slalom/start")
    stop = rig.create_client(Trigger, "/slalom/stop")
    fault = False

    def feed():
        if not fault or failure != "guard":
            guard.publish(Bool(data=True))
        if not fault or failure != "odom":
            obs = Odometry()
            obs.header.frame_id = "odom"
            obs.child_frame_id = "base_link"
            obs.header.stamp = rig.get_clock().now().to_msg()
            obs.pose.pose.orientation.w = 1.
            odom.publish(obs)

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.005)

    def call(client):
        future = client.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=1.)
        return future.result().success

    assert start.wait_for_service(timeout_sec=2.)
    assert not call(start)
    rig.create_timer(.02, feed)
    spin(1.5)
    assert call(start)
    spin(.15)
    assert any(m.linear.x > 0 and m.angular.z > 0 for m in out)
    fault = True
    if failure == "manual":
        assert call(stop)
    spin(.3)
    assert node.state.startswith("STOP"), node.state
    fault = False
    spin(1.2)
    assert not call(start)
    assert all(m == Twist() for m in out[-10:])
    print(failure, "PASS", node.state)
    executor.shutdown()
    node.destroy_node()
    rig.destroy_node()
    rclpy.shutdown()


for scenario in ("guard", "odom", "manual"):
    test(scenario)
