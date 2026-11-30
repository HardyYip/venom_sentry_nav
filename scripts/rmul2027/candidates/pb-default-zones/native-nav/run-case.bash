#!/bin/bash
set -eo pipefail
name=$1; out=/trial/$2/$name
mkdir -p "$out"
cp "/trial/fixtures/$name/"{world.sdf,case.json} /trial/nav.yaml /trial/zones.json "$out"
cd "$out"
python3 /trial/prepare_inputs.py
entry=/trial/control_zone.py
if [[ -f /tmp/profile/candidate_nav.py ]]; then entry=/trial/branch_decision.py; fi
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    # Gazebo can linger during GPU teardown. Bound shutdown inside this case's PID namespace.
    for ((attempt=0; attempt<40; attempt++)); do
        [[ -z $(jobs -pr) ]] && break
        sleep .1
    done
    for pid in $(jobs -pr); do kill -KILL "$pid" 2>/dev/null || true; done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
start() { local log=$1; shift; "$@" > "$log" 2>&1 & pids+=("$!"); }
start gazebo.log ign gazebo -s -r --headless-rendering "$out/world.sdf"
start bridge.log /opt/ros/humble/lib/ros_gz_bridge/parameter_bridge \
 '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock' \
 '/cart/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry' \
 '/cart/cmd@geometry_msgs/msg/Twist]ignition.msgs.Twist' \
 '/world/navigation/model/cart/link/body/sensor/contacts/contact@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts' \
 '/odin/scan/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked' \
 '/mid/scan/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked'
start referee.log python3 -u /trial/referee_fixture.py "$out"
start planner.log /opt/ros/humble/lib/nav2_planner/planner_server --ros-args --params-file "$out/nav.yaml"
start controller.log /opt/ros/humble/lib/nav2_controller/controller_server --ros-args --params-file "$out/nav.yaml" -r cmd_vel:=nav_cmd
start smoother.log /baseline/planner-install/nav2_velocity_smoother/lib/nav2_velocity_smoother/velocity_smoother --ros-args --params-file "$out/nav.yaml" -r "cmd_vel:=${PB_SMOOTHER_INPUT:-nav_cmd}" -r cmd_vel_smoothed:=/cart/cmd
start bt.log /opt/ros/humble/lib/nav2_bt_navigator/bt_navigator --ros-args --params-file "$out/nav.yaml"
start behaviors.log /opt/ros/humble/lib/nav2_behaviors/behavior_server --ros-args --params-file "$out/nav.yaml" -r cmd_vel:=nav_cmd
start lifecycle.log /opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -p autostart:=true -p 'node_names:=[planner_server, controller_server, velocity_smoother, behavior_server, bt_navigator]' -p use_sim_time:=true
timeout -k 5 180 python3 -u "$entry" "$out" > "$out/evaluate.log" 2>&1
