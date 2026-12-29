"""Trial launch only: C072 navigation plus Nav2 default recovery machinery."""
from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    params=LaunchConfiguration('params')
    return LaunchDescription([
        DeclareLaunchArgument('params'),
        DeclareLaunchArgument('autostart',default_value='true'),
        DeclareLaunchArgument('evidence_source', default_value='near_obstacle_source.py'),
        ExecuteProcess(cmd=[sys.executable,PathJoinSubstitution([str(Path(__file__).resolve().parent),LaunchConfiguration('evidence_source')])],output='screen'),
        Node(package='nav2_planner',executable='planner_server',name='planner_server',output='screen',parameters=[params]),
        Node(package='nav2_controller',executable='controller_server',name='controller_server',output='screen',parameters=[params],remappings=[('cmd_vel','/rmul_demo/cmd_vel_raw')]),
        Node(package='nav2_behaviors',executable='behavior_server',name='behavior_server',output='screen',parameters=[params],remappings=[('cmd_vel','/rmul_demo/cmd_vel_raw')]),
        Node(package='nav2_velocity_smoother',executable='velocity_smoother',name='velocity_smoother',output='screen',parameters=[params],remappings=[('cmd_vel','/rmul_demo/cmd_vel_raw'),('cmd_vel_smoothed','/rmul_demo/cmd_vel_nav')]),
        Node(package='nav2_bt_navigator',executable='bt_navigator',name='bt_navigator',output='screen',parameters=[params]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_navigation',output='screen',parameters=[{'autostart':ParameterValue(LaunchConfiguration('autostart'),value_type=bool),'node_names':['planner_server','controller_server','behavior_server','velocity_smoother','bt_navigator']}]),
    ])
