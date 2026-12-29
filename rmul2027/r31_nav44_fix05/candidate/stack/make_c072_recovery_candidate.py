#!/usr/bin/env python3
"""Build a separate recovery-enabled candidate; never edits nav2.generated.yaml."""
from pathlib import Path
import sys, yaml
root=Path(__file__).resolve().parent
src=Path(sys.argv[1]); out=Path(sys.argv[2]); xml=Path(sys.argv[3])
params=yaml.safe_load(src.read_text())
if '--stationary-braking-bound' in sys.argv[4:]:
    params['controller_server']['ros__parameters']['FollowPath']['enable_stationary_braking_bound']=True
bt=params['bt_navigator']['ros__parameters']
bt['default_nav_to_pose_bt_xml']=str(xml)
need=['nav2_recovery_node_bt_node','nav2_clear_costmap_service_bt_node',
      'nav2_round_robin_node_bt_node','nav2_back_up_action_bt_node',
      'nav2_goal_updated_condition_bt_node','nav2_wait_action_bt_node']
for name in need:
    if name not in bt['plugin_lib_names']: bt['plugin_lib_names'].append(name)
params['behavior_server']={'ros__parameters':{
    'use_sim_time':False,
    'local_costmap_topic':'local_costmap/costmap_raw',
    'global_costmap_topic':'global_costmap/costmap_raw',
    'local_footprint_topic':'local_costmap/published_footprint',
    'global_footprint_topic':'global_costmap/published_footprint',
    'cycle_frequency':10.0,
    'behavior_plugins':['spin','backup','drive_on_heading','wait'],
    'spin':{'plugin':'nav2_behaviors/Spin'},
    # GitHub default uses pb_nav2_behaviors/BackUpFreeSpace; that optional
    # package is not installed on Orin, so this trial uses the built-in
    # collision-checked Nav2 BackUp action called by the same default BT.
    'backup':{'plugin':'nav2_behaviors/BackUp'},
    'drive_on_heading':{'plugin':'nav2_behaviors/DriveOnHeading'},
    'wait':{'plugin':'nav2_behaviors/Wait'},
    'local_frame':'odom','global_frame':'odom','robot_base_frame':'base_link',
    'transform_tolerance':0.1,'simulate_ahead_time':2.0,
    'max_rotational_vel':1.0,'min_rotational_vel':0.4,'rotational_acc_lim':3.2,
    'backup_dist':.10,'backup_speed':.10,
}}
out.write_text(yaml.safe_dump(params,sort_keys=False,allow_unicode=True))
print(out)
