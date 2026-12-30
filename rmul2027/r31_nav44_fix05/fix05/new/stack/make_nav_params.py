#!/usr/bin/env python3
"""Generate the map-free real-demo parameters from the fixed-obstacle default controller."""
import argparse
from pathlib import Path
import yaml

HERE = Path(__file__).resolve().parent
p = argparse.ArgumentParser()
p.add_argument('--predict',action='store_true')
p.add_argument('--mount', type=Path, default=HERE/'mount.yaml')
p.add_argument('--evidence',action='store_true')
p.add_argument('--evidence-miss',type=float,default=.45)
p.add_argument('--evidence-hold',type=float,default=.35)
p.add_argument('--keepout',action='store_true',help='enable a separately surveyed and published odom mask')
p.add_argument('output', type=Path)
args = p.parse_args()
cfg = yaml.safe_load(args.mount.read_text())
radius = float(cfg['robot_radius_m'])
max_height = float(cfg.get('obstacle_max_height_m', 2.))
limits = yaml.safe_load((HERE/'limits.yaml').read_text())
cap = float(limits['max_speed_mps'])
accel = float(limits['max_accel_mps2'])
if not (0 < cap <= 2.0 and 0 < accel <= 1.75):
    raise ValueError('invalid demo velocity bounds')
base = yaml.safe_load((HERE/'controller-source.yaml').read_text())
follow = base['controller_server']['ros__parameters']['FollowPath'].copy()
# Reuse the tested default controller and scoring configuration.
# Only the physical robot's speed and acceleration bounds are overridden.
follow.update(
    max_speed_xy=cap, max_vel_x=cap, max_vel_y=cap,
    min_vel_x=-cap, min_vel_y=-cap,
    max_accel_xy=accel, acc_lim_x=accel, acc_lim_y=accel,
    decel_lim_x=-accel, decel_lim_y=-accel)
params = {
    'controller_server': {'ros__parameters': {
        'use_sim_time': False, 'odom_topic': '/rmul_demo/odometry', 'controller_frequency': base['controller_server']['ros__parameters']['controller_frequency'],
        'min_x_velocity_threshold': .001, 'min_y_velocity_threshold': .001,
        'min_theta_velocity_threshold': .001, 'failure_tolerance': .3,
        'progress_checker_plugin': 'progress_checker', 'goal_checker_plugins': ['general_goal_checker'],
        'controller_plugins': ['FollowPath'],
        'progress_checker': {'plugin': 'nav2_controller::SimpleProgressChecker',
                             'required_movement_radius': .15, 'movement_time_allowance': 8.},
        'general_goal_checker': {'plugin': 'nav2_controller::SimpleGoalChecker',
                                 'xy_goal_tolerance': .10, 'yaw_goal_tolerance': 6.28, 'stateful': True},
        'FollowPath': follow}},
    'planner_server': {'ros__parameters': {
        'use_sim_time': False, 'expected_planner_frequency': 2.,
        'planner_plugins': ['GridBased'],
        'GridBased': {'plugin': 'nav2_navfn_planner/NavfnPlanner', 'tolerance': .10,
                      'use_astar': False, 'allow_unknown': False}}},
    'velocity_smoother': {'ros__parameters': {
        'use_sim_time': False, 'smoothing_frequency': 20.,
        'feedback': 'OPEN_LOOP', 'scale_velocities': True,
        'max_velocity': [cap,cap,0.], 'min_velocity': [-cap,-cap,0.],
        'max_accel': [accel,accel,1.], 'max_decel': [-accel,-accel,-1.],
        'max_speed_xy': cap, 'max_accel_xy': accel,
        'odom_topic': '/rmul_demo/odometry', 'odom_duration': .1,
        'deadband_velocity': [0.,0.,0.], 'velocity_timeout': .25}},
    'bt_navigator': {'ros__parameters': {
        'use_sim_time': False, 'global_frame': 'odom', 'robot_base_frame': 'base_link',
        'odom_topic': '/rmul_demo/odometry', 'bt_loop_duration': 10,
        'default_server_timeout': 20, 'wait_for_service_timeout': 1000,
        'default_nav_to_pose_bt_xml': str(HERE/'navigate_demo.xml'),
        'default_nav_through_poses_bt_xml': str(HERE/'navigate_through_demo.xml'),
        'plugin_lib_names': ['nav2_compute_path_to_pose_action_bt_node',
                             'nav2_follow_path_action_bt_node',
                             'nav2_compute_path_through_poses_action_bt_node',
                             'nav2_rate_controller_bt_node',
                             'nav2_pipeline_sequence_bt_node']}},
}
if args.predict:
    if not args.evidence:
        p.error('single MID prediction requires evidence')
    # Bound lattice cost for the single-lidar low/medium-speed configuration.
    # Preserve trajectory resolution and all collision / braking critics.
    if cap <= 1.0:
        params['controller_server']['ros__parameters']['controller_frequency'] = 10.
        follow.update(vx_samples=15,vy_samples=15,continuous_progress=True)
    grid=params['planner_server']['ros__parameters']['GridBased']
    grid.update(plugin='rmul_c072_planner/ReserveNavfn',single_mid_odom=True,
                allow_inflation_escape=True,moving_route_prediction_seconds=3.)
    for critic,weight in [('PredictedObstacle',160.),('SweptClearance',160.)]:
        key='rmul_c072_planner::'+critic
        if key not in follow['critics']:follow['critics'].insert(2,key)
        follow[key+'.scale']=weight
for side, width in [('local', 6), ('global', 12)]:
    name = side + '_costmap'
    update_hz = 5. if side == 'local' else 3.
    publish_hz = 4. if side == 'local' else 2.
    params[name] = {name: {'ros__parameters': {
        'use_sim_time': False, 'global_frame': 'odom', 'robot_base_frame': 'base_link',
        'rolling_window': True, 'width': width, 'height': width, 'resolution': .05,
        'update_frequency': update_hz, 'publish_frequency': publish_hz, 'transform_tolerance': .25,
        'robot_radius': radius, 'footprint_padding': 0.0, 'track_unknown_space': False,
        'always_send_full_costmap': True, 'plugins': ['obstacle_layer', 'inflation_layer'],
        'obstacle_layer': {
            'plugin': 'nav2_costmap_2d::VoxelLayer', 'enabled': True,
            'origin_z': -.10, 'z_resolution': .0625, 'z_voxels': 16,
            'mark_threshold': 0, 'unknown_threshold': 15, 'publish_voxel_map': False,
            'observation_sources': 'mid clearing_mid near_mid', 'footprint_clearing_enabled': False,
            # The adapter already applies the 0.2--5 m range and self filter
            # at the real sensor. Odom-frame marking must not reapply that
            # sensor range relative to the origin of the whole odometry frame.
            'mid': {'topic': '/rmul_demo/obstacles', 'sensor_frame': 'odom',
                    'data_type': 'PointCloud2', 'marking': True, 'clearing': False,
                    'expected_update_rate': .35, 'observation_persistence': 0.,
                    'obstacle_max_range': 100., 'obstacle_min_range': 0.,
                    'raytrace_max_range': 5., 'raytrace_min_range': .1,
                    'min_obstacle_height': .06, 'max_obstacle_height': max_height},
            'near_mid': {'topic': '/rmul_demo/near_obstacles', 'sensor_frame': 'odom',
                         'data_type': 'PointCloud2', 'marking': True, 'clearing': False,
                         'expected_update_rate': 0., 'observation_persistence': .35,
                         'obstacle_max_range': 100., 'obstacle_min_range': 0.,
                         'min_obstacle_height': .06, 'max_obstacle_height': max_height},
            'clearing_mid': {'topic': '/rmul_demo/clearing_points', 'sensor_frame': 'mid_lidar_origin',
                             'data_type': 'PointCloud2', 'marking': False, 'clearing': True,
                             'expected_update_rate': .35, 'observation_persistence': 0.,
                             'obstacle_max_range': 5., 'obstacle_min_range': .1,
                             'raytrace_max_range': 5., 'raytrace_min_range': .1,
                             'min_obstacle_height': -.10, 'max_obstacle_height': max_height}},
        'inflation_layer': {'plugin': 'nav2_costmap_2d::InflationLayer',
                            'inflation_radius': .38, 'cost_scaling_factor': 5.0}}}}
for side in ('local','global'):
    name=side+'_costmap'
    cost=params[name][name]['ros__parameters']
    if args.evidence:
        if not 0 < args.evidence_miss <= 1.0 or not 0 <= args.evidence_hold <= .5:
            raise ValueError('invalid clearing evidence weight')
        cost['obstacle_layer']={
            'plugin':'rmul_evidence_costmap::EvidenceLayer','enabled':True,
            'topic':'/rmul_demo/ray_evidence','z_resolution':.0625,
            'min_obstacle_height':.06,'max_obstacle_height':max_height,
            'raytrace_min_range':.10,'raytrace_max_range':5.0,
            'endpoint_margin':.20,'hit':.85,'miss':args.evidence_miss,
            'entry_threshold':1.0,'exit_threshold':.3,'score_clip':2.0,
            'maturity_hits':5,'immature_decay':.2,'recent_hit_hold':args.evidence_hold,
            'stale_hold_s':8.0,'stale_decay':.6,'sensor_timeout':.50,
            'current_mark_persistence':.35,'body_history_radius':min(.30,radius)}
    if args.keepout:
        # Keepout cost filters run after the ordinary obstacle inflation.
        # Inflate their physical boundary as well for the circular footprint.
        cost['filters']=['keepout_filter','keepout_inflation']
        cost['keepout_filter']={'plugin':'nav2_costmap_2d::KeepoutFilter','enabled':True,
            'filter_info_topic':'/rmul_demo/keepout_info'}
        cost['keepout_inflation']=dict(cost['inflation_layer'])
args.output.write_text(yaml.safe_dump(params, sort_keys=False))

