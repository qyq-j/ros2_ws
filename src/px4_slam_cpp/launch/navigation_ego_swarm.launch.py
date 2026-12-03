from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    px4_namespace = LaunchConfiguration('px4_namespace')
    mission_file = LaunchConfiguration('mission_file')
    map_save_path = LaunchConfiguration('map_save_path')
    map_size_x = LaunchConfiguration('ego_map_size_x')
    map_size_y = LaunchConfiguration('ego_map_size_y')
    map_size_z = LaunchConfiguration('ego_map_size_z')
    planning_horizon = LaunchConfiguration('ego_planning_horizon')
    max_vel = LaunchConfiguration('ego_max_vel')
    max_acc = LaunchConfiguration('ego_max_acc')
    resolution = LaunchConfiguration('ego_resolution')
    inflation = LaunchConfiguration('ego_inflation')
    local_update_xy = LaunchConfiguration('ego_local_update_range_xy')
    local_update_z = LaunchConfiguration('ego_local_update_range_z')
    rolling_threshold = LaunchConfiguration('ego_rolling_recenter_threshold')
    rolling_threshold_z = LaunchConfiguration('ego_rolling_recenter_threshold_z')
    local_target_margin_xy = LaunchConfiguration('ego_local_target_map_margin_xy')
    local_target_margin_z = LaunchConfiguration('ego_local_target_map_margin_z')

    mission_arrival_xy = LaunchConfiguration('mission_arrival_radius_xy')
    mission_arrival_z = LaunchConfiguration('mission_arrival_radius_z')
    mission_drift_xy = LaunchConfiguration('mission_drift_radius_xy')
    mission_drift_z = LaunchConfiguration('mission_drift_radius_z')
    mission_arrival_speed = LaunchConfiguration('mission_arrival_speed_max')
    mission_relaxed_speed = LaunchConfiguration('mission_arrival_relaxed_speed_max')
    mission_confirm_sec = LaunchConfiguration('mission_arrival_confirm_sec')
    mission_settle_timeout = LaunchConfiguration('mission_arrival_settle_timeout_sec')
    mission_hover_sec = LaunchConfiguration('mission_hover_duration_sec')
    mission_position_timeout = LaunchConfiguration('mission_position_timeout_sec')

    default_mission_file = PathJoinSubstitution([
        FindPackageShare('px4_slam_cpp'), 'mission_file', 'mission.json'])
    default_map_save_path = PathJoinSubstitution([
        EnvironmentVariable('HOME', default_value='/tmp'), 'maps', 'global_map.pcd'])

    common_px4 = {'use_sim_time': use_sim_time, 'px4_namespace': px4_namespace}

    ego_params = {
        'use_sim_time': use_sim_time,
        'fsm/flight_type': 1,                 # MANUAL_TARGET, goal comes from /goal_pose
        'fsm/thresh_replan_time': 0.50,
        'fsm/thresh_no_replan_meter': 1.5,
        'fsm/planning_horizon': planning_horizon,
        'fsm/planning_horizen_time': 4.0,
        # Keep local trajectory terminals inside the CURRENT rolling map.
        'fsm/local_target_map_margin_xy': local_target_margin_xy,
        'fsm/local_target_map_margin_z': local_target_margin_z,
        'fsm/emergency_time': 0.8,
        'fsm/realworld_experiment': False,
        'fsm/fail_safe': True,
        'fsm/waypoint_num': 0,
        'fsm/lateral_guide_enabled': ParameterValue(LaunchConfiguration('ego_lateral_guide'), value_type=bool),
        'fsm/lateral_guide_radius': LaunchConfiguration('ego_guide_radius'),
        'fsm/lateral_guide_resolution': LaunchConfiguration('ego_guide_resolution'),
        'fsm/lateral_guide_budget_ms': LaunchConfiguration('ego_guide_budget_ms'),
        'fsm/lateral_guide_max_climb': LaunchConfiguration('ego_guide_max_climb'),
        'fsm/lateral_guide_vertical_weight': LaunchConfiguration('ego_guide_vertical_weight'),
        'fsm/detour_execution_horizon': LaunchConfiguration('ego_detour_execution_horizon'),
        'fsm/max_planning_trials': 2,


        # Grid map. The input cloud has already been transformed to canonical ego_map ENU by ego_cloud_bridge.
        'grid_map/resolution': resolution,
        'grid_map/map_size_x': map_size_x,
        'grid_map/map_size_y': map_size_y,
        'grid_map/map_size_z': map_size_z,
        'grid_map/local_update_range_x': local_update_xy,
        'grid_map/local_update_range_y': local_update_xy,
        'grid_map/local_update_range_z': local_update_z,
        'grid_map/rolling_map_enabled': True,
        'grid_map/rolling_preserve_obstacles': False,
        'grid_map/rolling_recenter_threshold_xy': rolling_threshold,
        'grid_map/rolling_recenter_threshold_z': rolling_threshold_z,
        'grid_map/cloud_clear_before_insert': True,
        # A fresh zero-point cloud means the sensors are alive but no obstacle return exists.
        # Keep rolling/replanning instead of freezing the map in open/high-altitude flight.
        'grid_map/accept_empty_cloud_heartbeat': True,
        'grid_map/obstacles_inflation': inflation,
        'grid_map/local_map_margin': 8,
        'grid_map/ground_height': -2.0,
        'grid_map/use_depth_filter': False,
        'grid_map/depth_filter_tolerance': 0.15,
        'grid_map/depth_filter_maxdist': 30.0,
        'grid_map/depth_filter_mindist': 0.20,
        'grid_map/depth_filter_margin': 2,
        'grid_map/k_depth_scaling_factor': 1000.0,
        'grid_map/skip_pixel': 2,
        'grid_map/p_hit': 0.70,
        'grid_map/p_miss': 0.35,
        'grid_map/p_min': 0.12,
        'grid_map/p_max': 0.97,
        'grid_map/p_occ': 0.80,
        'grid_map/min_ray_length': 0.20,
        'grid_map/max_ray_length': 35.0,
        # Disable the synthetic ceiling by default. It previously produced a fake occupied
        # horizontal plane at the top of a small map (e.g. 15 m Z window).
        'grid_map/virtual_ceil_height': -1.0,
        'grid_map/visualization_truncate_height': 1000.0,
        'grid_map/show_occ_time': False,
        'grid_map/pose_type': 2,
        'grid_map/frame_id': 'ego_map',
        'grid_map/odom_depth_timeout': 1.0,

        'manager/max_vel': max_vel,
        'manager/max_acc': max_acc,
        'manager/max_jerk': 4.0,
        'manager/control_points_distance': 0.50,
        'manager/feasibility_tolerance': 0.05,
        'manager/planning_horizon': planning_horizon,
        'manager/use_distinctive_trajs': True,
        'manager/drone_id': 0,

        'optimization/lambda_smooth': 1.0,
        'optimization/lambda_collision': 1.0,
        'optimization/lambda_feasibility': 0.15,
        'optimization/lambda_fitness': 1.0,
        'optimization/dist0': 1.00,
        'optimization/swarm_clearance': 0.8,
        'optimization/max_vel': max_vel,
        'optimization/max_acc': max_acc,

        'bspline/limit_vel': max_vel,
        'bspline/limit_acc': max_acc,
        'bspline/limit_ratio': 1.1,

        'prediction/obj_num': 0,
        'prediction/lambda': 1.0,
        'prediction/predict_rate': 1.0,
    }

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('px4_namespace', default_value=''),
        DeclareLaunchArgument('mission_file', default_value=default_mission_file),
        DeclareLaunchArgument('map_save_path', default_value=default_map_save_path),
        DeclareLaunchArgument('ego_map_size_x', default_value='170.0'),
        DeclareLaunchArgument('ego_map_size_y', default_value='170.0'),
        DeclareLaunchArgument('ego_map_size_z', default_value='30.0'),
        DeclareLaunchArgument('ego_planning_horizon', default_value='25.0'),
        DeclareLaunchArgument('ego_lateral_guide', default_value='true'),
        DeclareLaunchArgument('ego_guide_radius', default_value='28.0'),
        DeclareLaunchArgument('ego_guide_resolution', default_value='0.5'),
        DeclareLaunchArgument('ego_guide_budget_ms', default_value='50.0'),
        DeclareLaunchArgument('ego_guide_max_climb', default_value='6.0'),
        DeclareLaunchArgument('ego_guide_vertical_weight', default_value='1.8'),
        DeclareLaunchArgument('ego_detour_execution_horizon', default_value='8.0'),

        DeclareLaunchArgument('ego_max_vel', default_value='2.5'),
        DeclareLaunchArgument('ego_max_acc', default_value='2.0'),
        DeclareLaunchArgument('ego_resolution', default_value='0.35'),
        DeclareLaunchArgument('ego_inflation', default_value='0.80'),
        DeclareLaunchArgument('ego_local_update_range_xy', default_value='9.0'),
        DeclareLaunchArgument('ego_local_update_range_z', default_value='6.0'),
        DeclareLaunchArgument('ego_rolling_recenter_threshold', default_value='2.0'),
        DeclareLaunchArgument('ego_rolling_recenter_threshold_z', default_value='1.0'),
        DeclareLaunchArgument('ego_local_target_map_margin_xy', default_value='1.0'),
        DeclareLaunchArgument('ego_local_target_map_margin_z', default_value='1.0'),

        # Robust waypoint arrival parameters. The planner remains active during
        # settle/confirm; HOLD is asserted only after the waypoint is confirmed.
        DeclareLaunchArgument('mission_arrival_radius_xy', default_value='0.80'),
        DeclareLaunchArgument('mission_arrival_radius_z', default_value='0.50'),
        DeclareLaunchArgument('mission_drift_radius_xy', default_value='1.20'),
        DeclareLaunchArgument('mission_drift_radius_z', default_value='0.80'),
        DeclareLaunchArgument('mission_arrival_speed_max', default_value='0.60'),
        DeclareLaunchArgument('mission_arrival_relaxed_speed_max', default_value='0.90'),
        DeclareLaunchArgument('mission_arrival_confirm_sec', default_value='0.60'),
        DeclareLaunchArgument('mission_arrival_settle_timeout_sec', default_value='6.0'),
        DeclareLaunchArgument('mission_hover_duration_sec', default_value='3.0'),
        DeclareLaunchArgument('mission_position_timeout_sec', default_value='0.50'),

        LogInfo(msg='=== Stage 2: Mission + EGO-Swarm(single drone_id=0) + PX4 v1.17 ==='),

        Node(
            package='px4_slam_cpp', executable='mission_loader_manager', name='mission_manager', output='screen',
            parameters=[{**common_px4, 'mission_file': mission_file}]),
        Node(
            package='px4_slam_cpp', executable='mission_waypoint_supervisor', name='mission_waypoint_supervisor', output='screen',
            parameters=[{**common_px4,
                'arrival_radius_xy': mission_arrival_xy,
                'arrival_radius_z': mission_arrival_z,
                'drift_radius_xy': mission_drift_xy,
                'drift_radius_z': mission_drift_z,
                'arrival_speed_max': mission_arrival_speed,
                'arrival_relaxed_speed_max': mission_relaxed_speed,
                'arrival_confirm_sec': mission_confirm_sec,
                'arrival_settle_timeout_sec': mission_settle_timeout,
                'hover_duration_sec': mission_hover_sec,
                'position_timeout_sec': mission_position_timeout,
                'update_rate_hz': 20.0}]),

        # Keep the existing global path for mission overview/RViz. EGO does the real local trajectory.
        Node(package='px4_slam_cpp', executable='global_planner_node', name='global_planner', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(package='px4_slam_cpp', executable='global_mapping_improved', name='global_mapping_node', output='screen',
             parameters=[{
                 'use_sim_time': use_sim_time,
                 'input_topic': '/merged_pointcloud', 'output_topic': '/global_map_cloud',
                 'map_frame': 'map', 'base_frame': 'base_link', 'resolution': 0.20,
                 'self_filter_radius': 0.40, 'min_sensor_range': 0.30, 'max_sensor_range': 30.0,
                 'min_hits_to_publish': 1, 'publish_rate_hz': 1.0,
                 'max_global_voxels': 2000000, 'enable_height_filter': False,
                 'min_height': -1000.0, 'max_height': 1000.0, 'save_path': map_save_path}]),

        # EGO uses canonical ENU (East, North, Up), while the legacy RViz TF tree uses
        # map=(North,-East,Up). Keep legacy interfaces untouched and add a dedicated EGO frame.
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_map_to_ego_map',
             arguments=['0', '0', '0', '-1.5707963267948966', '0', '0', 'map', 'ego_map'],
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(package='px4_slam_ego_bridge', executable='ego_odom_bridge', name='ego_odom_bridge', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'input_topic': '/odom', 'output_topic': '/ego/odom', 'frame_id': 'ego_map'}]),

        Node(package='px4_slam_ego_bridge', executable='ego_flight_path_node', name='ego_flight_path', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'input_topic': '/ego/odom', 'output_topic': '/ego/flight_path', 'frame_id': 'ego_map'}]),

        # Convert the fused base_link cloud into canonical EGO ENU before EGO GridMap.
        Node(package='px4_slam_ego_bridge', executable='ego_cloud_bridge', name='ego_cloud_bridge', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'input_topic': '/merged_pointcloud', 'output_topic': '/ego/cloud_map',
                          'target_frame': 'ego_map', 'voxel_leaf': 0.15,
                          'exact_tf_timeout_sec': 0.03, 'allow_latest_tf_fallback': True}]),

        # Publish mission active waypoint to EGO only after takeoff is complete.
        Node(package='px4_slam_ego_bridge', executable='ego_goal_bridge', name='ego_goal_bridge', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'input_goal_topic': '/mission/active_waypoint',
                          'output_goal_topic': '/goal_pose', 'frame_id': 'ego_map'}]),

        Node(
            package='ego_planner', executable='ego_planner_node', name='drone_0_ego_planner_node', output='screen',
            remappings=[
                ('odom_world', '/ego/odom'),
                ('grid_map/odom', '/ego/odom'),
                ('grid_map/cloud', '/ego/cloud_map'),
                ('grid_map/depth', '/ego/unused_depth'),
                ('planning/bspline', '/drone_0_planning/bspline'),
                ('planning/data_display', '/drone_0_planning/data_display'),
                ('planning/broadcast_bspline_from_planner', '/ego/broadcast_bspline'),
                ('planning/broadcast_bspline_to_planner', '/ego/broadcast_bspline'),
                ('goal_point', '/drone_0_plan_vis/goal_point'),
                ('global_list', '/drone_0_plan_vis/global_list'),
                ('init_list', '/drone_0_plan_vis/init_list'),
                ('optimal_list', '/drone_0_plan_vis/optimal_list'),
                ('a_star_list', '/drone_0_plan_vis/a_star_list'),
                ('grid_map/occupancy', '/ego/grid_map/occupancy'),
                ('grid_map/occupancy_inflate', '/ego/grid_map/occupancy_inflate'),
            ],
            parameters=[ego_params]),

        Node(
            package='ego_planner', executable='traj_server', name='drone_0_traj_server', output='screen',
            remappings=[
                ('planning/bspline', '/drone_0_planning/bspline'),
                ('/position_cmd', '/drone_0_planning/pos_cmd'),
            ],
            parameters=[{'use_sim_time': use_sim_time, 'traj_server/time_forward': 0.8}]),

        Node(package='px4_slam_ego_bridge', executable='ego_bspline_path_viz', name='ego_bspline_path_viz', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'input_topic': '/drone_0_planning/bspline',
                          'output_topic': '/local_path_rviz_path',
                          'frame_id': 'ego_map', 'sample_dt': 0.08}]),

        Node(package='px4_slam_ego_bridge', executable='ego_offboard_tracker', name='ego_offboard_tracker', output='screen',
             parameters=[{**common_px4,
                          'position_command_topic': '/drone_0_planning/pos_cmd',
                          'active_waypoint_topic': '/mission/active_waypoint',
                          'hold_at_mission_target': True,
                          'require_planning_cloud': True,
                          'takeoff_height': 2.5, 'ego_timeout_sec': 0.50}]),

        LogInfo(msg='=== EGO-Swarm mission stack launched. Old local_planner_improved is NOT started. ==='),
    ])
