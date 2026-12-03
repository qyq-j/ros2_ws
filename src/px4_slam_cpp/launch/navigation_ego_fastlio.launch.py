from px4_slam_cpp_launch import vehicle_argument, mount_default, camera_default, sensor_default
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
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

    fastlio_auto_align = LaunchConfiguration('fastlio_auto_align')
    fastlio_history_topic = LaunchConfiguration('fastlio_history_topic')
    fastlio_odom_topic = LaunchConfiguration('fastlio_odom_topic')
    fastlio_frame = LaunchConfiguration('fastlio_frame')
    fusion_mode = LaunchConfiguration('ego_map_fusion_mode')
    fusion_roi_xy = LaunchConfiguration('ego_map_fusion_roi_xy')
    fusion_roi_z = LaunchConfiguration('ego_map_fusion_roi_z')
    fusion_history_voxel = LaunchConfiguration('ego_map_history_voxel')
    fusion_live_voxel = LaunchConfiguration('ego_map_live_voxel')
    fusion_output_voxel = LaunchConfiguration('ego_map_output_voxel')
    fusion_history_cache_margin = LaunchConfiguration('ego_map_history_cache_margin')
    fusion_publish_rate = LaunchConfiguration('ego_map_publish_rate')

    # Keep a broad local context for large-obstacle detours. Historical corridor
    # extraction remains optional; observed live points retain the full local ROI.
    corridor_enabled = LaunchConfiguration('ego_corridor_enabled')
    corridor_forward = LaunchConfiguration('ego_corridor_forward_m')
    corridor_backward = LaunchConfiguration('ego_corridor_backward_m')
    corridor_radius_xy = LaunchConfiguration('ego_corridor_radius_xy')
    corridor_radius_z = LaunchConfiguration('ego_corridor_radius_z')
    safety_bubble_xy = LaunchConfiguration('ego_safety_bubble_xy')
    safety_bubble_z = LaunchConfiguration('ego_safety_bubble_z')
    trajectory_sample_spacing = LaunchConfiguration('ego_corridor_sample_spacing')
    trajectory_sample_dt = LaunchConfiguration('ego_corridor_sample_dt')
    corridor_use_goal_fallback = LaunchConfiguration('ego_corridor_use_goal_fallback')
    corridor_goal_change_reset = LaunchConfiguration('ego_corridor_goal_change_reset_m')

    fastlio_align_samples = LaunchConfiguration('fastlio_align_samples')
    fastlio_sync_tolerance = LaunchConfiguration('fastlio_sync_tolerance_sec')
    fastlio_body_x = LaunchConfiguration('fastlio_body_x')
    fastlio_body_y = LaunchConfiguration('fastlio_body_y')
    fastlio_body_z = LaunchConfiguration('fastlio_body_z')
    fastlio_body_roll = LaunchConfiguration('fastlio_body_roll')
    fastlio_body_pitch = LaunchConfiguration('fastlio_body_pitch')
    fastlio_body_yaw = LaunchConfiguration('fastlio_body_yaw')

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
        'fsm/use_global_route': ParameterValue(LaunchConfiguration('use_scene_mission'), value_type=bool),
        'fsm/require_execution_gate': ParameterValue(LaunchConfiguration('use_scene_mission'), value_type=bool),
        'fsm/flight_type': 1,                 # MANUAL_TARGET, goal comes from /goal_pose
        'fsm/thresh_replan_time': LaunchConfiguration('ego_replan_interval'),
        'fsm/replan_lead_time': LaunchConfiguration('ego_replan_lead_time'),
        # Stop replanning only inside the mission supervisor's acceptance region.
        'fsm/thresh_no_replan_meter': 0.30,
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
        'fsm/shortcut_confirmation_s': ParameterValue(LaunchConfiguration('ego_shortcut_confirmation_s'), value_type=float),
        'fsm/shortcut_min_gain': ParameterValue(LaunchConfiguration('ego_shortcut_min_gain'), value_type=float),
        'fsm/shortcut_min_ratio': ParameterValue(LaunchConfiguration('ego_shortcut_min_ratio'), value_type=float),
        'fsm/detour_execution_horizon': LaunchConfiguration('ego_detour_execution_horizon'),
        'fsm/max_planning_trials': 2,


        # Grid map. The fused FAST-LIO-history/live cloud is already in canonical ego_map ENU.
        'grid_map/resolution': resolution,
        'grid_map/cloud_bounds_topic': '/ego/local_map_bounds',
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
        'optimization/corridor_center_weight': ParameterValue(LaunchConfiguration('ego_center_weight'), value_type=float),
        'optimization/corridor_probe_range': ParameterValue(LaunchConfiguration('ego_center_probe_range'), value_type=float),
        'optimization/corridor_preferred_clearance': ParameterValue(LaunchConfiguration('ego_center_clearance'), value_type=float),
        'fsm/corridor_center_weight': ParameterValue(LaunchConfiguration('ego_center_weight'), value_type=float),
        'fsm/corridor_probe_range': ParameterValue(LaunchConfiguration('ego_center_probe_range'), value_type=float),
        'fsm/corridor_preferred_clearance': ParameterValue(LaunchConfiguration('ego_center_clearance'), value_type=float),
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
        vehicle_argument(),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('px4_namespace', default_value=''),
        DeclareLaunchArgument('mission_execution_enabled', default_value='true'),
        DeclareLaunchArgument('use_scene_mission', default_value='false'),
        DeclareLaunchArgument('external_localization', default_value='false'),
        DeclareLaunchArgument('mission_file', default_value=default_mission_file),
        DeclareLaunchArgument('map_save_path', default_value=default_map_save_path),
        DeclareLaunchArgument('ego_map_size_x', default_value='80.0'),
        DeclareLaunchArgument('ego_map_size_y', default_value='80.0'),
        DeclareLaunchArgument('ego_map_size_z', default_value='60.0'),
        DeclareLaunchArgument('ego_planning_horizon', default_value='30.0'),
        DeclareLaunchArgument('ego_replan_interval', default_value='0.5'),
        DeclareLaunchArgument('ego_replan_lead_time', default_value='2.0'),
        DeclareLaunchArgument('ego_lateral_guide', default_value='true'),
        DeclareLaunchArgument('ego_guide_radius', default_value='32.0'),
        DeclareLaunchArgument('ego_guide_resolution', default_value='0.5'),
        DeclareLaunchArgument('ego_guide_budget_ms', default_value='50.0'),
        DeclareLaunchArgument('ego_guide_max_climb', default_value='6.0'),
        DeclareLaunchArgument('ego_guide_vertical_weight', default_value='1.8'),
        DeclareLaunchArgument('ego_shortcut_confirmation_s', default_value='1.0'),
        DeclareLaunchArgument('ego_shortcut_min_gain', default_value='0.75'),
        DeclareLaunchArgument('ego_shortcut_min_ratio', default_value='0.05'),
        DeclareLaunchArgument('ego_detour_execution_horizon', default_value='12.0'),

        DeclareLaunchArgument('ego_max_vel', default_value='2.5'),
        DeclareLaunchArgument('ego_max_acc', default_value='2.0'),
        DeclareLaunchArgument('ego_resolution', default_value='0.25'),
        DeclareLaunchArgument('ego_inflation', default_value='0.50'),
        DeclareLaunchArgument('ego_center_weight', default_value='2.0'),
        DeclareLaunchArgument('ego_center_probe_range', default_value='5.0'),
        DeclareLaunchArgument('ego_center_clearance', default_value='1.5'),
        DeclareLaunchArgument('ego_local_update_range_xy', default_value='30.0'),
        DeclareLaunchArgument('ego_local_update_range_z', default_value='25.0'),
        DeclareLaunchArgument('ego_rolling_recenter_threshold', default_value='5.0'),
        DeclareLaunchArgument('ego_rolling_recenter_threshold_z', default_value='2.0'),
        DeclareLaunchArgument('ego_local_target_map_margin_xy', default_value='1.0'),
        DeclareLaunchArgument('ego_local_target_map_margin_z', default_value='1.0'),

        # FAST-LIO historical map + live cloud fusion. FAST-LIO ROS2 commonly publishes
        # /Laser_map (accumulated map) and /Odometry.
        DeclareLaunchArgument('fastlio_auto_align', default_value='true'),
        DeclareLaunchArgument('fastlio_tracking_status_topic', default_value='/fastlio/tracking_status'),
        DeclareLaunchArgument('fastlio_require_initial_history', default_value='true'),
        DeclareLaunchArgument('fastlio_history_topic', default_value='/Laser_map'),
        DeclareLaunchArgument('fastlio_odom_topic', default_value='/Odometry'),
        DeclareLaunchArgument('fastlio_frame', default_value=''),
        DeclareLaunchArgument('ego_map_visibility_topic', default_value=sensor_default('perception_topic')),
        DeclareLaunchArgument('ego_map_fusion_mode', default_value='hybrid'),
        DeclareLaunchArgument('ego_map_history_confidence', default_value='true'),
        DeclareLaunchArgument('ego_map_confidence_voxel', default_value='0.30'),
        DeclareLaunchArgument('ego_map_free_margin', default_value='0.70'),
        DeclareLaunchArgument('ego_map_free_observations', default_value='3'),
        DeclareLaunchArgument('ego_map_visibility_max_range', default_value='30.0'),
        DeclareLaunchArgument('ego_map_fusion_roi_xy', default_value='35.0'),
        DeclareLaunchArgument('ego_map_fusion_roi_z', default_value='20.0'),
        DeclareLaunchArgument('ego_map_forward_bias', default_value='0.0'),
        DeclareLaunchArgument('ego_map_history_voxel', default_value='0.25'),
        DeclareLaunchArgument('ego_map_live_voxel', default_value='0.15'),
        DeclareLaunchArgument('ego_map_output_voxel', default_value='0.20'),
        DeclareLaunchArgument('ego_map_history_cache_margin', default_value='8.0'),
        DeclareLaunchArgument('ego_map_publish_rate', default_value='20.0'),

        # Broad ROI is the default so wall ends remain visible to lateral search.
        # Historical trajectory-corridor extraction is available as an override.
        DeclareLaunchArgument('ego_corridor_enabled', default_value='false'),
        DeclareLaunchArgument('ego_corridor_forward_m', default_value='28.0'),
        DeclareLaunchArgument('ego_corridor_backward_m', default_value='4.0'),
        DeclareLaunchArgument('ego_corridor_radius_xy', default_value='6.0'),
        DeclareLaunchArgument('ego_corridor_radius_z', default_value='4.0'),
        DeclareLaunchArgument('ego_safety_bubble_xy', default_value='10.0'),
        DeclareLaunchArgument('ego_safety_bubble_z', default_value='5.0'),
        DeclareLaunchArgument('ego_corridor_sample_spacing', default_value='0.50'),
        DeclareLaunchArgument('ego_corridor_sample_dt', default_value='0.05'),
        DeclareLaunchArgument('ego_corridor_use_goal_fallback', default_value='true'),
        DeclareLaunchArgument('ego_corridor_goal_change_reset_m', default_value='0.25'),

        DeclareLaunchArgument('fastlio_align_samples', default_value='20'),
        DeclareLaunchArgument('fastlio_sync_tolerance_sec', default_value='0.10'),
        DeclareLaunchArgument('fastlio_body_x', default_value=mount_default('x', 0.0)),
        DeclareLaunchArgument('fastlio_body_y', default_value=mount_default('y', 0.0)),
        DeclareLaunchArgument('fastlio_body_z', default_value=mount_default('z', 0.0)),
        DeclareLaunchArgument('fastlio_body_roll', default_value=mount_default('roll', 0.0)),
        DeclareLaunchArgument('fastlio_body_pitch', default_value=mount_default('pitch', 0.0)),
        DeclareLaunchArgument('fastlio_body_yaw', default_value=mount_default('yaw', 0.0)),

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

        LogInfo(msg='=== Stage 2: Mission + FAST-LIO history/live fusion + EGO-Swarm + PX4 v1.17 ==='),

        Node(
            package='px4_slam_cpp', executable='mission_loader_manager', name='mission_manager', output='screen',
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('mission_execution_enabled'), "'.lower() == 'true' and '", LaunchConfiguration('use_scene_mission'), "'.lower() != 'true'"])),
            parameters=[{**common_px4, 'mission_file': mission_file}]),
        Node(
            package='px4_slam_cpp', executable='mission_waypoint_supervisor', name='mission_waypoint_supervisor', output='screen',
            condition=IfCondition(LaunchConfiguration('mission_execution_enabled')),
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
                'require_scene_ready': ParameterValue(LaunchConfiguration('use_scene_mission'), value_type=bool),
                'update_rate_hz': 20.0}]),

        # Keep the existing global path for mission overview/RViz. EGO does the real local trajectory.
        Node(package='px4_slam_cpp', executable='global_planner_node', name='global_planner', output='screen',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('use_scene_mission'), "'.lower() != 'true'"])),
             parameters=[{'use_sim_time': use_sim_time}]),

        # FAST-LIO supplies the persistent historical map. The old global_mapping_improved
        # node is intentionally not started here to avoid duplicate map accumulation/CPU load.

        # EGO uses canonical ENU (East, North, Up), while the legacy RViz TF tree uses
        # map=(North,-East,Up). Keep legacy interfaces untouched and add a dedicated EGO frame.
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_map_to_ego_map',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('external_localization'), "'.lower() != 'true'"])),
             arguments=['--yaw','-1.5707963267948966','--frame-id','map','--child-frame-id','ego_map'],
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(package='px4_slam_ego_bridge', executable='ego_odom_bridge', name='ego_odom_bridge', output='screen',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('external_localization'), "'.lower() != 'true'"])),
             parameters=[{'use_sim_time': use_sim_time,
                          'input_topic': '/odom', 'output_topic': '/ego/odom', 'frame_id': 'ego_map'}]),

        Node(package='px4_slam_ego_bridge', executable='ego_flight_path_node', name='ego_flight_path', output='screen',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('external_localization'), "'.lower() != 'true'"])),
             parameters=[{'use_sim_time': use_sim_time,
                          'input_topic': '/ego/odom', 'output_topic': '/ego/flight_path', 'frame_id': 'ego_map'}]),

        # Align FAST-LIO's world frame (normally camera_init) to canonical ego_map using
        # simultaneous FAST-LIO and PX4/EGO odometry. This publishes ego_map -> FAST-LIO-map TF.
        Node(package='px4_slam_ego_bridge', executable='fastlio_frame_aligner',
             name='fastlio_frame_aligner', output='screen', condition=IfCondition(fastlio_auto_align),
             parameters=[{'use_sim_time': use_sim_time,
                          'ego_odom_topic': '/ego/odom',
                          'fastlio_odom_topic': fastlio_odom_topic,
                          'ego_frame': 'ego_map',
                          'fastlio_frame': fastlio_frame,
                          'sync_tolerance_sec': fastlio_sync_tolerance,
                          'samples_required': fastlio_align_samples,
                          'use_reference_alignment': True,
                          'base_to_fastlio_body_x': fastlio_body_x,
                          'base_to_fastlio_body_y': fastlio_body_y,
                          'base_to_fastlio_body_z': fastlio_body_z,
                          'base_to_fastlio_body_roll': fastlio_body_roll,
                          'base_to_fastlio_body_pitch': fastlio_body_pitch,
                          'base_to_fastlio_body_yaw': fastlio_body_yaw}]),

        # Planning cloud = (FAST-LIO history U live cloud) intersected with the current
        # EGO consumes a bounded broad ROI; optional historical corridor cropping
        # retains the full live context needed to search around long walls.
        Node(package='px4_slam_ego_bridge', executable='ego_fastlio_map_fusion',
             name='ego_fastlio_map_fusion', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'history_topic': fastlio_history_topic,
                          'live_topic': '/merged_pointcloud',
                          'visibility_topic': LaunchConfiguration('ego_map_visibility_topic'),
                          'history_confidence_enabled': ParameterValue(LaunchConfiguration('ego_map_history_confidence'), value_type=bool),
                          'history_confidence_voxel': ParameterValue(LaunchConfiguration('ego_map_confidence_voxel'), value_type=float),
                          'history_free_margin': ParameterValue(LaunchConfiguration('ego_map_free_margin'), value_type=float),
                          'history_free_observations': ParameterValue(LaunchConfiguration('ego_map_free_observations'), value_type=int),
                          'visibility_max_range': ParameterValue(LaunchConfiguration('ego_map_visibility_max_range'), value_type=float),
                          'odom_topic': '/ego/odom',
                          'output_topic': '/ego/cloud_map',
                          'target_frame': 'ego_map',
                          'fusion_mode': fusion_mode,
                          'require_history_at_start': ParameterValue(LaunchConfiguration('fastlio_require_initial_history'), value_type=bool),
                          'tracking_status_topic': LaunchConfiguration('fastlio_tracking_status_topic'),
                          'require_tracking_status': True,
                          'require_reference_alignment': ParameterValue(PythonExpression(["'", LaunchConfiguration('use_scene_mission'), "'.lower() != 'true'"]), value_type=bool),
                          'roi_xy': fusion_roi_xy,
                          'roi_z': fusion_roi_z,
                          'forward_bias_m': LaunchConfiguration('ego_map_forward_bias'),
                          'history_voxel_leaf': fusion_history_voxel,
                          'live_voxel_leaf': fusion_live_voxel,
                          'output_voxel_leaf': fusion_output_voxel,
                          'history_cache_margin': fusion_history_cache_margin,
                          'publish_rate_hz': fusion_publish_rate,
                          'trajectory_topic': '/drone_0_planning/bspline',
                          'goal_topic': '/mission/active_waypoint',
                          'corridor_path_topic': '/ego/map_corridor_path',
                          'corridor_enabled': corridor_enabled,
                          'preserve_live_context': True,
                          'corridor_forward_m': corridor_forward,
                          'corridor_backward_m': corridor_backward,
                          'corridor_radius_xy': corridor_radius_xy,
                          'corridor_radius_z': corridor_radius_z,
                          'safety_bubble_xy': safety_bubble_xy,
                          'safety_bubble_z': safety_bubble_z,
                          'trajectory_sample_spacing': trajectory_sample_spacing,
                          'trajectory_sample_dt': trajectory_sample_dt,
                          'use_goal_fallback': corridor_use_goal_fallback,
                          'goal_change_reset_m': corridor_goal_change_reset,
                          'live_timeout_sec': 0.50,
                          'exact_tf_timeout_sec': 0.03,
                          'allow_latest_tf_fallback': True,
                          'publish_empty_if_live_fresh': True}]),

        # Publish mission active waypoint to EGO only after takeoff is complete.
        Node(package='px4_slam_ego_bridge', executable='ego_goal_bridge', name='ego_goal_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('mission_execution_enabled')),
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
             condition=IfCondition(LaunchConfiguration('mission_execution_enabled')),
             parameters=[{**common_px4,
                          'position_command_topic': '/drone_0_planning/pos_cmd',
                          'trajectory_topic': '/drone_0_planning/bspline',
                          'active_waypoint_topic': '/mission/active_waypoint',
                          'hold_at_mission_target': True,
                          'require_planning_cloud': True,
                          'require_scene_ready': ParameterValue(LaunchConfiguration('use_scene_mission'), value_type=bool),
                          'takeoff_height': 2.5, 'ego_timeout_sec': 0.50}]),

        LogInfo(msg='=== FAST-LIO hybrid-map + EGO-Swarm mission stack launched. ==='),
    ])
