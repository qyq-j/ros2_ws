"""Exercise installed launch substitutions and the confined-space configuration."""
from pathlib import Path
import importlib.util
import math
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory
from px4_collision_assist_launch import mount_vector

source = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('collision_assist_launch_test', source/'launch/manual_collision_assist.launch.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def context(**overrides):
    ctx = LaunchContext()
    ctx.launch_configurations.update(overrides)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    return ctx


mb = context()
assert mount_vector().evaluate(mb) == [.08, 0., .08, 0., .122173048, 0.]
assert mb.launch_configurations['cloud_topic'] == '/livox/lidar_points'
assert mb.launch_configurations['use_gazebo_rays'] == 'false'
assert mb.launch_configurations['use_ray_evidence'] == 'false'
assert mb.launch_configurations['corridor_mode'] == 'false'
assert context(corridor_mode='true').launch_configurations['corridor_mode'] == 'true'
assert mb.launch_configurations['sensor_clock_imu_topic'] == '/livox/imu'
legacy_rays = context(use_gazebo_rays='true')
assert legacy_rays.launch_configurations['cloud_topic'] == '/manual_collision_assist/ray_cloud'
assert legacy_rays.launch_configurations['use_ray_evidence'] == 'true'
assert context(use_sim_time='false').launch_configurations['cloud_topic'] == '/livox/lidar_points'
assert context(cloud_topic='/custom/points').launch_configurations['cloud_topic'] == '/custom/points'
sim_returns = context(use_gazebo_rays='false', use_ray_evidence='true',
                      cloud_topic='/mid360s/obstacle_ray_cloud')
assert sim_returns.launch_configurations['use_gazebo_rays'] == 'false'
assert sim_returns.launch_configurations['use_ray_evidence'] == 'true'
assert sim_returns.launch_configurations['cloud_topic'] == '/mid360s/obstacle_ray_cloud'
physical = context(vehicle_model='iris_mr20_2mmw', use_sim_time='false')
assert mount_vector().evaluate(physical) == [0., 0., .08, 0., 0., 0.]
assert physical.launch_configurations['cloud_topic'] == '/rplidar_ros/out'
assert mount_vector().evaluate(context(fastlio_body_x='0.12'))[0] == .12
assert mount_vector().evaluate(context(fastlio_body_x='0.12', sensor_x='0.16'))[0] == .16
assert type(mount_vector().evaluate(context(sensor_x='0'))[0]) is float
config = yaml.safe_load((source/'config/manual_collision_assist.yaml').read_text())['manual_collision_assist']['ros__parameters']
assert math.isclose(config['diagnostic_clearance_m']-config['inflation_radius_m'], .20, abs_tol=1e-12)
assert config['diagnostic_release_hysteresis_m'] == .02
assert config['diagnostic_preview_s'] == .6
assert config['diagnostic_warning_horizon_s'] == 1.5
assert config['visualization_range_m'] == 6.
script = (source/'config/confined_space.px4').read_text()
assert 'param set CP_DIST 0.60' in script and 'param set MPC_VEL_MANUAL 1.5' in script
assert 'param set CP_GO_NO_DATA 0' in script
assert 'param set CP_LOOKAHEAD 0.6' in script
assert Path(get_package_share_directory('px4_collision_assist')).exists()
print('PASS standalone launch, MB-01A/legacy mounts, physical-sensor input, legacy arguments and 20cm/1.5mps profile')
