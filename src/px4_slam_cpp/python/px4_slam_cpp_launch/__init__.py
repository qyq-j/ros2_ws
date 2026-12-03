"""Shared physical mounting selection for TF, online LIO and saved surveys."""
import json
import math
import os
from pathlib import Path
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue

AXES = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
MODELS = ('iris_mr20_2mmw', 'MB-01A')
POINTCLOUD2_TYPE = 'sensor_msgs/msg/PointCloud2'
LIVOX_TYPE = 'livox_ros_driver2/msg/CustomMsg'


def sensor_profile(model):
    """Raw estimator input and XYZ perception output are separate contracts."""
    if model not in MODELS:
        raise ValueError('Unknown vehicle_model: '+str(model))
    if model == 'MB-01A':
        try:
            params_file = Path(get_package_share_directory('mid360s_gazebo')) / 'config/fastlio_mid360s_sim.yaml'
        except PackageNotFoundError:
            # The hardware workspace does not install the Gazebo-only sensor package.
            params_file = Path(get_package_share_directory('px4_slam_cpp')) / 'config/fastlio_mid360s_hardware.yaml'
        return dict(lidar_topic='/livox/lidar', imu_topic='/livox/imu',
                    perception_topic='/livox/lidar_points', lidar_type=LIVOX_TYPE,
                    params_file=str(params_file))
    return dict(lidar_topic='/rplidar_ros/out', imu_topic='/sim/imu',
                perception_topic='/rplidar_ros/out', lidar_type=POINTCLOUD2_TYPE,
                params_file=os.path.join(get_package_share_directory('px4_slam_cpp'), 'config', 'fastlio_sim.yaml'))


def sensor_default(key):
    return vehicle_default(sensor_profile('MB-01A')[key], sensor_profile('iris_mr20_2mmw')[key])


def fastlio_lidar_type(params):
    """FAST-LIO selects its subscription by preprocess.lidar_type, never topic spelling."""
    node = params.get('/**', params.get('laser_mapping', {})).get('ros__parameters', {})
    value = node.get('preprocess.lidar_type', node.get('preprocess', {}).get('lidar_type'))
    if value not in (1, 2, 3, 4, 5):
        raise ValueError('Unsupported/missing FAST-LIO preprocess.lidar_type')
    return LIVOX_TYPE if value == 1 else POINTCLOUD2_TYPE


def model_mount(model):
    path = Path(get_package_share_directory('px4_slam_cpp'))/'config/vehicle_mounts.json'
    profiles = json.loads(path.read_text())
    if model not in MODELS or model not in profiles:
        raise ValueError('Unknown vehicle_model: '+str(model))
    result = profiles[model]
    values = result['base_to_fastlio_body']
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError('Invalid rigid sensor mounting in '+str(path))
    return result


def vehicle_argument():
    return DeclareLaunchArgument('vehicle_model', default_value='iris_mr20_2mmw', choices=list(MODELS))


def mount_default(axis, legacy):
    value = model_mount('MB-01A')['base_to_fastlio_body'][AXES.index(axis)]
    return vehicle_default(value, legacy)


def vehicle_default(mb, legacy):
    return PythonExpression([repr(mb), " if '", LaunchConfiguration('vehicle_model'), "' == 'MB-01A' else ", repr(legacy)])


def camera_default():
    pkg = get_package_share_directory('px4_slam_cpp')
    mb = os.path.join(pkg, 'config', model_mount('MB-01A')['camera_config'])
    legacy = os.path.join(pkg, 'config', 'rgb_camera.yaml')
    return PythonExpression([repr(mb), " if '", LaunchConfiguration('vehicle_model'), "' == 'MB-01A' else ", repr(legacy)])


def mount_vector(axes):
    parts = ['[']
    for index, axis in enumerate(axes):
        if index:
            parts.append(', ')
        parts.append(LaunchConfiguration('fastlio_body_'+axis))
    parts.append(']')
    return ParameterValue(PythonExpression(parts))


def recorded_mount(manifest, params):
    """Old surveys retain their recorded extrinsics, regardless of today's UAV."""
    node = params.get('/**', params.get('laser_mapping', {})).get('ros__parameters', {})
    mapping = node.get('mapping', {})
    values = manifest.get('base_to_fastlio_body')
    if values is None:
        values = list(node.get('mapping.reference_body_translation', mapping.get('reference_body_translation', [0., 0., .08]))) + list(node.get('mapping.reference_body_rpy', mapping.get('reference_body_rpy', [0., 0., 0.])))
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError('Recording has invalid body mounting extrinsics')
    return list(values)
