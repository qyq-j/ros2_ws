"""Standalone vehicle mounting selection; no mapping-package dependency."""
import json
import math
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue

AXES = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
MODELS = ('iris_mr20_2mmw', 'MB-01A')


def model_mount(model):
    if model not in MODELS:
        raise ValueError('Unknown vehicle_model: ' + str(model))
    profiles = json.loads((Path(get_package_share_directory('px4_collision_assist')) /
                          'config/vehicle_mounts.json').read_text())
    values = profiles[model]['base_to_sensor']
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError('Invalid sensor mounting for ' + str(model))
    return values


def vehicle_argument():
    return DeclareLaunchArgument('vehicle_model', default_value='MB-01A', choices=list(MODELS))


def mount_default(axis):
    index = AXES.index(axis)
    return PythonExpression([repr(model_mount('MB-01A')[index]), " if '",
                             LaunchConfiguration('vehicle_model'), "' == 'MB-01A' else ",
                             repr(model_mount('iris_mr20_2mmw')[index])])


def mount_vector():
    parts = ['[']
    for index, axis in enumerate(AXES):
        if index:
            parts.append(', ')
        parts.extend(['float(', LaunchConfiguration('sensor_' + axis), ')'])
    parts.append(']')
    return ParameterValue(PythonExpression(parts))
