#!/usr/bin/env python3
"""Preserve old ros2 run entry points without keeping two implementations."""
import os
import sys
from pathlib import Path
from ament_index_python.packages import get_package_prefix

name = Path(sys.argv[0]).name
if name not in ('manual_collision_assist', 'gazebo_obstacle_rays'):
    raise SystemExit('Use ros2 run px4_collision_assist manual_collision_assist or gazebo_obstacle_rays')
executable = Path(get_package_prefix('px4_collision_assist')) / 'lib/px4_collision_assist' / name
os.execv(str(executable), [str(executable), *sys.argv[1:]])
