"""Nav2 (planner + controller) on top of a running mapping.launch.py.

slam_toolbox provides /map and the map->odom transform; this adds path planning.
Set a goal in RViz with "2D Goal Pose"; the path is on /plan, the controller's
short-term trajectory on /local_plan and its velocity command on /cmd_vel.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def merge(base, override):
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def generate_launch_description():
    nav2 = get_package_share_directory('nav2_bringup')
    here = get_package_share_directory('amr_cart')

    # Nav2's defaults with this cart's settings on top.
    with open(os.path.join(nav2, 'params', 'nav2_params.yaml')) as f:
        params = yaml.safe_load(f)
    with open(os.path.join(here, 'config', 'nav2_params.yaml')) as f:
        merge(params, yaml.safe_load(f))
    merged = tempfile.NamedTemporaryFile('w', prefix='amr_cart_nav2_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, merged)
    merged.close()

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'navigation_launch.py')),
            launch_arguments={'params_file': merged.name, 'use_sim_time': 'false'}.items()),
    ])
