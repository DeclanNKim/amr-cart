"""Mapping with slam_toolbox.

use_encoders:=true   (default) Arduino wheel odometry -> robot_localization EKF
                     provides odom -> base_link.
use_encoders:=false  LiDAR only: odom -> base_link is a fixed placeholder and
                     slam_toolbox relies on scan matching. Move the cart slowly.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    here = get_package_share_directory('amr_cart')
    use_encoders = LaunchConfiguration('use_encoders').perform(context).lower() == 'true'
    nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(here, 'launch', 'lidar.launch.py')),
            launch_arguments={'lidar_port': LaunchConfiguration('lidar_port')}.items(),
        ),
        # Where the LiDAR sits on the cart (meters / radians). Centered in x/y;
        # z (height) is a placeholder - it doesn't affect the 2D map.
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--z', '0.2', '--frame-id', 'base_link', '--child-frame-id', 'laser']),
        # /scan -> /scan_filtered with the cart body and the pusher removed.
        Node(package='laser_filters', executable='scan_to_scan_filter_chain', name='scan_filter',
             parameters=[os.path.join(here, 'config', 'scan_filter.yaml')]),
    ]

    if use_encoders:
        nodes += [
            Node(package='amr_cart', executable='serial_bridge', name='serial_bridge',
                 parameters=[os.path.join(here, 'config', 'serial_bridge.yaml'),
                             {'port': LaunchConfiguration('arduino_port')}],
                 output='screen'),
            Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                 parameters=[os.path.join(here, 'config', 'ekf.yaml')],
                 output='screen'),
        ]
        # Only add a scan after the cart has really moved 20 cm or turned ~11 deg.
        travel = {'minimum_travel_distance': 0.2, 'minimum_travel_heading': 0.2}
    else:
        nodes.append(
            Node(package='tf2_ros', executable='static_transform_publisher',
                 arguments=['--frame-id', 'odom', '--child-frame-id', 'base_link']))
        # Odometry never moves, so accept scans on time alone.
        travel = {'minimum_travel_distance': 0.0, 'minimum_travel_heading': 0.0,
                  'minimum_time_interval': 0.2}

    slam_defaults = os.path.join(get_package_share_directory('slam_toolbox'),
                                 'config', 'mapper_params_online_async.yaml')
    nodes.append(Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        parameters=[slam_defaults, {
            'base_frame': 'base_link',
            'scan_topic': '/scan_filtered',
            'max_laser_range': 12.0,  # RPLiDAR A1 limit
            'map_update_interval': float(
                LaunchConfiguration('map_update_interval').perform(context)),
            **travel,
        }],
        output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_encoders', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('arduino_port', default_value='/dev/arduino'),
        DeclareLaunchArgument(
            'map_update_interval', default_value='1.0',
            description='Seconds between /map redraws (lower = smoother, more CPU)'),
        OpaqueFunction(function=launch_setup),
    ])
