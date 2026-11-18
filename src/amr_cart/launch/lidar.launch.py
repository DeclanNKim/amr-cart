from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('lidar_port')
    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            parameters=[{
                'serial_port': port,
                'frame_id': 'laser',
                'angle_compensate': True,
                # 'serial_baudrate': 115200,  # A1/A2M8; A2M12/A3 = 256000, S-series = 1000000
            }],
            output='screen',
        ),
    ])
