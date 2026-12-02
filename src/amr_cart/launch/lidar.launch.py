from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('lidar_port')
    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            parameters=[{
                'serial_port': port,
                'frame_id': 'laser',
                'angle_compensate': True,
                # Must be set explicitly: the driver's built-in default is not 115200.
                # A1/A2M8 = 115200, A2M12/A3/S1 = 256000, C1 = 460800, S2 = 1000000
                'serial_baudrate': 115200,
            }],
            output='screen',
        ),
    ])
