from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('address', default_value='80'),
        DeclareLaunchArgument('output_rate_hz', default_value='50.0'),
        DeclareLaunchArgument('frame_id', default_value='imu_link'),
        DeclareLaunchArgument('publish_mag', default_value='false'),
        DeclareLaunchArgument('debug', default_value='false'),

        Node(
            package='hwt901b_485_ros2',
            executable='hwt901b_485_node',
            name='hwt901b_485_node',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baudrate': LaunchConfiguration('baudrate'),
                'address': LaunchConfiguration('address'),
                'output_rate_hz': LaunchConfiguration('output_rate_hz'),
                'frame_id': LaunchConfiguration('frame_id'),
                'publish_mag': LaunchConfiguration('publish_mag'),
                'debug': LaunchConfiguration('debug'),
            }]
        )
    ])
