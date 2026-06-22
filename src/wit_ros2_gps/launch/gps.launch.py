from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')
    baudrate = LaunchConfiguration('baudrate')
    frame_id = LaunchConfiguration('frame_id')
    topic = LaunchConfiguration('topic')
    covariance_xy = LaunchConfiguration('covariance_xy')
    covariance_z = LaunchConfiguration('covariance_z')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/gps_usb'),
        DeclareLaunchArgument('baudrate', default_value='9600'),
        DeclareLaunchArgument('frame_id', default_value='gps_link'),
        DeclareLaunchArgument('topic', default_value='/gps/fix'),
        DeclareLaunchArgument('covariance_xy', default_value='200.0'),
        DeclareLaunchArgument('covariance_z', default_value='100.0'),

        Node(
            package='wit_ros2_gps',
            executable='gps_node',
            name='gps_node',
            output='screen',
            parameters=[{
                'port': port,
                'baudrate': baudrate,
                'frame_id': frame_id,
                'topic': topic,
                'rate': 10.0,
                'covariance_xy': covariance_xy,
                'covariance_z': covariance_z,
                'use_hdop_covariance': True,
                'debug_nmea': False,
            }]
        )
    ])
