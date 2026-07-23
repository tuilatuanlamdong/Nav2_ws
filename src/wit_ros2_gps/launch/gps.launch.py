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
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baudrate', default_value='38400'),
        DeclareLaunchArgument('frame_id', default_value='gps_link'),
        DeclareLaunchArgument('topic', default_value='/gps/fix'),
        DeclareLaunchArgument('covariance_xy', default_value='150.0'),
        DeclareLaunchArgument('covariance_z', default_value='250.0'),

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


#!/usr/bin/env python3

# from launch import LaunchDescription
# from launch.actions import DeclareLaunchArgument

# from launch.substitutions import LaunchConfiguration

# from launch_ros.actions import Node


# def generate_launch_description():
#     port = LaunchConfiguration('port')
#     baudrate = LaunchConfiguration('baudrate')
#     frame_id = LaunchConfiguration('frame_id')

#     minimum_satellites = LaunchConfiguration(
#         'minimum_satellites'
#     )

#     maximum_hdop = LaunchConfiguration(
#         'maximum_hdop'
#     )

#     covariance_xy = LaunchConfiguration(
#         'covariance_xy'
#     )

#     covariance_z = LaunchConfiguration(
#         'covariance_z'
#     )

#     stale_timeout = LaunchConfiguration(
#         'stale_timeout'
#     )

#     timer_rate_hz = LaunchConfiguration(
#         'timer_rate_hz'
#     )

#     debug_nmea = LaunchConfiguration(
#         'debug_nmea'
#     )

#     gps_node = Node(
#         package='wit_ros2_gps',
#         executable='gps_node',
#         name='gps_node',
#         output='screen',
#         parameters=[{
#             'port': port,
#             'baudrate': baudrate,
#             'frame_id': frame_id,
#             'minimum_satellites': minimum_satellites,
#             'maximum_hdop': maximum_hdop,
#             'covariance_xy': covariance_xy,
#             'covariance_z': covariance_z,
#             'stale_timeout': stale_timeout,
#             'timer_rate_hz': timer_rate_hz,
#             'debug_nmea': debug_nmea,
#         }]
#     )

#     return LaunchDescription([
#         DeclareLaunchArgument(
#             'port',
#             default_value='/dev/ttyUSB2'
#         ),

#         DeclareLaunchArgument(
#             'baudrate',
#             default_value='38400'
#         ),

#         DeclareLaunchArgument(
#             'frame_id',
#             default_value='gps_link'
#         ),

#         DeclareLaunchArgument(
#             'minimum_satellites',
#             default_value='8'
#         ),

#         DeclareLaunchArgument(
#             'maximum_hdop',
#             default_value='2.0'
#         ),

#         DeclareLaunchArgument(
#             'covariance_xy',
#             default_value='200.0'
#         ),

#         DeclareLaunchArgument(
#             'covariance_z',
#             default_value='400.0'
#         ),

#         DeclareLaunchArgument(
#             'stale_timeout',
#             default_value='2.0'
#         ),

#         DeclareLaunchArgument(
#             'timer_rate_hz',
#             default_value='20.0'
#         ),

#         DeclareLaunchArgument(
#             'debug_nmea',
#             default_value='false'
#         ),

#         gps_node
#     ])
