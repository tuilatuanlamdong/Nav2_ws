from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        # GPS Node
        Node(
            package='my_gps_nav',
            executable='gps_node',
            name='gps_node',
            output='screen'
        ),

        # IMU Node
        Node(
            package='my_gps_nav',
            executable='imu_node',
            name='imu_node',
            output='screen'
        ),

        # EKF
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[
                '/home/tuan/nav2_ws/src/my_gps_nav/config/ekf.yaml'
            ]
        ),

        # NavSat Transform
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
            parameters=[
                '/home/tuan/nav2_ws/src/my_gps_nav/config/navsat_transform.yaml'
            ],
            remappings=[
                ('imu/data', '/imu/data'),
                ('gps/fix', '/gps/fix'),
                ('odometry/filtered', '/odometry/filtered'),
                ('odometry/gps', '/odometry/gps')
            ]
        ),
    ])