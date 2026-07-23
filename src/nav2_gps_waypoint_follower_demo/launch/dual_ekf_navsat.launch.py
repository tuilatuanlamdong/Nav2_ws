# Copyright 2018 Open Source Robotics Foundation, Inc.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# from launch import LaunchDescription
# from ament_index_python.packages import get_package_share_directory
# import launch_ros.actions
# import os
# import launch.actions


# def generate_launch_description():
#     gps_wpf_dir = get_package_share_directory(
#         "nav2_gps_waypoint_follower_demo"
#     )

#     rl_params_file = os.path.join(
#         gps_wpf_dir,
#         "config",
#         "dual_ekf_navsat_params.yaml"
#     )

#     return LaunchDescription(
#         [
#             launch.actions.DeclareLaunchArgument(
#                 "output_final_position",
#                 default_value="false"
#             ),

#             launch.actions.DeclareLaunchArgument(
#                 "output_location",
#                 default_value="~/dual_ekf_navsat_example_debug.txt"
#             ),

#             # ==================================================
#             # EKF LOCAL
#             # Output:
#             #   /odometry/filtered -> /odometry/local
#             # TF:
#             #   odom -> base_link
#             # ==================================================
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="ekf_node",
#                 name="ekf_filter_node_odom",
#                 output="screen",
#                 parameters=[
#                     rl_params_file,
#                     {"use_sim_time": False}
#                 ],
#                 remappings=[
#                     ("/odometry/filtered", "/odometry/local"),
#                 ],
#             ),

#             # ==================================================
#             # EKF GLOBAL
#             # Output:
#             #   /odometry/filtered -> /odometry/global
#             # TF:
#             #   map -> odom
#             # ==================================================
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="ekf_node",
#                 name="ekf_filter_node_map",
#                 output="screen",
#                 parameters=[
#                     rl_params_file,
#                     {"use_sim_time": False}
#                 ],
#                 remappings=[
#                     ("/odometry/filtered", "/odometry/global"),
#                 ],
#             ),

#             # ==================================================
#             # NAVSAT TRANSFORM
#             #
#             # Input:
#             #   /imu/data_raw
#             #   /gps/fix
#             #   /odometry/local
#             #
#             # Output:
#             #   /odometry/gps
#             #
#             # Quan trọng:
#             #   navsat dùng /odometry/local để tránh vòng lặp.
#             # ==================================================
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="navsat_transform_node",
#                 name="navsat_transform",
#                 output="screen",
#                 parameters=[
#                     rl_params_file,
#                     {"use_sim_time": False}
#                 ],
#                 remappings=[
#                     # navsat mặc định nghe /imu/data
#                     # topic thật của bạn là /imu/data_raw
#                     ("/imu/data", "/imu/data_raw"),

#                     ("/gps/fix", "/gps/fix"),
#                     ("/gps/filtered", "/gps/filtered"),
#                     ("/odometry/gps", "/odometry/gps"),

#                     # BẮT BUỘC dùng local ở bản này
#                     ("/odometry/filtered", "/odometry/local"),
#                 ],
#             ),

        
#             launch_ros.actions.Node(
#                 package="tf2_ros",
#                 executable="static_transform_publisher",
#                 name="base_link_to_gps_link",
#                 arguments=[
#                     "--x", "-0.5",
#                     "--y", "0.0",
#                     "--z", "0.3",
#                     "--roll", "0.0",
#                     "--pitch", "0.0",
#                     "--yaw", "0.0",
#                     "--frame-id", "base_link",
#                     "--child-frame-id", "gps_link",
#                 ],
#                 output="screen",
#             ),

           
#             launch_ros.actions.Node(
#                 package="tf2_ros",
#                 executable="static_transform_publisher",
#                 name="base_link_to_imu_link",
#                 arguments=[
#                     "--x", "0.0",
#                     "--y", "0.0",
#                     "--z", "0.0",
#                     "--roll", "0.0",
#                     "--pitch", "0.0",
#                     "--yaw", "0.0",
#                     "--frame-id", "base_link",
#                     "--child-frame-id", "imu_link",
#                 ],
#                 output="screen",
#             ),
#         ]
#     )

# from launch import LaunchDescription
# from ament_index_python.packages import get_package_share_directory
# from launch.actions import IncludeLaunchDescription
# from launch.launch_description_sources import PythonLaunchDescriptionSource
# import launch_ros.actions
# import os
# import launch.actions


# def generate_launch_description():
#     gps_wpf_dir = get_package_share_directory(
#         "nav2_gps_waypoint_follower_demo")
#     rl_params_file = os.path.join(
#         gps_wpf_dir, "config", "dual_ekf_navsat_params.yaml")

#     return LaunchDescription(
#         [
#             launch.actions.DeclareLaunchArgument(
#                 "output_final_position", default_value="false"
#             ),
#             launch.actions.DeclareLaunchArgument(
#                 "output_location", default_value="~/dual_ekf_navsat_example_debug.txt"
#             ),
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="ekf_node",
#                 name="ekf_filter_node_odom",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[("/odometry/filtered", "/odometry/local")],
#             ),
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="ekf_node",
#                 name="ekf_filter_node_map",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[("/odometry/filtered", "/odometry/global")],
#             ),
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="navsat_transform_node",
#                 name="navsat_transform",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[
#                     ("/imu/data_raw", "/imu/data_raw"),
#                     ("/gps/fix", "/gps/fix"),
#                     ("/gps/filtered", "/gps/filtered"),
#                     ("/odometry/gps", "/odometry/gps"),
#                     ("/odometry/filtered", "/odometry/global"),
#                 ],
#             ),
#                         # GPS gắn cố định trên robot
#             launch_ros.actions.Node(
#                 package="tf2_ros",
#                 executable="static_transform_publisher",
#                 name="base_link_to_gps_link",
#                 arguments=[
#                     "--x", "-0.5",
#                     "--y", "0.0",
#                     "--z", "0.3",
#                     "--roll", "0.0",
#                     "--pitch", "0.0",
#                     "--yaw", "0.0",
#                     "--frame-id", "base_link",
#                     "--child-frame-id", "gps_link",
#                 ],
#                 output="screen",
#             ),

#             launch_ros.actions.Node(
#                 package="tf2_ros",
#                 executable="static_transform_publisher",
#                 name="base_link_to_imu_link",
#                 arguments=[
#                     "--x", "0.0",
#                     "--y", "0.0",
#                     "--z", "0.0",
#                     "--roll", "0.0",
#                     "--pitch", "0.0",
#                     "--yaw", "0.0",
#                     "--frame-id", "base_link",
#                     "--child-frame-id", "imu_link",
#                 ],
#                 output="screen",
#             ),
#         ]
#     )

    #         launch_ros.actions.Node(
    #             package="tf2_ros",
    #             executable="static_transform_publisher",
    #             name="base_link_to_imu_link",
    #             arguments=[
    #                 "0.0", "0.0", "0.0",
    #                 "0.0", "0.0", "0.0",
    #                 "base_link", "imu_link"
    #             ],
    #             output="screen",
    #         ),

    #     ]
    # )

# from launch import LaunchDescription
# from ament_index_python.packages import get_package_share_directory
# import launch_ros.actions
# import os
# import launch.actions


# def generate_launch_description():
#     gps_wpf_dir = get_package_share_directory(
#         "nav2_gps_waypoint_follower_demo"
#     )

#     rl_params_file = os.path.join(
#         gps_wpf_dir, "config", "dual_ekf_navsat_params.yaml"
#     )

#     return LaunchDescription(
#         [
#             launch.actions.DeclareLaunchArgument(
#                 "output_final_position", default_value="false"
#             ),
#             launch.actions.DeclareLaunchArgument(
#                 "output_location",
#                 default_value="~/dual_ekf_navsat_example_debug.txt"
#             ),

#             # EKF local: xuất /odometry/local
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="ekf_node",
#                 name="ekf_filter_node_odom",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[
#                     ("odometry/filtered", "odometry/local"),
#                 ],
#             ),

#             # EKF global: xuất /odometry/global
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="ekf_node",
#                 name="ekf_filter_node_map",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[
#                     ("odometry/filtered", "odometry/global"),
#                 ],
#             ),

#             # Navsat transform
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="navsat_transform_node",
#                 name="navsat_transform",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[
#                     ("imu/data", "imu/data_raw"),
#                     ("gps/fix", "gps/fix"),
#                     ("gps/filtered", "gps/filtered"),
#                     ("odometry/gps", "odometry/gps"),

#                     # giữ theo hướng tutorial cũ
#                     ("odometry/filtered", "odometry/global"),
#                 ],
#             ),
#         ]
#     )

# from launch import LaunchDescription
# from ament_index_python.packages import get_package_share_directory
# import launch_ros.actions
# import os
# import launch.actions


# def generate_launch_description():
#     gps_wpf_dir = get_package_share_directory(
#         "nav2_gps_waypoint_follower_demo"
#     )

#     rl_params_file = os.path.join(
#         gps_wpf_dir, "config", "dual_ekf_navsat_params.yaml"
#     )

#     return LaunchDescription(
#         [
#             launch.actions.DeclareLaunchArgument(
#                 "output_final_position", default_value="false"
#             ),
#             launch.actions.DeclareLaunchArgument(
#                 "output_location",
#                 default_value="~/dual_ekf_navsat_example_debug.txt"
#             ),

#             # EKF local: tạo odom -> base_link
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="ekf_node",
#                 name="ekf_filter_node_odom",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[
#                     ("odometry/filtered", "odometry/local"),
#                 ],
#             ),

#             # EKF global: tạo map -> odom
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="ekf_node",
#                 name="ekf_filter_node_map",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[
#                     ("odometry/filtered", "odometry/global"),
#                 ],
#             ),

#             # Navsat transform: GPS -> odometry/gps
#             launch_ros.actions.Node(
#                 package="robot_localization",
#                 executable="navsat_transform_node",
#                 name="navsat_transform",
#                 output="screen",
#                 parameters=[rl_params_file, {"use_sim_time": False}],
#                 remappings=[
#                     ("imu/data_raw", "/imu/data_raw"),
#                     ("gps/fix", "/gps/fix"),
#                     ("gps/filtered", "/gps/filtered"),
#                     ("odometry/gps", "/odometry/gps"),

#                     # QUAN TRỌNG: navsat phải lấy odom LOCAL
#                     ("odometry/filtered", "/odometry/local"),
#                 ],
#             ),


    
#             # GPS gắn cố định trên robot
#             launch_ros.actions.Node(
#                 package="tf2_ros",
#                 executable="static_transform_publisher",
#                 name="base_link_to_gps_link",
#                 arguments=[
#                     "0.0", "0.0", "0.3",
#                     "0", "0", "0",
#                     "base_link", "gps_link"
#                 ],
#                 output="screen",
#             ),
#         ]
#     )



#!/usr/bin/env python3

#!/usr/bin/env python3

#!/usr/bin/env python3

#!/usr/bin/env python3

import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import DeclareLaunchArgument

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory(
        'nav2_gps_waypoint_follower_demo'
    )

    params_file = os.path.join(
        package_share,
        'config',
        'dual_ekf_navsat_params.yaml'
    )

    use_sim_time = LaunchConfiguration(
        'use_sim_time'
    )

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )

    # ========================================================
    # LOCAL EKF
    #
    # Output:
    #   /odometry/local
    #
    # TF:
    #   odom -> base_link
    # ========================================================

    local_ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_odom',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time
            }
        ],
        remappings=[
            (
                'odometry/filtered',
                '/odometry/local'
            )
        ]
    )

    # ========================================================
    # GLOBAL EKF
    #
    # Output:
    #   /odometry/global
    #
    # TF:
    #   map -> odom
    # ========================================================

    global_ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_map',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time
            }
        ],
        remappings=[
            (
                'odometry/filtered',
                '/odometry/global'
            )
        ]
    )

    # ========================================================
    # NAVSAT TRANSFORM
    #
    # Input:
    #   /imu/data_raw
    #   /gps/fix
    #   /odometry/global
    #
    # Output:
    #   /odometry/gps
    #
    # Giữ /odometry/global.
    # Không đổi sang /odometry/local.
    # ========================================================

    navsat_transform_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time
            }
        ],
        remappings=[
            (
                'imu/data',
                '/imu/data_raw'
            ),
            (
                'gps/fix',
                '/gps/fix'
            ),
            (
                'odometry/filtered',
                '/odometry/global'
            ),
            (
                'odometry/gps',
                '/odometry/gps'
            )
        ]
    )

    # ========================================================
    # TF base_link -> imu_link
    #
    # Không bù yaw ở TF nếu đã bù trong driver IMU.
    # ========================================================


    base_footprint_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_footprint_to_base_link',
        output='screen',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'base_link'
        ]
    )
    base_to_imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_imu_link',
        output='screen',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'imu_link'
        ]
    )
    
    base_to_scan_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_base_scan',
        output='screen',
        arguments=[
            '--x', '0.1',
            '--y', '0.0',
            '--z', '0.34',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '3.14159',
            '--frame-id', 'base_link',
            '--child-frame-id', 'laser'
        ]
    )
    
    # ========================================================
    # TF base_link -> gps_link
    #
    # Hiện tại:
    # GPS nằm phía sau tâm robot 0.5 m và cao 0.3 m.
    # ========================================================

    base_to_gps_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_gps_link',
        output='screen',
        arguments=[
            '--x', '-0.5',
            '--y', '-0.22',
            '--z', '0.62',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'gps_link'
        ]
    )

    return LaunchDescription([
        declare_use_sim_time,
        base_to_imu_tf,
        base_to_gps_tf,
        base_footprint_tf, 
        base_to_scan_tf,
        local_ekf_node,
        global_ekf_node,
        navsat_transform_node
    ])

   