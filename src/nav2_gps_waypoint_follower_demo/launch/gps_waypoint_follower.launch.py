# Copyright (c) 2018 Intel Corporation
#
# Modified for real robot GPS Navigation, no Gazebo simulation

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup_dir = get_package_share_directory('nav2_bringup')

    gps_wpf_dir = get_package_share_directory(
        'nav2_gps_waypoint_follower_demo'
    )

    launch_dir = os.path.join(gps_wpf_dir, 'launch')
    params_dir = os.path.join(gps_wpf_dir, 'config')

    nav2_params = os.path.join(params_dir, 'nav2_no_map_params.yaml')

    configured_params = RewrittenYaml(
        source_file=nav2_params,
        root_key='',
        param_rewrites='',
        convert_types=True
    )

    use_rviz = LaunchConfiguration('use_rviz')
    use_mapviz = LaunchConfiguration('use_mapviz')
    use_robot_localization = LaunchConfiguration('use_robot_localization')

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz',
        default_value='False',
        description='Whether to start RViz'
    )

    declare_use_mapviz_cmd = DeclareLaunchArgument(
        'use_mapviz',
        default_value='True',
        description='Whether to start Mapviz'
    )

    declare_use_robot_localization_cmd = DeclareLaunchArgument(
        'use_robot_localization',
        default_value='True',
        description='Whether to start robot_localization EKF/navsat'
    )

    # Robot localization for real GPS + IMU + wheel odom
    robot_localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'dual_ekf_navsat.launch.py')
        ),
        condition=IfCondition(use_robot_localization)
    )

    # Nav2 for real robot, no simulation time
    navigation2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'False',
            'params_file': configured_params,
            'autostart': 'True',
        }.items(),
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'rviz_launch.py')
        ),
        condition=IfCondition(use_rviz)
    )

    mapviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'mapviz.launch.py')
        ),
        condition=IfCondition(use_mapviz)
    )

    ld = LaunchDescription()

    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_mapviz_cmd)
    ld.add_action(declare_use_robot_localization_cmd)

    # No Gazebo for real robot
    ld.add_action(robot_localization_cmd)
    ld.add_action(navigation2_cmd)
    ld.add_action(rviz_cmd)
    ld.add_action(mapviz_cmd)

    return ld