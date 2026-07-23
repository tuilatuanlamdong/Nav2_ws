
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # ============================================================
    # Package directories
    # ============================================================
    bringup_dir = get_package_share_directory("nav2_bringup")

    gps_wpf_dir = get_package_share_directory(
        "nav2_gps_waypoint_follower_demo"
    )

    launch_dir = os.path.join(gps_wpf_dir, "launch")
    params_dir = os.path.join(gps_wpf_dir, "config")

    default_nav2_params = os.path.join(
        params_dir,
        "nav2_no_map_params.yaml",
    )

    # ============================================================
    # Launch configurations
    # ============================================================
    use_rviz = LaunchConfiguration("use_rviz")
    use_mapviz = LaunchConfiguration("use_mapviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    params_file = LaunchConfiguration("params_file")

    # ============================================================
    # Launch arguments
    # ============================================================
    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz",
        default_value="False",
        description="Whether to start RViz2",
    )

    declare_use_mapviz_cmd = DeclareLaunchArgument(
        "use_mapviz",
        default_value="False",
        description="Whether to start Mapviz",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation clock if True",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="True",
        description="Automatically activate Nav2 lifecycle nodes",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=default_nav2_params,
        description="Full path to the Nav2 parameters file",
    )

    # ============================================================
    # Rewrite Nav2 YAML parameters
    # ============================================================
    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key="",
        param_rewrites={
            "use_sim_time": use_sim_time,
        },
        convert_types=True,
    )

    # ============================================================
    # Robot localization
    # ============================================================
    robot_localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                launch_dir,
                "dual_ekf_navsat.launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # ============================================================
    # Navigation2
    # ============================================================
    navigation2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_dir,
                "launch",
                "navigation_launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": configured_params,
            "autostart": autostart,
        }.items(),
    )

    # ============================================================
    # RViz2
    # ============================================================
    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_dir,
                "launch",
                "rviz_launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
        condition=IfCondition(use_rviz),
    )

    # ============================================================
    # Mapviz
    # ============================================================
    mapviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                launch_dir,
                "mapviz.launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
        condition=IfCondition(use_mapviz),
    )

    # ============================================================
    # Launch description
    # ============================================================
    return LaunchDescription(
        [
            # Arguments must be declared first
            declare_use_rviz_cmd,
            declare_use_mapviz_cmd,
            declare_use_sim_time_cmd,
            declare_autostart_cmd,
            declare_params_file_cmd,

            # Localization
            robot_localization_cmd,

            # Navigation
            navigation2_cmd,

            # Visualization
            rviz_cmd,
            mapviz_cmd,
        ]
    )
