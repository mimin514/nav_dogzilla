#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    mi_nav2_dir = get_package_share_directory("mi_nav2")
    mi_bringup_dir = get_package_share_directory("mi_bringup")

    map_yaml = LaunchConfiguration("map")

    declare_map = DeclareLaunchArgument(
        "map",
        default_value="/root/robot/runtime/maps/mihome.yaml",
        description="Full path to map yaml file",
    )

    # Localization (map_server + amcl + lidar)
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mi_bringup_dir, "launch", "robot_localization.launch.py")
        ),
        launch_arguments={
            "map": map_yaml
        }.items(),
    )

    # Nav2 navigation stack
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mi_nav2_dir, "launch", "navigation.launch.py")
        ),
        launch_arguments={
            "params_file": os.path.join(mi_nav2_dir, "params", "nav2_params.yaml"),
            "use_sim_time": "false",
            "autostart": "true",
        }.items(),
    )

    # Adapter cmd_vel -> dogzilla controller
    dogzilla_adapter = Node(
        package="dogzilla_nav",
        executable="dogzilla_cmd_adapter",
        output="screen",
    )

    # Delay navigation 5s để AMCL + map_server lên trước
    delayed_nav2 = TimerAction(
        period=5.0,
        actions=[nav2],
    )

    return LaunchDescription([
        declare_map,
        localization,
        dogzilla_adapter,
        delayed_nav2,
    ])
