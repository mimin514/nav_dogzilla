#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    nav2_bringup_dir = get_package_share_directory("nav2_bringup")
    oradar_dir = get_package_share_directory("oradar_lidar")
    mi_nav2_dir = get_package_share_directory("mi_nav2")

    map_yaml = LaunchConfiguration("map")

    declare_map = DeclareLaunchArgument(
        "map",
        default_value="/root/robot/runtime/maps/709.yaml",
        description="Full path to map yaml file",
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(oradar_dir, "launch", "ms200_scan.launch.py")
        )
    )

    dogzilla_state_bridge = Node(
        package="mi_bringup",
        executable="dogzilla_state_bridge",
        name="dogzilla_state_bridge",
        output="screen",
        parameters=[{
            "odom_frame_id": "odom",
            "base_frame_id": "base_link",
            "odom_topic": "/odom",
            "imu_topic": "/imu/data",
            "cmd_topic": "/cmd_vel",
            "publish_tf": True,
            "rate_hz": 30.0,
            "yaw_in_degrees": True,
            "roll_pitch_in_degrees": True,
            "invert_yaw": False,
            "yaw_offset_deg": 0.0,
            "cmd_timeout_sec": 0.5,
        }],
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, "launch", "localization_launch.py")
        ),
        launch_arguments={
            "map": map_yaml,
            "use_sim_time": "false",
            "autostart": "true",
            "params_file": os.path.join(mi_nav2_dir, "params", "nav2_params.yaml"),
        }.items(),
    )

    return LaunchDescription([
        declare_map,
        lidar,
        dogzilla_state_bridge,
        localization
    ])
