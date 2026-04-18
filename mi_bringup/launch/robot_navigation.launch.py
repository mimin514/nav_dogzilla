#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    mi_cartographer_dir = get_package_share_directory("mi_cartographer")
    mi_nav2_dir = get_package_share_directory("mi_nav2")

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
            "cmd_topic": "/cmd_vel_safe",
            "publish_tf": True,
            "rate_hz": 30.0,
            "yaw_in_degrees": True,
            "roll_pitch_in_degrees": True,
            "invert_yaw": False,
            "yaw_offset_deg": 0.0,
            "cmd_timeout_sec": 0.5,
        }],
    )

    obstacle_avoidance_filter = Node(
        package="mi_bringup",
        executable="obstacle_avoidance_filter",
        name="obstacle_avoidance_filter",
        output="screen",
        parameters=[{
            "input_cmd_topic": "/cmd_vel",
            "output_cmd_topic": "/cmd_vel_safe",
            "scan_topic": "/scan",
            "cmd_timeout_sec": 0.4,
            "front_stop_distance": 0.22,
            "front_slow_distance": 0.38,
            "side_clear_distance": 0.16,
            "robot_half_width": 0.22,
            "front_angle_deg": 18.0,
            "side_angle_deg": 55.0,
            "turn_speed": 0.55,
            "slow_speed_cap": 0.05,
        }],
    )

    cartographer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mi_cartographer_dir, "launch", "cartographer_1.launch.py")
        ),
        launch_arguments={
            "configuration_basename": "dogzilla_live_slam.lua"
        }.items(),
    )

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

    dogzilla_adapter = Node(
        package="dogzilla_nav",
        executable="dogzilla_cmd_adapter",
        output="screen",
        remappings=[
            ("/cmd_vel", "/cmd_vel_safe"),
            ("cmd_vel", "/cmd_vel_safe"),
        ],
    )

    return LaunchDescription(
        [
            dogzilla_state_bridge,
            obstacle_avoidance_filter,
            cartographer,
            nav2,
            dogzilla_adapter,
        ]
    )

