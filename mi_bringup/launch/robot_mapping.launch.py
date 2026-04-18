#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    mi_cartographer_dir = get_package_share_directory("mi_cartographer")

    cartographer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mi_cartographer_dir, "launch", "cartographer_1.launch.py")
        ),
        launch_arguments={
            "configuration_basename": "dogzilla_base.lua"
        }.items(),
    )

    return LaunchDescription([
        cartographer
    ])
