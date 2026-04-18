#!/usr/bin/env python3
# =====================================================
# MS200 LiDAR + Cartographer (RViz optional)
# - Includes: oradar_lidar/ms200_scan.launch.py
# - Starts: cartographer_node + occupancy_grid_node
# - Configs loaded from: mi_cartographer/config
# =====================================================

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # ----- Launch args -----
    use_sim_time = LaunchConfiguration('use_sim_time')
    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir')
    configuration_basename = LaunchConfiguration('configuration_basename')
    resolution = LaunchConfiguration('resolution')
    publish_period_sec = LaunchConfiguration('publish_period_sec')
    rviz_config = LaunchConfiguration('rviz_config')

    # ----- Package share directories -----
    mi_cartographer_share = get_package_share_directory('mi_cartographer')
    oradar_share = get_package_share_directory('oradar_lidar')

    # ----- Default paths -----
    default_cartographer_dir = os.path.join(mi_cartographer_share, 'config')
    default_rviz_cfg = os.path.join(oradar_share, 'rviz2', 'oradar_scan.rviz')

    # ----- Include MS200 LiDAR -----
    ms200_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(oradar_share, 'launch', 'ms200_scan.launch.py')
        )
    )

    # ----- Cartographer core -----
    carto_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', cartographer_config_dir,
            '-configuration_basename', configuration_basename
        ],
        remappings=[('scan', '/scan')],
    )

    occupancy_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'resolution': resolution,
            'publish_period_sec': publish_period_sec
        }]
    )

    # ----- Optional RViz (currently disabled) -----
    # Nếu cần bật lại sau này, có thể thêm Node rviz2 + IfCondition

    ld = LaunchDescription()

    # ----- Declare launch arguments -----
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    ))

    ld.add_action(DeclareLaunchArgument(
        'cartographer_config_dir',
        default_value=default_cartographer_dir,
        description='Directory containing Cartographer .lua config files'
    ))

    ld.add_action(DeclareLaunchArgument(
        'configuration_basename',
        default_value='dogzilla_default.lua',
        description='Cartographer configuration file name'
    ))

    ld.add_action(DeclareLaunchArgument(
        'resolution',
        default_value='0.05',
        description='Resolution of the occupancy grid'
    ))

    ld.add_action(DeclareLaunchArgument(
        'publish_period_sec',
        default_value='1.0',
        description='Occupancy grid publish period in seconds'
    ))

    ld.add_action(DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_cfg,
        description='RViz config file'
    ))

    # ----- Actions -----
    ld.add_action(ms200_launch)
    ld.add_action(carto_node)
    ld.add_action(occupancy_node)

    return ld
