#!/usr/bin/env python3
# =====================================================
# MS200 LiDAR + Cartographer (RViz optional)
# - Includes: oradar_lidar/ms200_scan.launch.py
# - Starts: cartographer_node + occupancy_grid_node
# - Optional: rviz2 (off by default to avoid Docker GUI issues)
# =====================================================

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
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
    launch_rviz = LaunchConfiguration('launch_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    # Defaults
    yahboom_share = get_package_share_directory('yahboom_bringup')
    oradar_share = get_package_share_directory('oradar_lidar')
    mi_cartographer_share = get_package_share_directory('mi_cartographer')
    default_cartographer_dir = os.path.join(mi_cartographer_share, 'config')
    default_rviz_cfg = os.path.join(oradar_share, 'rviz2', 'oradar_scan.rviz')

    # ----- Include MS200 LiDAR (no RViz inside) -----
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

    # ----- Optional RViz -----
#    rviz_node = Node(
#        condition=None,  # set via IfCondition below
#        package='rviz2',
#        executable='rviz2',
#        name='rviz2',
#        output='screen',
#        arguments=['-d', rviz_config],
#        parameters=[{'use_sim_time': use_sim_time}],
#    )

    # Build LD
    ld = LaunchDescription()

    # Declare args
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='false'))
    ld.add_action(DeclareLaunchArgument('cartographer_config_dir', default_value=default_cartographer_dir))
    ld.add_action(DeclareLaunchArgument('configuration_basename', default_value='xgo_2d.lua'))
    ld.add_action(DeclareLaunchArgument('resolution', default_value='0.05'))
    ld.add_action(DeclareLaunchArgument('publish_period_sec', default_value='1.0'))
    ld.add_action(DeclareLaunchArgument('launch_rviz', default_value='false'))
    ld.add_action(DeclareLaunchArgument('rviz_config', default_value=default_rviz_cfg))

    # Actions
    ld.add_action(ms200_launch)
    ld.add_action(carto_node)
    ld.add_action(occupancy_node)

    # Only add RViz if launch_rviz == true
 #   from launch.conditions import IfCondition
#    rviz_node.conditions = [IfCondition(launch_rviz)]
 #   ld.add_action(rviz_node)

    return ld
