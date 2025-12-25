#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction, IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    ld = LaunchDescription()

    # --- RPLIDAR A1M8 launch ---
    # Link dẫn 
    rplidar_config = os.path.join(
        get_package_share_directory('robot_bringup'),
        'config',
        'rplidar_config.yaml'
    )

    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar_node',
        parameters=[rplidar_config],
        output='screen'
    )

    # --- Laser Scan Matcher Node ---
    # link dẫn 
    laser_scan_matcher_config_path = os.path.join(
        get_package_share_directory('robot_bringup'),
        'config',
        'laser_scan_matcher_config.yaml'
    )

    laser_scan_matcher_node = TimerAction(
        period=3.0,  # delay 
        actions=[
            Node(
                package='ros2_laser_scan_matcher',
                executable='laser_scan_matcher',
                name='laser_scan_matcher',
                output='screen',
                parameters=[laser_scan_matcher_config_path]
            )
        ]
    )

    # Đường dẫn file lua bạn cung cấp
    config_dir = "/home/hung/ros2_ws/src/robot_bringup/config"
    config_basename = "offline_mapping_final.lua"

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{
            "use_sim_time": False
        }],
        arguments=[
            "-configuration_directory", config_dir,
            "-configuration_basename", config_basename
        ],
        remappings=[('scan', 'scan'), ]
                      
    
    )

    occupancy_grid_node = Node(
    package='cartographer_ros',
    executable='cartographer_occupancy_grid_node',
    name='occupancy_grid_node',
    output='screen',
    parameters=[{
        "use_sim_time": False,
        "resolution": 0.05
    }],
    remappings=[
        ('/submap_list', '/submap_list'),
        ('/tracked_pose', '/tracked_pose'),
        ('/map', '/map')
    ]
    )


    ld.add_action(rplidar_node)    #  RPLIDAR
    ld.add_action(laser_scan_matcher_node)
    ld.add_action(cartographer_node)
    ld.add_action(occupancy_grid_node)
  

    return ld
