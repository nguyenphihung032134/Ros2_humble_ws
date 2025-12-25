# slam_a1m8_with_scan_matcher.launch.py
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    # Tạo LaunchDescription
    ld = LaunchDescription()

    # --- RPLIDAR A1M8 launch ---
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


    ld.add_action(rplidar_node)    #  RPLIDAR
    
    ld.add_action(laser_scan_matcher_node)
    


    return ld