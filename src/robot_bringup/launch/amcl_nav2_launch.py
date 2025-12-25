import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    # Tạo LaunchDescription
    ld = LaunchDescription()

    # --- Include YDLIDAR X2  ---
    # link dẫn 
    ydlidar_launch_file = os.path.join(
        get_package_share_directory('ydlidar_ros2_driver'),
        'launch',
        'ydlidar_launch.py'
    )
    ydlidar_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ydlidar_launch_file)
    )
    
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


    #-- AMCL ---

    pkg_dir = get_package_share_directory('robot_bringup')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    nav2_config_path = os.path.join(pkg_dir, 'config', 'nav2_config.yaml')
    map_file_path = os.path.join(pkg_dir, 'maps', 'my_map1.yaml')
    
    localization_launch_node = TimerAction(
        period = 5.0,
        actions = [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')
                ),
            launch_arguments={
                'map': map_file_path,
                'use_sim_time': 'false',
            }.items()
            )
        ]
    )

    navigation_launch_node = TimerAction(
        period=10.0,  # delay in seconds
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'map': map_file_path,
                    'use_sim_time': 'false'
                }.items()
            )
        ]
    )
   

    #ld.add_action(ydlidar_node)   #  YDLIDAR
    ld.add_action(rplidar_node)    #  RPLIDAR
    ld.add_action(laser_scan_matcher_node)
    ld.add_action(localization_launch_node)
    #ld.add_action(navigation_launch_node)  


    return ld

