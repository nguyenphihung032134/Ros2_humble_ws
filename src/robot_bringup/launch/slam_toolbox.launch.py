# slam_a1m8_with_scan_matcher.launch.py
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

       # Tạo LaunchDescription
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
    

    # Đường dẫn đến file config (odom.yaml)
    config_file = PathJoinSubstitution([
        FindPackageShare("robot_hardware_interface"),
        "config",
        "contron_interface.yaml"
    ])

    # Node Odom Publisher
    contron_interface_node = Node(
        package="robot_hardware_interface",
        executable="contron_interface_node",
        name="robot_interface",
        output="screen",
        parameters=[config_file]
    )

     
    # Đường dẫn đến file config (odom.yaml)
    config_file = PathJoinSubstitution([
        FindPackageShare("odom_publisher"),
        "config",
        "odom_config.yaml"
    ])

    # Node Odom Publisher
    odom_node = Node(
        package="odom_publisher",
        executable="odom_publisher",
        name="odom_publisher",
        output="screen",
        parameters=[config_file]
    )

    # --- SLAM Toolbox Node---

    # Link dẫn
    slam_config_path= os.path.join(
        get_package_share_directory('robot_bringup'),
        'config',
        'slam_toolbox_config.yaml'
    )
    slam_toolbox_node = TimerAction(
        period=5.0,  # delay
        actions=[
            Node(
                package='slam_toolbox',
                executable='sync_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[slam_config_path ]
            )
        ]
    )

    
    ld.add_action(rplidar_node)    #  RPLIDAR
    #ld.add_action(laser_scan_matcher_node)
    ld.add_action(contron_interface_node)
    ld.add_action(odom_node)

    ld.add_action(slam_toolbox_node)


    return ld