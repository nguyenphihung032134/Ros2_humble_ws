#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    ld = LaunchDescription()

    # Thư mục lưu map
    #map_save_dir = '/home/hung/ros2_ws/src/robot_bringup/maps'

    # Lấy username hiện tại
    username = os.getlogin()  # hoặc os.environ['USER']

    # Ghép đường dẫn tuyệt đối
    map_save_dir = f"/home/{username}/ros2_ws/src/robot_bringup/maps"

    #print(f"Map sẽ được lưu vào: {map_save_dir}")
    
    # Node lưu map
    map_saver_node =  Node(
        package='nav2_map_server',
        executable='map_saver_cli',
        name='map_saver',
        output='screen',
        arguments=['-f', os.path.join(map_save_dir, 'map_tro')]
    )

  
    ld.add_action(map_saver_node)
 
    return ld


