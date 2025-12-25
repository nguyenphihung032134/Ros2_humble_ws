from launch import LaunchDescription
from launch_ros.actions import Node
import os

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    static_tf_map_node = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='static_map_tf',
    arguments=['0', '0', '0', '0', '0', '0', 'map', 'map']
    )


    # ================== PACKAGE & MAP PATH ==================
    pkg_name = 'robot_bringup'
    pkg_path = get_package_share_directory(pkg_name)

    map_yaml_file = os.path.join(pkg_path, 'maps', 'map_tro.yaml')

    if not os.path.exists(map_yaml_file):
        raise FileNotFoundError(f"Không tìm thấy map: {map_yaml_file}")

    # ================== MAP SERVER ==================
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_yaml_file
        }]
    )

    # ================== LIFECYCLE MANAGER ==================
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server']
        }]
    )

    return LaunchDescription([
        map_server_node,
        lifecycle_manager_node,
        static_tf_map_node
    ])
