#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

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

    return LaunchDescription([
        contron_interface_node
    ])
