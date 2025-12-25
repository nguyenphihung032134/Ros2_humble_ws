#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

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

    return LaunchDescription([
        odom_node
    ])
