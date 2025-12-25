from launch import LaunchDescription
from launch_ros.actions import Node
import os
import xacro

def generate_launch_description():

    # --- Đường dẫn duy nhất do người dùng cung cấp ---
    robot_file = "/home/hung/ros2_ws/src/my_robot_description/urdf/visai_robot.xacro"  # <-- thay bằng đường dẫn của bạn

    if not os.path.exists(robot_file):
        raise FileNotFoundError(f"File không tồn tại: {robot_file}")

    # --- Xử lý: nếu là xacro thì convert, nếu là urdf thì đọc trực tiếp ---
    if robot_file.endswith(".xacro"):
        robot_description_config = xacro.process_file(robot_file).toxml()
    elif robot_file.endswith(".urdf"):
        with open(robot_file, 'r') as f:
            robot_description_config = f.read()
    else:
        raise ValueError("File phải có định dạng .urdf hoặc .xacro")

    # --- File RViz config (nếu muốn) ---
    rviz_config_file = os.path.join(os.path.dirname(robot_file), "../config/display.rviz")
    rviz_config_file = os.path.abspath(rviz_config_file)
    if not os.path.exists(rviz_config_file):
        rviz_config_file = None  # nếu không có config thì RViz mở mặc định

    # --- Node robot_state_publisher ---
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description_config}],
        output='screen'
    )

    # --- Node joint_state_publisher_gui ---
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen'
    )

    # --- Node RViz2 ---
    rviz_arguments = ['-d', rviz_config_file] if rviz_config_file else []
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments = rviz_arguments,
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_node,
        rviz_node
    ])
