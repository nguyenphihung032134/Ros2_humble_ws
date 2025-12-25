#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import tf_transformations
import tf2_ros
from pynput import keyboard
import math
import time
from sensor_msgs.msg import JointState

class VirtualOdometry(Node):
    def __init__(self):
        super().__init__('virtual_odometry')
        
        # TF broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # Odometry publisher
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        # Joint_states publisher
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        
        # Robot state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.linear_velocity = 0.0  # m/s
        self.angular_velocity = 0.0 # rad/s
        
        # Parameters
        self.rate_hz = 20.0
        self.dt = 1.0 / self.rate_hz
        
        # Start keyboard listener
        self.listener = keyboard.Listener(on_press=self.on_press, on_release=self.on_release)
        self.listener.start()
        
        # Timer
        self.create_timer(self.dt, self.update)

    # Key press handler
    def on_press(self, key):
        try:
            if key == keyboard.Key.up:
                self.linear_velocity = 0.5
            elif key == keyboard.Key.down:
                self.linear_velocity = -0.5
            elif key == keyboard.Key.left:
                self.angular_velocity = 0.5
            elif key == keyboard.Key.right:
                self.angular_velocity = -0.5
        except:
            pass

    # Key release handler
    def on_release(self, key):
        if key in [keyboard.Key.up, keyboard.Key.down]:
            self.linear_velocity = 0.0
        if key in [keyboard.Key.left, keyboard.Key.right]:
            self.angular_velocity = 0.0

    # Update odometry and publish TF
    def update(self):
        # --- wheel parameters ---
        wheel_radius = 0.062   # bán kính bánh (m)
        wheel_separation = 0.4  # khoảng cách 2 bánh (m)

        # --- Khởi tạo góc bánh nếu chưa có ---
        if not hasattr(self, "left_wheel_angle"):
            self.left_wheel_angle = 0.0
            self.right_wheel_angle = 0.0

        # --- Tính vận tốc từng bánh (diff-drive) ---
        v_left  = self.linear_velocity - self.angular_velocity * wheel_separation / 2
        v_right = self.linear_velocity + self.angular_velocity * wheel_separation / 2

        # --- Cập nhật góc bánh ---
        self.left_wheel_angle  += v_left  * self.dt / wheel_radius
        self.right_wheel_angle += v_right * self.dt / wheel_radius

        # --- Publish joint states ---
        joint_msg = JointState()
        joint_msg.header.stamp = self.get_clock().now().to_msg()
        joint_msg.name = [
            "base_left_wheel_joint",
            "base_right_wheel_joint"
        ]
        joint_msg.position = [
            self.left_wheel_angle,
            self.right_wheel_angle
        ]
        self.joint_pub.publish(joint_msg)

        # --- Cập nhật odometry robot (vẫn dùng linear/angular velocity từ keyboard) ---
        self.theta += self.angular_velocity * self.dt
        self.x += self.linear_velocity * math.cos(self.theta) * self.dt
        self.y += self.linear_velocity * math.sin(self.theta) * self.dt

        # --- Publish odometry ---
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        q = tf_transformations.quaternion_from_euler(0, 0, self.theta)
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        self.odom_pub.publish(odom)

        # --- Publish TF odom → base_footprint ---
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = VirtualOdometry()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
