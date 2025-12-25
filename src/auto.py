#!/usr/bin/env python3
"""
ROS2 Auto Velocity Publisher
Giữ vận tốc ổn định 10 giây, sau đó tăng lên giá trị tiếp theo
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class AutoVelocityPublisher(Node):
    def __init__(self):
        super().__init__('auto_velocity_publisher')
        
        # Tạo publisher cho topic /cmd_vel
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Biến trạng thái
        self.current_vel_x = 0.0
        self.current_vel_z = 0.0
        self.is_increasing_x = True  # True = đang tăng X, False = đang tăng Z
        self.current_step = 0  # Bước hiện tại (0-9)
        self.last_update_time = time.time()
        
        # Thông số
        self.hold_duration = 10.0  # Giữ vận tốc 10 giây
        self.velocity_step = 0.1   # Mỗi lần tăng 0.1
        self.max_steps = 10        # Số bước từ 0.0 đến 1.0 (10 bước * 0.1 = 1.0)
        
        self.get_logger().info('Auto Velocity Publisher đã khởi động')
        self.get_logger().info(f'Giữ mỗi vận tốc: {self.hold_duration} giây')
        
        # Timer để publish liên tục (50Hz)
        self.timer = self.create_timer(0.05, self.timer_callback)
    
    def timer_callback(self):
        """Callback của timer - publish liên tục và kiểm tra thời gian"""
        current_time = time.time()
        
        # Kiểm tra đã đủ thời gian giữ vận tốc chưa
        if current_time - self.last_update_time >= self.hold_duration:
            self.last_update_time = current_time
            self.current_step += 1
            
            # Nếu đã đủ số bước (đạt max velocity)
            if self.current_step >= self.max_steps:
                self.current_step = 0
                
                # Chuyển đổi giữa tăng X và Z
                if self.is_increasing_x:
                    # Đã tăng X xong, chuyển sang tăng Z
                    self.is_increasing_x = False
                    self.current_vel_x = 0.0
                    self.current_vel_z = 0.0
                    self.get_logger().info('Chuyển sang tăng vận tốc Z')
                else:
                    # Đã tăng Z xong, chuyển sang tăng X
                    self.is_increasing_x = True
                    self.current_vel_x = 0.0
                    self.current_vel_z = 0.0
                    self.get_logger().info('Chuyển sang tăng vận tốc X')
            else:
                # Tăng vận tốc lên bước tiếp theo
                if self.is_increasing_x:
                    self.current_vel_x = self.current_step * self.velocity_step
                    self.current_vel_z = 0.0
                else:
                    self.current_vel_z = self.current_step * self.velocity_step
                    self.current_vel_x = 0.0
                
                # Log thông tin
                if self.is_increasing_x:
                    self.get_logger().info(f'Giữ vận tốc X = {self.current_vel_x:.1f} trong {self.hold_duration} giây')
                else:
                    self.get_logger().info(f'Giữ vận tốc Z = {self.current_vel_z:.1f} trong {self.hold_duration} giây')
        
        # Publish vận tốc hiện tại (liên tục 50Hz)
        self.publish_velocity()
    
    def publish_velocity(self):
        """Publish vận tốc hiện tại"""
        twist = Twist()
        twist.linear.x = self.current_vel_x
        twist.angular.z = self.current_vel_z
        
        self.publisher_.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = AutoVelocityPublisher()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()