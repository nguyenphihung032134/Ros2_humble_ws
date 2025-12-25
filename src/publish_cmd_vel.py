#!/usr/bin/env python3
"""
ROS2 Keyboard Teleop Node với auto-stop khi nhả phím
Không có log khi nhấn/nhả phím
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import select
import termios
import tty
import time

class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        
        # Khai báo các tham số với giá trị mặc định
        self.declare_parameters(
            namespace='',
            parameters=[
                ('linear_vel', 0.2),      # Vận tốc tuyến tính mặc định (m/s)
                ('angular_vel', 0.2),     # Vận tốc góc mặc định (rad/s)
                ('publish_rate', 50.0),   # Tần số publish (Hz)
                ('topic_name', '/cmd_vel'), # Tên topic mặc định
                ('stop_on_release', False) # Tự động dừng khi nhả phím
            ]
        )
        
        # Lấy giá trị tham số
        self.linear_vel = self.get_parameter('linear_vel').value
        self.angular_vel = self.get_parameter('angular_vel').value
        publish_rate = self.get_parameter('publish_rate').value
        topic_name = self.get_parameter('topic_name').value
        self.stop_on_release = self.get_parameter('stop_on_release').value
        
        # Tính thời gian timer từ tần số
        timer_period = 1.0 / publish_rate
        
        # Tạo publisher
        self.publisher_ = self.create_publisher(Twist, topic_name, 10)
        
        # Biến lưu trạng thái
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.active_keys = set()  # Tập hợp các phím đang được nhấn
        self.last_key_time = time.time()
        self.key_check_interval = 0.05  # Kiểm tra phím mỗi 50ms
        self.space_pressed = False  # Cờ đánh dấu phím cách đã được nhấn
        
        # Timer với tần số có thể cấu hình
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        # Timer riêng để kiểm tra phím (tần số thấp hơn)
        self.key_check_timer = self.create_timer(self.key_check_interval, self.key_check_callback)
        
        # Lưu cấu hình terminal
        self.settings = termios.tcgetattr(sys.stdin)
        tty.setraw(sys.stdin.fileno())  # Set raw mode ngay từ đầu
        
        # Chỉ hiển thị thông tin cấu hình khi khởi động
        self.get_logger().info('Keyboard Teleop Node đã khởi động')
        self.get_logger().info(f'Topic: {topic_name}, Rate: {publish_rate}Hz')
        
    def get_key(self):
        """Đọc phím từ bàn phím không blocking"""
        try:
            # Timeout rất ngắn để không block
            timeout = 0.001  # 1ms timeout
            rlist, _, _ = select.select([sys.stdin], [], [], timeout)
            
            if rlist:
                key = sys.stdin.read(1)
                
                # Xử lý phím mũi tên (3 bytes)
                if key == '\x1b':
                    # Đọc thêm 2 bytes nếu có
                    key += sys.stdin.read(2)
                return key
        except (BlockingIOError, OSError):
            pass
        except Exception:
            pass  # Không log lỗi
        
        return None
    
    def process_key_event(self, key, is_press=True):
        """Xử lý sự kiện phím (nhấn/nhả)"""
        if key is None:
            return None
        
        current_time = time.time()
        
        # Xác định loại phím
        key_type = None
        if key == '\x1b[A':
            key_type = 'up'
        elif key == '\x1b[B':
            key_type = 'down'
        elif key == '\x1b[C':
            key_type = 'right'
        elif key == '\x1b[D':
            key_type = 'left'
        elif key == ' ':
            key_type = 'space'
        elif key.lower() == 'q':
            key_type = 'quit'
        
        if key_type is None:
            return None
        
        # Xử lý sự kiện nhấn phím
        if is_press:
            self.active_keys.add(key_type)
            self.last_key_time = current_time
            
            if key_type == 'space':
                # Phím cách: dừng khẩn cấp
                self.space_pressed = True
                # Xóa tất cả phím đang active
                self.active_keys.clear()
                # Set vận tốc về 0
                self.current_linear = 0.0
                self.current_angular = 0.0
                
            elif key_type == 'quit':
                # Thoát chương trình
                return 'quit'
                
        else:
            # Sự kiện nhả phím
            if key_type in self.active_keys:
                self.active_keys.remove(key_type)
                
            if key_type == 'space':
                # Reset cờ phím cách khi nhả
                self.space_pressed = False
        
        return key_type
    
    def update_velocity_from_active_keys(self):
        """Cập nhật vận tốc dựa trên các phím đang được nhấn"""
        # Nếu phím cách đang được nhấn, giữ vận tốc = 0
        if self.space_pressed:
            self.current_linear = 0.0
            self.current_angular = 0.0
            return
        
        # Reset về mặc định
        self.current_linear = 0.0
        self.current_angular = 0.0
        
        # Xử lý các phím đang được nhấn
        if 'up' in self.active_keys:
            self.current_linear = self.linear_vel
        elif 'down' in self.active_keys:
            self.current_linear = -self.linear_vel
            
        if 'left' in self.active_keys and 'up' not in self.active_keys and 'down' not in self.active_keys:
            self.current_angular = self.angular_vel
        elif 'right' in self.active_keys and 'up' not in self.active_keys and 'down' not in self.active_keys:
            self.current_angular = -self.angular_vel
    
    def key_check_callback(self):
        """Kiểm tra phím định kỳ (tần số thấp)"""
        try:
            # Đọc tất cả phím có sẵn
            while True:
                key = self.get_key()
                if key is None:
                    break
                
                # Xử lý như phím được nhấn
                result = self.process_key_event(key, is_press=True)
                if result == 'quit':
                    self.clean_shutdown()
                    return
            
            # Nếu bật chế độ tự động dừng khi nhả phím
            if self.stop_on_release and not self.space_pressed:
                current_time = time.time()
                # Nếu lâu không có phím nào được nhấn, và có phím đang active
                if (current_time - self.last_key_time > 0.5 and 
                    len(self.active_keys) > 0):
                    # Giả sử phím đã được nhả
                    self.active_keys.clear()
                    self.current_linear = 0.0
                    self.current_angular = 0.0
            
            # Cập nhật vận tốc từ các phím active
            self.update_velocity_from_active_keys()
            
        except Exception:
            pass  # Không log lỗi
    
    def timer_callback(self):
        """Callback của timer chính - chỉ publish vận tốc"""
        try:
            self.publish_velocity()
        except Exception:
            pass  # Không log lỗi
    
    def publish_velocity(self):
        """Publish vận tốc hiện tại"""
        twist = Twist()
        twist.linear.x = self.current_linear
        twist.angular.z = self.current_angular
        
        self.publisher_.publish(twist)
    
    def clean_shutdown(self):
        """Dừng node một cách an toàn"""
        # Gửi lệnh dừng
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.publish_velocity()
        
        # Đợi để đảm bảo lệnh dừng được gửi
        time.sleep(0.1)
        
        # Khôi phục terminal
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        
        # Dừng các timer
        self.timer.cancel()
        self.key_check_timer.cancel()
        
        self.get_logger().info('Chương trình đã kết thúc')
        rclpy.shutdown()
    
    def run(self):
        """Vòng lặp chính"""
        try:
            # Spin node, các timer sẽ tự động chạy
            rclpy.spin(self)
            
        except KeyboardInterrupt:
            self.clean_shutdown()
            
        except Exception:
            self.clean_shutdown()
            
        finally:
            try:
                self.destroy_node()
            except:
                pass

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()
    node.run()

if __name__ == '__main__':
    main()