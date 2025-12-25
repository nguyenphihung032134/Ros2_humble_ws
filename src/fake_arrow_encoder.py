#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

import sys, tty, termios, select
import time
import math


def get_key(timeout=0.01):
    dr, dw, de = select.select([sys.stdin], [], [], timeout)
    if dr:
        return sys.stdin.read(3)  # phím mũi tên gửi 3 byte
    return None


class ArrowEncoder(Node):
    def __init__(self):
        super().__init__("arrow_encoder")

        self.pub_left = self.create_publisher(Int32, "/encoder_left", 10)
        self.pub_right = self.create_publisher(Int32, "/encoder_right", 10)

        # Robot params
        self.wheel_radius = 0.033
        self.wheel_base = 0.160
        self.ticks_per_rev = 2048

        # Constant speeds
        self.V_CMD = 1     # m/s (forward/back)
        self.W_CMD = 0.5     # m/s -> sẽ chuyển sang rad/s

        # Internal state
        self.left_ticks = 0
        self.right_ticks = 0
        self.v = 0.0   # linear velocity
        self.w = 0.0   # angular velocity

        self.last_time = time.time()

        # 50Hz update
        self.timer = self.create_timer(0.02, self.update)

        self.get_logger().info("Arrow-key encoder started! Use ↑ ↓ ← → to move.")

    def update(self):
        key = get_key()

        # Reset commands
        self.v = 0.0
        self.w = 0.0

        if key:
            ### Phím mũi tên trả về dạng "\x1b[A"
            if key == '\x1b[A':      # ↑ tiến
                self.v = self.V_CMD
            elif key == '\x1b[B':    # ↓ lùi
                self.v = -self.V_CMD
            elif key == '\x1b[D':    # ← quay trái
                # v quay = 0.3 m/s → ω = v / wheel_base
                self.w = self.W_CMD / self.wheel_base
            elif key == '\x1b[C':    # → quay phải
                self.w = -self.W_CMD / self.wheel_base

        # Timing
        now = time.time()
        dt = now - self.last_time
        self.last_time = now

        # Compute wheel velocities
        v_left = self.v - self.w * self.wheel_base / 2
        v_right = self.v + self.w * self.wheel_base / 2

        # distance each wheel travels
        d_left = v_left * dt
        d_right = v_right * dt

        # convert to ticks
        delta_left = int(d_left / (2 * math.pi * self.wheel_radius) * self.ticks_per_rev)
        delta_right = int(d_right / (2 * math.pi * self.wheel_radius) * self.ticks_per_rev)

        self.left_ticks += delta_left
        self.right_ticks += delta_right

        # publish
        msg_l = Int32()
        msg_r = Int32()
        msg_l.data = self.left_ticks
        msg_r.data = self.right_ticks

        self.pub_left.publish(msg_l)
        self.pub_right.publish(msg_r)

        self.get_logger().info(
            f"v={self.v:.2f} m/s | w={self.w:.2f} rad/s | left={self.left_ticks} | right={self.right_ticks}"
        )


def main(args=None):
    old_attr = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())

    rclpy.init(args=args)
    node = ArrowEncoder()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_attr)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
