#!/usr/bin/env python3
"""Phát joint_states mẫu cho URDF atmo (không cần Gazebo): φ quét 0 ↔ 90°,
bánh lăn khi φ > 60°, cánh quay khi φ < 59°. Dùng với display.launch.py."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

ROTORS = {1: +1, 2: +1, 3: -1, 4: -1}   # chiều quay: 1, 2 CCW; 3, 4 CW


class Demo(Node):
    def __init__(self):
        super().__init__("atmo_urdf_demo")
        self.period = self.declare_parameter("period", 12.0).value
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.t0 = self.get_clock().now()
        self.wheel = 0.0
        self.rotor = 0.0
        self.create_timer(0.02, self.step)

    def step(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        phi = math.pi / 4 * (1 - math.cos(2 * math.pi * t / self.period))
        if phi > math.radians(60):
            self.wheel += 6.0 * 0.02
        if phi < math.radians(59):
            self.rotor += 40.0 * 0.02
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["fold_left_joint", "fold_right_joint", "wheel_1_joint", "wheel_2_joint"]
        msg.position = [phi, phi, self.wheel, self.wheel]
        for i, sg in ROTORS.items():
            msg.name.append(f"rotor_{i}_joint")
            msg.position.append(sg * self.rotor)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Demo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
