#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import time

class SinusoidalPublisher(Node):
    def __init__(self):
        super().__init__('sinusoidal_joint_publisher')
        self.publisher_ = self.create_publisher(JointState, '/joint_position_command', 10)
        self.timer = self.create_timer(0.02, self.publish_command)  # 50 Hz
        self.start_time = time.time()
        self.num_joints = 7

    def publish_command(self):
        elapsed_time = time.time() - self.start_time
        msg = JointState()
        msg.name = [f'fr3_joint{i+1}' for i in range(self.num_joints)]
        
        amplitude = 0.04  # radians
        frequency = 0.02   # Hz
        msg.position = [amplitude * np.sin(2 * np.pi * frequency * elapsed_time + i * 0.5) for i in range(self.num_joints)]
        
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(msg)

        if int(elapsed_time * 2) % 2 == 0:
            self.get_logger().info(f'Publishing: {[round(p, 3) for p in msg.position]}')

def main(args=None):
    rclpy.init(args=args)
    node = SinusoidalPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
