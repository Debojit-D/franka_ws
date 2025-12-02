#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import time

class SinusoidalVelocityPublisher(Node):
    def __init__(self):
        super().__init__('sinusoidal_velocity_publisher')

        # Create publisher
        self.pub = self.create_publisher(JointState, '/NS_1/joint_velocity_command', 10)

        # Sinusoid parameters
        self.amplitude = 0.1   # Maximum velocity in rad/s
        self.frequency = 0.03   # Hz

        self.num_joints = 7
        self.start_time = time.time()

        # Timer at 100 Hz
        self.timer = self.create_timer(0.01, self.publish_velocity)

    def publish_velocity(self):
        elapsed = time.time() - self.start_time
        velocity_value = self.amplitude * np.sin(2 * np.pi * self.frequency * elapsed)

        # Create a velocity list where only joint 2 has velocity
        velocities = [0.0] * self.num_joints
        velocities[1] = velocity_value   # Index 1 corresponds to joint 2

        msg = JointState()
        msg.velocity = velocities

        self.pub.publish(msg)
        self.get_logger().info(f"Publishing joint 2 velocity: {velocity_value:.3f}")

def main(args=None):
    rclpy.init(args=args)
    node = SinusoidalVelocityPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
