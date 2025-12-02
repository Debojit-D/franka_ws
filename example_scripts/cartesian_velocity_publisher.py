#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time
import math


class CartesianVelocityPublisher(Node):
    def __init__(self):
        super().__init__('cartesian_velocity_publisher')

        # Create publisher
        self.publisher_ = self.create_publisher(Twist, '/NS_1/cartesian_velocity_command', 10)

        # Set publish rate
        self.publish_rate = 100  # Hz
        self.dt = 1.0 / self.publish_rate

        # Velocity params
        self.max_linear = 0.01  # m/s
        self.ramp_time = 2.0  # seconds to ramp up/down

    def smooth_velocity_profile(self, elapsed_time):
        # Simple cosine ramp up & down
        if elapsed_time < self.ramp_time:
            # Ramp-up
            velocity = self.max_linear * (1 - math.cos(math.pi * elapsed_time / self.ramp_time)) / 2
        elif elapsed_time < 5.0:
            # Hold
            velocity = self.max_linear
        elif elapsed_time < 5.0 + self.ramp_time:
            # Ramp-down
            t = elapsed_time - 5.0
            velocity = self.max_linear * (1 + math.cos(math.pi * t / self.ramp_time)) / 2
        else:
            # Stop
            velocity = 0.0
        return velocity

    def start_publishing(self):
        start_time = time.time()
        while rclpy.ok():
            elapsed_time = time.time() - start_time

            linear_vel = self.smooth_velocity_profile(elapsed_time)

            msg = Twist()
            msg.linear.x = linear_vel  # Send along X-axis
            msg.linear.y = 0.0
            msg.linear.z = 0.0
            msg.angular.x = 0.0
            msg.angular.y = 0.0
            msg.angular.z = 0.0

            self.publisher_.publish(msg)
            self.get_logger().info(f"Publishing linear.x = {linear_vel:.4f} m/s")

            # Stop after total duration
            if elapsed_time > 5.0 + 2 * self.ramp_time + 1.0:
                break

            time.sleep(self.dt)


def main(args=None):
    rclpy.init(args=args)
    node = CartesianVelocityPublisher()

    try:
        node.start_publishing()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
