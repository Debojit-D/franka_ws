#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class SmoothVelocityPublisher(Node):
    def __init__(self):
        super().__init__("smooth_velocity_publisher")
        # Publisher on the external velocity command topic.
        self.publisher = self.create_publisher(
            JointState, "/joint_state/velocity_command", 10
        )
        # Timer for periodic publishing (here at 1 kHz)
        self.timer = self.create_timer(0.001, self.timer_callback)
        self.start_time = self.get_clock().now().nanoseconds * 1e-9
        self.ramp_duration = 1  # seconds over which to ramp from 0 to -0.1

    def timer_callback(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        elapsed = now - self.start_time

        # Compute a linear ramp from 0 to -0.1
        if elapsed < self.ramp_duration:
            velocity = -0.1 * (elapsed / self.ramp_duration)
        else:
            velocity = -0.1

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [
            "joint1",
            "joint2",
            "joint3",
            "joint4",
            "joint5",
            "joint6",
            "joint7",
        ]
        msg.velocity = [velocity] + [0.0] * (7 - 1)
        self.publisher.publish(msg)
        self.get_logger().info(f"Published velocity command: {velocity:.3f}")

    def publish_zero(self):
        # Publish zero velocity command for all joints.
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [
            "joint1",
            "joint2",
            "joint3",
            "joint4",
            "joint5",
            "joint6",
            "joint7",
        ]
        msg.velocity = [0.0] * 7
        self.publisher.publish(msg)
        self.get_logger().info("Published zero velocity command.")


def main(args=None):
    rclpy.init(args=args)
    node = SmoothVelocityPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info(
            "KeyboardInterrupt detected. Stopping timer, publishing zero, and shutting down."
        )
        node.timer.cancel()  # Cancel the timer so callbacks stop
        node.publish_zero()  # Publish zero command once
        # Optionally, sleep a short time to let the zero command propagate
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
