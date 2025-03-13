#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState


class SinusoidalBasePublisherLeft(Node):
    def __init__(self):
        super().__init__("sinusoidal_base_publisher_left")
        # Publisher to send the command joint state.
        self.publisher = self.create_publisher(
            JointState, "fr3_left/joint_state/command69", 10
        )
        # Subscriber to get current joint state (we use it to capture the initial state)
        self.joint_state_sub = self.create_subscription(
            JointState, "fr3_left/joint_states", self.joint_state_callback, 10
        )
        # Timer for periodic publishing
        self.timer = self.create_timer(0.01, self.timer_callback)  # 100 Hz rate
        self.start_time = self.get_clock().now().nanoseconds * 1e-9

        self.initial_joint_state = None
        self.amplitude = 0.6
        self.frequency = 0.3

    def joint_state_callback(self, msg: JointState):
        if self.initial_joint_state is None:
            self.initial_joint_state = msg
            self.get_logger().info("Captured initial joint state for LEFT arm.")

    def timer_callback(self):
        if self.initial_joint_state is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        elapsed = now - self.start_time

        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = list(self.initial_joint_state.name)
        cmd_msg.position = list(self.initial_joint_state.position)

        sinusoidal_value = self.amplitude * math.sin(
            2 * math.pi * self.frequency * elapsed
        )
        if len(cmd_msg.position) > 0:
            cmd_msg.position[0] = sinusoidal_value

        self.publisher.publish(cmd_msg)
        self.get_logger().info(
            f"[LEFT arm] Published sinusoidal command: {cmd_msg.position[0]:.3f}"
        )


class SinusoidalBasePublisherRight(Node):
    def __init__(self):
        super().__init__("sinusoidal_base_publisher_right")
        # Publisher to send the command joint state.
        self.publisher = self.create_publisher(
            JointState, "fr3_right/joint_state/command69", 10
        )
        # Subscriber to get current joint state (we use it to capture the initial state)
        self.joint_state_sub = self.create_subscription(
            JointState, "fr3_right/joint_states", self.joint_state_callback, 10
        )
        # Timer for periodic publishing
        self.timer = self.create_timer(0.01, self.timer_callback)  # 100 Hz rate
        self.start_time = self.get_clock().now().nanoseconds * 1e-9

        self.initial_joint_state = None
        self.amplitude = 0.6
        self.frequency = -0.3

    def joint_state_callback(self, msg: JointState):
        if self.initial_joint_state is None:
            self.initial_joint_state = msg
            self.get_logger().info("Captured initial joint state for RIGHT arm.")

    def timer_callback(self):
        if self.initial_joint_state is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        elapsed = now - self.start_time

        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = list(self.initial_joint_state.name)
        cmd_msg.position = list(self.initial_joint_state.position)

        sinusoidal_value = self.amplitude * math.sin(
            2 * math.pi * self.frequency * elapsed
        )
        if len(cmd_msg.position) > 0:
            cmd_msg.position[0] = sinusoidal_value

        self.publisher.publish(cmd_msg)
        self.get_logger().info(
            f"[RIGHT arm] Published sinusoidal command: {cmd_msg.position[0]:.3f}"
        )


def main(args=None):
    rclpy.init(args=args)

    node_left = SinusoidalBasePublisherLeft()
    node_right = SinusoidalBasePublisherRight()

    # Use a MultiThreadedExecutor so both publishers/subscribers can run concurrently
    executor = MultiThreadedExecutor()
    executor.add_node(node_left)
    executor.add_node(node_right)

    try:
        executor.spin()
    finally:
        executor.shutdown()
        node_left.destroy_node()
        node_right.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
