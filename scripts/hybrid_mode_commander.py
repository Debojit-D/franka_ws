#!/usr/bin/env python3

from enum import Enum

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String


class Phase(Enum):
    MOVE_TO_START = 0
    ENABLE_FORCE = 1
    HOLD_FORCE = 2
    RETRACT = 3
    DONE = 4


class HybridModeCommander(Node):
    def __init__(self):
        super().__init__("hybrid_mode_commander")

        self.declare_parameter("command_topic", "/hybrid_command")
        self.declare_parameter("config_topic", "/hybrid_command_config")
        self.declare_parameter("frame_id", "fr3_link0")

        self.declare_parameter("start_position", [0.45, 0.00, 0.25])
        self.declare_parameter("orientation_xyzw", [1.0, 0.0, 0.0, 0.0])

        self.declare_parameter("z_force", -8.0)
        self.declare_parameter("move_to_start_time", 10.0)
        self.declare_parameter("force_settle_time", 1.0)
        self.declare_parameter("force_hold_time", 20.0)
        self.declare_parameter("retract_time", 3.0)

        self.declare_parameter("publish_rate", 100.0)

        command_topic = self.get_parameter("command_topic").value
        config_topic = self.get_parameter("config_topic").value
        self.frame_id = self.get_parameter("frame_id").value

        self.pose_pub = self.create_publisher(PoseStamped, command_topic, 10)
        self.config_pub = self.create_publisher(String, config_topic, 10)

        self.start = list(self.get_parameter("start_position").value)
        self.orientation = list(self.get_parameter("orientation_xyzw").value)

        self.z_force = float(self.get_parameter("z_force").value)
        self.move_to_start_time = float(self.get_parameter("move_to_start_time").value)
        self.force_settle_time = float(self.get_parameter("force_settle_time").value)
        self.force_hold_time = float(self.get_parameter("force_hold_time").value)
        self.retract_time = float(self.get_parameter("retract_time").value)

        publish_rate = float(self.get_parameter("publish_rate").value)
        self.timer = self.create_timer(1.0 / publish_rate, self.update)

        self.phase = Phase.MOVE_TO_START
        self.phase_start = self.get_clock().now()
        self.sent_force_command = False
        self.sent_approach_command = False
        self.sent_retract_command = False

        self.get_logger().info(
            f"Publishing poses to {command_topic}, config to {config_topic}. "
            f"Sequence: free-motion start -> approach/contact force_z={self.z_force} -> hold force -> retract."
        )

    def elapsed(self):
        return (self.get_clock().now() - self.phase_start).nanoseconds * 1e-9

    def transition(self, next_phase):
        self.phase = next_phase
        self.phase_start = self.get_clock().now()
        self.get_logger().info(f"Phase -> {next_phase.name}")

    def publish_config(self, text):
        msg = String()
        msg.data = text
        self.config_pub.publish(msg)

    def publish_pose(self, position):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = float(position[0])
        msg.pose.position.y = float(position[1])
        msg.pose.position.z = float(position[2])
        msg.pose.orientation.w = float(self.orientation[0])
        msg.pose.orientation.x = float(self.orientation[1])
        msg.pose.orientation.y = float(self.orientation[2])
        msg.pose.orientation.z = float(self.orientation[3])
        self.pose_pub.publish(msg)

    def update(self):
        t = self.elapsed()

        if self.phase == Phase.MOVE_TO_START:
            self.publish_pose(self.start)
            if t >= self.move_to_start_time:
                self.transition(Phase.ENABLE_FORCE)

        elif self.phase == Phase.ENABLE_FORCE:
            self.publish_pose(self.start)
            if not self.sent_force_command:
                self.publish_config(f"force_z:{self.z_force}")
                self.sent_force_command = True
            if not self.sent_approach_command:
                self.publish_config("approach")
                self.sent_approach_command = True
            if t >= self.force_settle_time:
                self.transition(Phase.HOLD_FORCE)

        elif self.phase == Phase.HOLD_FORCE:
            self.publish_pose(self.start)
            if t >= self.force_hold_time:
                self.transition(Phase.RETRACT)

        elif self.phase == Phase.RETRACT:
            if not self.sent_retract_command:
                self.publish_config("retract")
                self.sent_retract_command = True
            self.publish_pose(self.start)
            if t >= self.retract_time:
                self.transition(Phase.DONE)

        elif self.phase == Phase.DONE:
            self.publish_pose(self.start)


def main():
    rclpy.init()
    node = HybridModeCommander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.publish_config("retract")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
