#!/usr/bin/env python3

import math
from enum import Enum

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String


class Phase(Enum):
    HOLD_HOME = 0
    MOVE_TO_START = 1
    ENABLE_FORCE = 2
    RUN_TRAJECTORY = 3
    RETRACT = 4
    DONE = 5


class HybridModeCommander(Node):
    def __init__(self):
        super().__init__("hybrid_mode_commander")

        self.declare_parameter("command_topic", "/hybrid_command")
        self.declare_parameter("config_topic", "/hybrid_command_config")
        self.declare_parameter("frame_id", "fr3_link0")

        self.declare_parameter("home_position", [0.40, 0.00, 0.45])
        self.declare_parameter("start_position", [0.45, 0.00, 0.25])
        self.declare_parameter("orientation_xyzw", [1.0, 0.0, 0.0, 0.0])

        self.declare_parameter("z_force", -8.0)
        self.declare_parameter("hold_home_time", 2.0)
        self.declare_parameter("move_to_start_time", 5.0)
        self.declare_parameter("force_settle_time", 1.0)
        self.declare_parameter("trajectory_time", 20.0)
        self.declare_parameter("retract_time", 3.0)

        self.declare_parameter("trajectory_type", "circle")
        self.declare_parameter("xy_amplitude", 0.04)
        self.declare_parameter("xy_frequency", 0.05)
        self.declare_parameter("line_x_amplitude", 0.06)
        self.declare_parameter("publish_rate", 100.0)

        command_topic = self.get_parameter("command_topic").value
        config_topic = self.get_parameter("config_topic").value
        self.frame_id = self.get_parameter("frame_id").value

        self.pose_pub = self.create_publisher(PoseStamped, command_topic, 10)
        self.config_pub = self.create_publisher(String, config_topic, 10)

        self.home = list(self.get_parameter("home_position").value)
        self.start = list(self.get_parameter("start_position").value)
        self.orientation = list(self.get_parameter("orientation_xyzw").value)

        self.z_force = float(self.get_parameter("z_force").value)
        self.hold_home_time = float(self.get_parameter("hold_home_time").value)
        self.move_to_start_time = float(self.get_parameter("move_to_start_time").value)
        self.force_settle_time = float(self.get_parameter("force_settle_time").value)
        self.trajectory_time = float(self.get_parameter("trajectory_time").value)
        self.retract_time = float(self.get_parameter("retract_time").value)

        self.trajectory_type = self.get_parameter("trajectory_type").value
        self.xy_amplitude = float(self.get_parameter("xy_amplitude").value)
        self.xy_frequency = float(self.get_parameter("xy_frequency").value)
        self.line_x_amplitude = float(self.get_parameter("line_x_amplitude").value)

        publish_rate = float(self.get_parameter("publish_rate").value)
        self.timer = self.create_timer(1.0 / publish_rate, self.update)

        self.phase = Phase.HOLD_HOME
        self.phase_start = self.get_clock().now()
        self.sent_force_command = False
        self.sent_approach_command = False
        self.sent_retract_command = False

        self.get_logger().info(
            f"Publishing poses to {command_topic}, config to {config_topic}. "
            f"Sequence: free-motion home -> free-motion start -> approach/contact force_z={self.z_force} -> XY trajectory -> retract."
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

    @staticmethod
    def interpolate(start, end, ratio):
        ratio = max(0.0, min(1.0, ratio))
        smooth = 0.5 - 0.5 * math.cos(math.pi * ratio)
        return [
            start[i] + smooth * (end[i] - start[i])
            for i in range(3)
        ]

    def trajectory_position(self, t):
        x0, y0, z0 = self.start
        omega = 2.0 * math.pi * self.xy_frequency

        if self.trajectory_type == "line":
            return [
                x0 + self.line_x_amplitude * math.sin(omega * t),
                y0,
                z0,
            ]

        return [
            x0 + self.xy_amplitude * math.cos(omega * t),
            y0 + self.xy_amplitude * math.sin(omega * t),
            z0,
        ]

    def update(self):
        t = self.elapsed()

        if self.phase == Phase.HOLD_HOME:
            self.publish_pose(self.home)
            if t >= self.hold_home_time:
                self.transition(Phase.MOVE_TO_START)

        elif self.phase == Phase.MOVE_TO_START:
            ratio = t / max(self.move_to_start_time, 1e-6)
            self.publish_pose(self.interpolate(self.home, self.start, ratio))
            if ratio >= 1.0:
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
                self.transition(Phase.RUN_TRAJECTORY)

        elif self.phase == Phase.RUN_TRAJECTORY:
            self.publish_pose(self.trajectory_position(t))
            if t >= self.trajectory_time:
                self.transition(Phase.RETRACT)

        elif self.phase == Phase.RETRACT:
            if not self.sent_retract_command:
                self.publish_config("retract")
                self.sent_retract_command = True
            ratio = t / max(self.retract_time, 1e-6)
            self.publish_pose(self.interpolate(self.start, self.home, ratio))
            if ratio >= 1.0:
                self.transition(Phase.DONE)

        elif self.phase == Phase.DONE:
            self.publish_pose(self.home)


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
