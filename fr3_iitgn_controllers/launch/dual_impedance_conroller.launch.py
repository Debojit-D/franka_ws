#!/usr/bin/env python3
#
# Copyright (c) 2024 Franka Robotics GmbH
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Hard-coded parameters for both arms
    robot_ip = "192.168.1.11"  # Hard-coded robot IP (change if necessary)
    arm_id = "fr3"  # Hard-coded arm ID
    load_gripper = "true"
    use_fake_hardware = "false"
    fake_sensor_commands = "false"
    use_rviz = "false"

    # Namespaces for left and right arms
    left_namespace = "fr3_left"
    right_namespace = "fr3_right"

    # Path to the franka bringup launch file
    bringup_launch = PathJoinSubstitution(
        [FindPackageShare("franka_bringup"), "launch", "franka.launch.py"]
    )

    # Define the parameter file paths for each robot (your custom YAML files)
    left_controllers_file = PathJoinSubstitution(
        [
            FindPackageShare("fr3_iitgn_controllers"),
            "config",
            "fr3_left_low_level_controllers.yaml",
        ]
    )
    right_controllers_file = PathJoinSubstitution(
        [
            FindPackageShare("fr3_iitgn_controllers"),
            "config",
            "fr3_right_low_level_controllers.yaml",
        ]
    )

    # Left arm group
    left_group = GroupAction(
        actions=[
            PushRosNamespace(left_namespace),
            # Include franka.launch.py to launch robot_state_publisher and others.
            # We pass an empty string for "controllers_file" to (attempt to) disable its ros2_control_node.
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([bringup_launch]),
                launch_arguments={
                    "robot_ip": robot_ip,
                    "arm_id": arm_id,
                    "load_gripper": load_gripper,
                    "use_fake_hardware": use_fake_hardware,
                    "fake_sensor_commands": fake_sensor_commands,
                    "use_rviz": use_rviz,
                    "controllers_file": "",  # Disable default controllers file
                }.items(),
            ),
            # Launch our own ros2_control_node with our custom controller parameters:
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[left_controllers_file],
                remappings=[("joint_states", "franka/joint_states")],
                output="screen",
            ),
            # Spawn the impedance controller (make sure the name matches your YAML key)
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_impedance_example_controller"],
                output="screen",
            ),
        ]
    )

    # Right arm group
    right_group = GroupAction(
        actions=[
            PushRosNamespace(right_namespace),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([bringup_launch]),
                launch_arguments={
                    "robot_ip": robot_ip,
                    "arm_id": arm_id,
                    "load_gripper": load_gripper,
                    "use_fake_hardware": use_fake_hardware,
                    "fake_sensor_commands": fake_sensor_commands,
                    "use_rviz": use_rviz,
                    "controllers_file": "",
                }.items(),
            ),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[right_controllers_file],
                remappings=[("joint_states", "franka/joint_states")],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_impedance_example_controller"],
                output="screen",
            ),
        ]
    )

    return LaunchDescription([left_group, right_group])
