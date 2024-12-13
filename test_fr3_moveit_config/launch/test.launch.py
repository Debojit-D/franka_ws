# Copyright 2020 Open Source Robotics Foundation, Inc.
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

import os

from ament_index_python.packages import get_package_share_directory


from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, OpaqueFunction, DeclareLaunchArgument
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml
import xacro

def launch_setup(context, *args, **kwargs):
    description = os.path.join(get_package_share_directory("fr3_description"))
    xacro_file = os.path.join(description, "robots", "fr3", "fr3.urdf.xacro")

    use_fake_hardware = context.perform_substitution(LaunchConfiguration('use_fake_hardware'))
    robot_description_urdf = Command(['xacro ', xacro_file, ' use_fake_hardware:=', use_fake_hardware, ' ros2_control:=true', ' hand:=true', ' ee_id:=franka_hand', ' fake_sensor_commands:=true'])
    robot_description_params = {"robot_description": ParameterValue(
        robot_description_urdf, value_type=str), 'use_sim_time': False}

    low_level_controller_params = os.path.join(get_package_share_directory("test_fr3_moveit_config"), "config", "test.ros2_controllers.yaml")
         
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters = [robot_description_params, low_level_controller_params],
        output={
            "stdout": "screen",
            "stderr": "screen",
        },
    )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description_params],
    )

    load_joint_state_controller = ExecuteProcess(
        cmd=[
            "ros2",
            "control",
            "load_controller",
            "--set-state",
            "active",
            "joint_state_broadcaster",
        ],
        output="screen",
    )

    return [
            control_node,
            load_joint_state_controller,
            node_robot_state_publisher,
        ]

def generate_launch_description():
    
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(name='use_fake_hardware',
                              default_value = 'true',
                            )

    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])