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

# Main h/w launch bringup of franka controllers (Low level and harwdare interface, should take care of bimanula configuration as well and IP's etc)

import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):

    # Read Arguments here
    # debug = context.perform_substitution(LaunchConfiguration("debug"))
    ros2_control_val = context.perform_substitution(LaunchConfiguration("ros2_control"))
    load_gripper_val = context.perform_substitution(LaunchConfiguration("load_gripper"))
    ee_id_val = context.perform_substitution(LaunchConfiguration("ee_id"))
    use_sim_time = context.perform_substitution(LaunchConfiguration("use_sim_time"))

    bringup = os.path.join(get_package_share_directory("fr3_bringup"))
    description = os.path.join(get_package_share_directory("fr3_description"))
    controllers = os.path.join(get_package_share_directory("fr3_controllers"))

    # ip_config_file = os.path.join(bringup, "config", "ip_config.yaml")
    # with open(ip_config_file) as f:
    #     ip_config = yaml.safe_load(f)

    # if set(ip_config.keys()) == {""}:
    #     raise Exception("Empty IP addresses given")

    xacro_file = os.path.join(description, "robots", "fr3", "fr3.urdf.xacro")
    
    # for controller manager 
    left_robot_description_config = xacro.process_file(
        xacro_file,
        mappings={
            "hand": load_gripper_val,
            "ros2_control": ros2_control_val,
            "gazebo": "false",
            "ee_id": ee_id_val,
            "left_robot_ip": "fake", 
            "right_robot_ip": "",
        },
    )

    right_robot_description_config = xacro.process_file(
        xacro_file,
        mappings={
            "hand": load_gripper_val,
            "ros2_control": ros2_control_val,
            "gazebo": "false",
            "ee_id": ee_id_val,
            "left_robot_ip": "",
            "right_robot_ip": "fake", # TODO: make this a param
        },
    )

    # for rsp
    robot_description_config = xacro.process_file(
        xacro_file,
        mappings={
            "hand": load_gripper_val,
            "ros2_control": "false",
            "gazebo": "false",
            "ee_id": ee_id_val,
            "left_robot_ip": "rsp", # don't leave this empty nor use "fake" or real ips
            "right_robot_ip": "rsp",
        },
    )

    left_robot_description_params = {
        "robot_description": left_robot_description_config.toxml(),
        "use_sim_time": bool(use_sim_time == "true"),
    }

    right_robot_description_params = {
        "robot_description": right_robot_description_config.toxml(),
        "use_sim_time": bool(use_sim_time == "true"),
    }

    robot_description_params = {
        "robot_description": robot_description_config.toxml(),
        "use_sim_time": bool(use_sim_time == "true"),
    }

    left_low_level_controller_params = os.path.join(
        controllers, "config", "fr3_left_low_level_controllers.yaml"
    )

    right_low_level_controller_params = os.path.join(
        controllers, "config", "fr3_right_low_level_controllers.yaml"
    )

    gripper_config = os.path.join(
        get_package_share_directory('franka_gripper'), 'config', 'franka_gripper_node.yaml'
    )

    left_gripper_node = Node(
                package='franka_gripper',
                executable='fake_gripper_state_publisher.py',
                name=["fr3_left", '_gripper'],
                namespace="fr3_left",
                parameters=[{'robot_ip': "192.168.1.11", 'joint_names': ["fr3_left_finger_joint1", "fr3_left_finger_joint2"]}, gripper_config],
    )

    right_gripper_node = Node(
                package='franka_gripper',
                executable='fake_gripper_state_publisher.py',
                name=["fr3_right", '_gripper'],
                namespace="fr3_right",
                parameters=[{'robot_ip': "192.168.1.12", 'joint_names': ["fr3_right_finger_joint1", "fr3_right_finger_joint2"]}, gripper_config],
    )
    

    # Main controller manager node
    left_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace="/fr3_left",
        parameters=[left_robot_description_params, left_low_level_controller_params],
        output={
            "stdout": "screen",
            "stderr": "screen",
        },
    )

    right_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace="/fr3_right",
        parameters=[right_robot_description_params, right_low_level_controller_params],
        output={
            "stdout": "screen",
            "stderr": "screen",
        },
    )

    # RSP node for tf's
    left_node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="fr3_left",
        output="screen",
        parameters=[left_robot_description_params],
    )

    right_node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="fr3_right",
        output="screen",
        parameters=[right_robot_description_params],
    )

    # Load controllers, make sure to check with franka_ros2 core packages to see what all params and args are there, and also with what chanegs we have made in description
    
    load_left_joint_state_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "-c",
            "/fr3_left/controller_manager",
        ],
        
    )

    load_left_gripper_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "-c",
            "/fr3_left/controller_manager",
        ],
        
    )

    load_right_joint_state_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "-c",
            "/fr3_right/controller_manager",
        ],
    )

    load_right_gripper_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "-c",
            "/fr3_right/controller_manager",
        ]        
    )

   

    # rviz
    rviz_file = os.path.join(bringup, "config", "bringup.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        parameters=[robot_description_params],
        arguments=["--display-config", rviz_file],
    )

    return [
        left_node_robot_state_publisher,
        right_node_robot_state_publisher,
        left_control_node,
        right_control_node,
        # left_gripper_node,
        # right_gripper_node,
        # load_left_gripper_controller,
        # load_right_gripper_controller,
        load_left_joint_state_controller,
        load_right_joint_state_controller,
        rviz_node
    ]


def generate_launch_description():

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            name="ros2_control",
            default_value="true",
            description="Whether to enable ros2 controls",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            name="load_gripper",
            default_value="true",
            description="Whether gripper is present on the robot",
        )
    )

    # declared_arguments.append(
    #     DeclareLaunchArgument(name='use_fake_hardware',
    #                           default_value='false',
    #                           description='Whether a mock hardware is being used'
    #                         )

    # )

    declared_arguments.append(
        DeclareLaunchArgument(
            name="use_sim_time",
            default_value="false",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            name="ee_id", default_value="franka_hand", description="Gripper type"
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            name="debug",
            default_value="false",
            description="Do you want to hang the robot in air? choices: true or false",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
