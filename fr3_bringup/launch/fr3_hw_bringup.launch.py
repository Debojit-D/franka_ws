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
from ament_index_python.packages import get_package_share_directory


from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, OpaqueFunction, DeclareLaunchArgument
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node




def launch_setup(context, *args, **kwargs):

    # Read Arguments here 
    debug = context.perform_substitution(LaunchConfiguration('debug')) # Just for reference, basically all xacro arguments
    robot_name = context.perform_substitution(LaunchConfiguration('robot_name')) # Just for reference

    description = os.path.join(get_package_share_directory("{}_description".format(robot_name))) 
    config = os.path.join(get_package_share_directory("{}_controllers".format(robot_name))) # The controllers.yaml file will be in controllers package under config

    xacro_file = os.path.join(description, "xacro", "robot.xacro")
    robot_description_urdf = Command(['xacro ', xacro_file, ' debug:=', debug, ' sim_ros2_control:=false']) 
    robot_description_params = {"robot_description": robot_description_urdf,'use_sim_time': False}

    low_level_controller_params = os.path.join(config, "config", "low_level_controllers.yaml")

# Check franka.launch.py to add stuff here accordingly  
# Main controller manager node
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters = [robot_description_params, low_level_controller_params],
        output={
            "stdout": "screen",
            "stderr": "screen",
        },
        # # prefix="chrt -rr 99",
    )
    
# RSP node for tf's
    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description_params],
    )

# Load controllers, make sure to check with franka_ros2 core packages to see what all params and args are there, and also with what chanegs we have made in description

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
        DeclareLaunchArgument(name='robot_name', 
                              default_value='fr3',
                              description='Give The Robot Name',
                            )
    )

    declared_arguments.append(
        DeclareLaunchArgument(name='use_sim_time',
                              default_value = 'false',
                            )

    )
  
    declared_arguments.append(
        DeclareLaunchArgument(name='debug', 
                              default_value='false',
                              description='Do you want to hang the robot in air? choices: true or false',
                            )
    )
   
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])