from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os
import yaml

def generate_launch_description():
    # Get the package share directory
    pkg_share = get_package_share_directory('teleop_rviz')

   # Declare the launch argument for the config file
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=os.path.join(
            get_package_share_directory('fr3_teleop'),
            'config',
            'franka_exo_joint_mapped_planner.yaml'
        ),
        description='Path to the YAML configuration file'
    )

    # Create the node with the config file parameter
    supervisor_node = Node(
        package='teleop_core',
        executable='teleop_supervisor_node',
        name='teleop_supervisor_node',
        parameters=[{'config_file': LaunchConfiguration('config_file')}],
        output='screen',
    )

    # Define the path to the RViz configuration file
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'teleop_base.rviz')

    # Create the teleop visualizer node
    teleop_visualizer_node = Node(
        package='teleop_rviz',
        executable='teleop_visualizer_node',
        name='teleop_visualizer',
        output='screen',
        parameters=[{'config_file': LaunchConfiguration('config_file')}]
    )

    # Create the RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    # Return the launch description
    return LaunchDescription([
        config_file_arg,
        supervisor_node,
        teleop_visualizer_node,
        rviz_node
    ])
