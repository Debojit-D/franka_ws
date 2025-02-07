from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arg1 = DeclareLaunchArgument("path", default_value="/home/deto/fr3_ws/quat.yaml")
    arg2 = DeclareLaunchArgument("franka_ee_frame", default_value="fr3_left_link8")
    arg3 = DeclareLaunchArgument("exo_ee_frame", default_value="exo_left_8")

    node = Node(
        package="fr3_teleop",
        executable="rotation_mapping.py",
        name="rotation_mapping",
        output="screen",
        parameters=[
            {"path": LaunchConfiguration("path")},
            {"franka_ee_frame": LaunchConfiguration("franka_ee_frame")},
            {"exo_ee_frame": LaunchConfiguration("exo_ee_frame")},
        ],
    )

    return LaunchDescription([arg1, arg2, arg3, node])
