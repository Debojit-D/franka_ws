from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    return LaunchDescription([
        # Declare launch arguments
        DeclareLaunchArgument(
            'left_arm_id',
            default_value='fr3_left',
            description='ID of the left arm'
        ),
        DeclareLaunchArgument(
            'right_arm_id',
            default_value='fr3_right',
            description='ID of the right arm'
        ),
        DeclareLaunchArgument(
            'base_frame',
            default_value='world',
            description='Base frame for the robot'
        ),
        DeclareLaunchArgument(
            'left_ee_frame',
            default_value='fr3_left_link8',
            description='Left end-effector frame'
        ),
        DeclareLaunchArgument(
            'right_ee_frame',
            default_value='fr3_right_link8',
            description='Right end-effector frame'
        ),

        # Launch the node with parameters
        Node(
            package='fr3_teleop',
            executable='franka_ik_node',
            name='franka_ik',
            parameters=[{
                'left_arm_id': LaunchConfiguration('left_arm_id'),
                'right_arm_id': LaunchConfiguration('right_arm_id'),
                'base_frame': LaunchConfiguration('base_frame'),
                'left_ee_frame': LaunchConfiguration('left_ee_frame'),
                'right_ee_frame': LaunchConfiguration('right_ee_frame'),
            }],
            output='screen'
        )
    ])