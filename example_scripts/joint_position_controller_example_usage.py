

#!/usr/bin/env python3
"""
Example usage of the Joint Position Controller
This script demonstrates how to send commands to the controller
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import numpy as np
import time

class JointPositionControllerClient(Node):
    def __init__(self):
        super().__init__('joint_position_controller_client')
        
        # Publishers
        self.joint_cmd_pub = self.create_publisher(
            JointState, 
            '/joint_position_command', 
            10
        )
        
        self.config_pub = self.create_publisher(
            String,
            '/joint_position_command_config',
            10
        )
        
        self.get_logger().info('Joint Position Controller Client initialized')
    
    def send_joint_position(self, positions, velocities=None, accelerations=None, direct_track=False):
        """Send joint position command"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        
        # Set positions
        msg.position = positions
        
        # Set velocities if provided
        if velocities is not None:
            msg.velocity = velocities
        
        # Set accelerations if provided (using effort field)
        if accelerations is not None:
            msg.effort = accelerations
        
        # Enable direct tracking mode if requested
        if direct_track:
            msg.name = ["direct_track"]
        
        self.joint_cmd_pub.publish(msg)
        self.get_logger().info(f'Sent joint command: {positions}')
    
    def send_config_command(self, command):
        """Send configuration command"""
        msg = String()
        msg.data = command
        self.config_pub.publish(msg)
        self.get_logger().info(f'Sent config command: {command}')
    
    def move_to_home(self):
        """Move robot to home position"""
        home_position = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
        self.send_joint_position(home_position)
    
    def move_to_custom_position(self):
        """Move robot to a custom position"""
        custom_position = [0.5, -0.5, 0.3, -1.8, 0.2, 1.2, 0.0]
        self.send_joint_position(custom_position)
    
    def perform_sinusoidal_motion(self):
        """Demonstrate sinusoidal motion on joint 4"""
        # Switch to sinusoidal mode
        self.send_config_command("mode:sinusoidal_motion")
        time.sleep(1.0)
        
        # Let it run for 10 seconds
        self.get_logger().info('Running sinusoidal motion for 10 seconds...')
        time.sleep(10.0)
        
        # Switch back to position control
        self.send_config_command("mode:position_control")
    
    def demonstrate_direct_tracking(self):
        """Demonstrate direct tracking mode"""
        self.get_logger().info('Enabling direct tracking mode...')
        self.send_config_command("direct_tracking_on")
        
        # Send real-time position updates
        start_pos = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
        
        for i in range(100):
            # Create small oscillations
            amplitude = 0.1
            freq = 0.5
            t = i * 0.01  # 10ms intervals
            
            positions = start_pos.copy()
            positions[3] += amplitude * np.sin(2 * np.pi * freq * t)  # Joint 4
            
            self.send_joint_position(positions, direct_track=True)
            time.sleep(0.01)  # 100 Hz
        
        # Disable direct tracking
        self.send_config_command("direct_tracking_off")
    
    def emergency_stop(self):
        """Emergency stop - hold current position"""
        self.send_config_command("stop")
    
    def change_trajectory_duration(self, duration):
        """Change trajectory duration"""
        self.send_config_command(f"trajectory_duration:{duration}")

def main():
    rclpy.init()
    
    client = JointPositionControllerClient()
    
    try:
        # Wait a bit for connections to establish
        time.sleep(2.0)
        
        # Example usage sequence
        print("\n=== Joint Position Controller Demo ===")
        
        # 1. Move to home position
        print("\n1. Moving to home position...")
        client.move_to_home()
        time.sleep(6.0)  # Wait for movement to complete
        
        # 2. Move to custom position
        print("\n2. Moving to custom position...")
        client.move_to_custom_position()
        time.sleep(6.0)
        
        # 3. Change trajectory duration and move again
        print("\n3. Changing trajectory duration to 2 seconds...")
        client.change_trajectory_duration(2.0)
        client.move_to_home()
        time.sleep(3.0)
        
        # 4. Demonstrate sinusoidal motion
        print("\n4. Demonstrating sinusoidal motion...")
        client.perform_sinusoidal_motion()
        
        # 5. Demonstrate direct tracking
        print("\n5. Demonstrating direct tracking mode...")
        client.demonstrate_direct_tracking()
        
        # 6. Return to home
        print("\n6. Returning to home position...")
        client.move_to_home()
        time.sleep(6.0)
        
        print("\nDemo completed successfully!")
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
        client.emergency_stop()
    
    finally:
        client.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()