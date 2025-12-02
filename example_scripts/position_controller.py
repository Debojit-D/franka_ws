import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import time

class SinusoidalCommander(Node):
    def __init__(self):
        super().__init__('sinusoidal_commander')
        
        # Publisher for joint commands
        self.pub = self.create_publisher(JointState, '/impedance_command_joint', 10)
        
        # Subscriber to get current joint states
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/NS_1/joint_states',  # Standard joint state topic
            self.joint_state_callback,
            10
        )
        
        # Timer for publishing commands at 100 Hz
        self.timer = self.create_timer(0.001, self.publish_command)  # 1000 Hz = 0.001s

        # Initialize variables
        self.current_positions = [0.0] * 7  # Default positions
        self.joint_names = []  # Will be populated from incoming joint states
        self.joint_states_received = False
        self.start_time = time.time()
        
        # Sinusoidal parameters
        self.amplitude = 0.3
        self.frequency = 0.2
        self.base_position_joint4 = 0  # Will be set from current position
        
        self.get_logger().info('Sinusoidal Commander Node Started')
        self.get_logger().info('Waiting for joint states...')
        
    def joint_state_callback(self, msg):
        """Callback to receive current joint states"""
        if len(msg.position) >= 7 and len(msg.name) >= 7:
            # Create pairs of (name, position) and sort by name
            joint_data = list(zip(msg.name[:7], msg.position[:7]))
            joint_data.sort(key=lambda x: x[0])  # Sort by joint name (ascending)
            
            # Extract sorted names and positions
            self.joint_names = [name for name, _ in joint_data]
            self.current_positions = [pos for _, pos in joint_data]
            
            if not self.joint_states_received:
                self.base_position_joint4 = self.current_positions[3]  # Joint 4 (index 3)
                print(self.current_positions[0], self.current_positions[1], self.current_positions[2], 
                      self.current_positions[3], self.current_positions[4], self.current_positions[5], 
                      self.current_positions[6])
                self.joint_states_received = True
                self.get_logger().info(f'Joint states received. Base position for joint 4: {self.base_position_joint4:.3f}')
                self.get_logger().info(f'Sorted joint names: {self.joint_names}')
                self.get_logger().info(f'Corresponding positions: {self.current_positions}')
    
    def publish_command(self):
        """Publish sinusoidal command for joint 4 only"""
        if not self.joint_states_received or len(self.joint_names) < 7:
            return
        
        # Calculate time since start
        t = time.time() - self.start_time
        
        # Create message
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        
        # Set joint names (CRITICAL: This prevents faults)
        msg.name = self.joint_names
        
        # Set positions (copy current positions)
        msg.position = self.current_positions.copy()
        
        # Apply sinusoidal motion to joint 4 (index 3)
        msg.position[3] = self.base_position_joint4 + self.amplitude * np.sin(2 * np.pi * self.frequency * t)
        
        # Set velocities (zero for all except joint 4)
        msg.velocity = [0.0] * 7
        msg.velocity[3] = self.amplitude * 2 * np.pi * self.frequency * np.cos(2 * np.pi * self.frequency * t)
        
        # Set accelerations (zero for all except joint 4)
        msg.effort = [0.0] * 7
        msg.effort[3] = -self.amplitude * (2 * np.pi * self.frequency)**2 * np.sin(2 * np.pi * self.frequency * t)
        
        # Publish the message
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    
    node = SinusoidalCommander()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()