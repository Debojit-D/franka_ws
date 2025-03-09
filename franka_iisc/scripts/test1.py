#!/usr/bin/env python
import rospy
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

class JointMover:
    def __init__(self):
        rospy.init_node('joint_position_publisher', anonymous=True)
        self.pub = rospy.Publisher('/joint_position_controller/command', Float64MultiArray, queue_size=1, latch=True)
        self.current_positions = None

        # Subscribe to joint states
        rospy.Subscriber('/joint_states', JointState, self.joint_state_callback)
        rospy.loginfo("Waiting for initial joint states...")
        rospy.wait_for_message('/joint_states', JointState)  # Block until first message
        rospy.loginfo("Received initial joint states!")

    def joint_state_callback(self, msg):
        """ Store only the first 7 joint positions """
        if len(msg.position) >= 7:
            self.current_positions = list(msg.position[:7])

    def move_base_once(self, target_base_position=0.01):
        """ Read joint states and publish the modified command once """
        if self.current_positions is None:
            rospy.logerr("No joint state received, cannot execute motion.")
            return

        # Prepare command (only update base joint)
        command = self.current_positions[:]
        command[0] = target_base_position  # Modify base joint only

        msg = Float64MultiArray(data=command)
        rospy.loginfo(f"Publishing target joint position: {msg.data}")

        # **Publish only ONCE with latch=True**
        self.pub.publish(msg)
        
        rospy.loginfo("Command sent successfully. Holding final position.")
        rospy.sleep(1)  # Short delay to let robot settle

if __name__ == '__main__':
    try:
        mover = JointMover()
        mover.move_base_once(target_base_position=0.01)
    except rospy.ROSInterruptException:
        pass
