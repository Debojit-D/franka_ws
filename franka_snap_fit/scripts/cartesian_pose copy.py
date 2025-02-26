#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import PoseStamped

def move_to_target_pose():
    rospy.init_node("cartesian_target_motion", anonymous=True)
    pub = rospy.Publisher("/cartesian_impedance_example_controller/equilibrium_pose", PoseStamped, queue_size=10)

    rospy.loginfo("Waiting for current equilibrium pose...")
    current_pose = rospy.wait_for_message("/cartesian_impedance_example_controller/equilibrium_pose", PoseStamped)
    
    # Define full target pose
    target_pose = PoseStamped()
    target_pose.header.frame_id = current_pose.header.frame_id  # Keep the same frame
    target_pose.pose.position.x = 0.4598916817883451
    target_pose.pose.position.y = 0.04538984257749524
    target_pose.pose.position.z = 0.01336064276445568

    target_pose.pose.orientation.x = 0.9996732319361225
    target_pose.pose.orientation.y = 0.0003754971407359441
    target_pose.pose.orientation.z = 0.025559425978960215
    target_pose.pose.orientation.w = 6.39993032577778e-05

    rospy.loginfo("Publishing target pose...")

    rate = rospy.Rate(1000)  # 100 Hz update rate
    while not rospy.is_shutdown():
        target_pose.header.stamp = rospy.Time.now()
        pub.publish(target_pose)
        rate.sleep()

if __name__ == "__main__":
    try:
        move_to_target_pose()
    except rospy.ROSInterruptException:
        pass
