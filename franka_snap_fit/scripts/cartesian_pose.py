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
    target_pose.pose.position.x = 0.3016502857208252
    target_pose.pose.position.y = -0.10496252775192261
    target_pose.pose.position.z = 0.3331867933273315

    target_pose.pose.orientation.x = 0.9992556571960449
    target_pose.pose.orientation.y = -0.019050531089305878
    target_pose.pose.orientation.z = 0.016869446262717247
    target_pose.pose.orientation.w = 0.02899717539548874

    rospy.loginfo("Publishing target pose...")

    rate = rospy.Rate(100)  # 100 Hz update rate
    while not rospy.is_shutdown():
        target_pose.header.stamp = rospy.Time.now()
        pub.publish(target_pose)
        rate.sleep()

if __name__ == "__main__":
    try:
        move_to_target_pose()
    except rospy.ROSInterruptException:
        pass
