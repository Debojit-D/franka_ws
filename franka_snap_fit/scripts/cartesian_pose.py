#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import PoseStamped

def move_z(delta_z):
    rospy.init_node("cartesian_y_motion", anonymous=True)
    pub = rospy.Publisher("/cartesian_impedance_example_controller/equilibrium_pose", PoseStamped, queue_size=10)

    rospy.loginfo("Waiting for current equilibrium pose...")
    current_pose = rospy.wait_for_message("/cartesian_impedance_example_controller/equilibrium_pose", PoseStamped)

    # Set target pose
    target_pose = PoseStamped()
    target_pose.header.frame_id = current_pose.header.frame_id
    target_pose.pose = current_pose.pose
    target_pose.pose.position.z += delta_z  # Move in Y direction

    rospy.loginfo(f"Moving {delta_z}m in Y direction...")
    
    # Continuous publishing to maintain equilibrium
    rate = rospy.Rate(1000)  # 50Hz update rate
    while not rospy.is_shutdown():
        target_pose.header.stamp = rospy.Time.now()
        pub.publish(target_pose)
        rate.sleep()

if __name__ == "__main__":
    try:
        move_z(-0.105)  # Move +0.5m in Y
    except rospy.ROSInterruptException:
        pass
