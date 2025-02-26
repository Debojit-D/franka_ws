#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import InteractiveMarkerFeedback

def move_y(delta_y=0.3):
    rospy.init_node("cartesian_y_motion", anonymous=True)

    pose_pub = rospy.Publisher("/cartesian_impedance_example_controller/equilibrium_pose", PoseStamped, queue_size=10)
    marker_pub = rospy.Publisher("/equilibrium_pose_marker/feedback", InteractiveMarkerFeedback, queue_size=10)

    rospy.loginfo("Waiting for current equilibrium pose...")
    current_pose = rospy.wait_for_message("/cartesian_impedance_example_controller/equilibrium_pose", PoseStamped)

    # Set target pose
    target_pose = PoseStamped()
    target_pose.header.frame_id = current_pose.header.frame_id
    target_pose.pose = current_pose.pose
    target_pose.pose.position.y += delta_y  # Move in Y direction

    rospy.loginfo(f"Moving {delta_y}m in Y direction...")

    # Update RViz marker
    marker_feedback = InteractiveMarkerFeedback()
    marker_feedback.header.frame_id = current_pose.header.frame_id
    marker_feedback.pose = target_pose.pose
    marker_feedback.event_type = InteractiveMarkerFeedback.POSE_UPDATE

    # Publish the pose update multiple times to ensure it registers
    rate = rospy.Rate(100)  # 100 Hz
    for _ in range(200):  # Publish for 2 seconds
        target_pose.header.stamp = rospy.Time.now()
        pose_pub.publish(target_pose)       # Move the robot
        marker_pub.publish(marker_feedback) # Update the visualization marker
        rate.sleep()

    rospy.loginfo("New pose set successfully!")

if __name__ == "__main__":
    try:
        move_y(0.3)  # Move +0.3m in Y
    except rospy.ROSInterruptException:
        pass
