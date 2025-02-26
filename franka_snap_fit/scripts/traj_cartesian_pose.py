#!/usr/bin/env python

import rospy
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker
from geometry_msgs.msg import Pose

def create_interactive_marker(server, marker_name, frame_id):
    int_marker = InteractiveMarker()
    int_marker.header.frame_id = frame_id
    int_marker.name = marker_name
    int_marker.description = "Trajectory Marker for Cartesian Impedance"
    int_marker.scale = 0.2  # Adjust as needed

    # Create a control that displays a sphere marker
    control = InteractiveMarkerControl()
    control.always_visible = True
    control.interaction_mode = InteractiveMarkerControl.NONE  # No direct user interaction

    marker = Marker()
    marker.type = Marker.SPHERE
    marker.scale.x = 0.05
    marker.scale.y = 0.05
    marker.scale.z = 0.05
    marker.color.r = 0.0
    marker.color.g = 1.0
    marker.color.b = 0.0
    marker.color.a = 1.0

    control.markers.append(marker)
    int_marker.controls.append(control)

    server.insert(int_marker)
    server.applyChanges()

def main():
    rospy.init_node('interactive_marker_trajectory')
    frame_id = "fr3_link0"
    marker_name = "equilibrium_pose"

    # Create an interactive marker server with the name that maps to your update topic.
    server = InteractiveMarkerServer("equilibrium_pose_marker")
    create_interactive_marker(server, marker_name, frame_id)

    rate = rospy.Rate(100)  # 100 Hz update rate
    start_time = rospy.Time.now().to_sec()

    # Trajectory parameters (cubic interpolation from y_start to y_end)
    duration = 5.0   # seconds
    y_start = 0.0
    y_end   = 0.1   # move 10 cm in y

    while not rospy.is_shutdown():
        elapsed = rospy.Time.now().to_sec() - start_time
        if elapsed > duration:
            elapsed = duration  # Hold final position after duration

        # Compute the cubic trajectory for the y coordinate:
        # y(t) = a0 + a2*t^2 + a3*t^3, with y(0)=y_start and y(duration)=y_end
        a0 = y_start
        a3 = 2.0 * (y_end - y_start) / (duration ** 3)
        a2 = -3.0 * (y_end - y_start) / (duration ** 2)
        y_val = a0 + a2 * (elapsed ** 2) + a3 * (elapsed ** 3)

        # Build the new pose for the marker
        new_pose = Pose()
        new_pose.position.x = 0.4
        new_pose.position.y = y_val
        new_pose.position.z = 0.2
        new_pose.orientation.x = 0.0
        new_pose.orientation.y = 0.0
        new_pose.orientation.z = 0.0
        new_pose.orientation.w = 1.0

        # Update the marker's pose on the server.
        server.setPose(marker_name, new_pose)
        server.applyChanges()

        rate.sleep()

if __name__ == '__main__':
    main()
