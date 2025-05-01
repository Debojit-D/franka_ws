#!/usr/bin/env python3
import rospy
from franka_msgs.msg import FrankaState
from geometry_msgs.msg import Pose
import numpy as np
from scipy.spatial.transform import Rotation as R

pub = None  # Global publisher handle

def callback(msg):
    global pub
    O_T_EE = msg.O_T_EE  # 4x4 row-major matrix (flat 16 elements)
    position = [O_T_EE[12], O_T_EE[13], O_T_EE[14]]  # Translation part

    # Extract rotation matrix (3x3)
    R_mat = np.array(O_T_EE).reshape(4, 4)[:3, :3]
    quat = R.from_matrix(R_mat).as_quat()  # [x, y, z, w]

    # Log info
    rospy.loginfo("End-Effector Position: x=%.3f y=%.3f z=%.3f", *position)
    rospy.loginfo("End-Effector Orientation (quaternion): x=%.5f y=%.5f z=%.5f w=%.5f", *quat)

    # Publish Pose
    pose_msg = Pose()
    pose_msg.position.x = position[0]
    pose_msg.position.y = position[1]
    pose_msg.position.z = position[2]
    pose_msg.orientation.x = quat[0]
    pose_msg.orientation.y = quat[1]
    pose_msg.orientation.z = quat[2]
    pose_msg.orientation.w = quat[3]
    pub.publish(pose_msg)

def listener():
    global pub
    rospy.init_node('ee_pose_listener', anonymous=True)
    pub = rospy.Publisher("/franka_end_eff_pose", Pose, queue_size=10)
    rospy.Subscriber("/franka_state_controller/franka_states", FrankaState, callback)
    rospy.spin()

if __name__ == '__main__':
    listener()
