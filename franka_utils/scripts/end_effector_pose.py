#!/usr/bin/env python3
import rospy
from franka_msgs.msg import FrankaState
from geometry_msgs.msg import Pose
import numpy as np
from scipy.spatial.transform import Rotation as R

def ee_state_cb(msg):
    """
    Convert Franka's 4×4 row‑major EE pose matrix (O_T_EE) to a Pose
    and publish it on /franka_end_eff_pose, keeping quaternion‑sign
    continuous across messages.
    """
    # --- Extract position ---------------------------------------------------
    O_T_EE = msg.O_T_EE                      # 16‑element flat list
    position = np.array(O_T_EE)[12:15]       # x, y, z

    # --- Extract orientation -----------------------------------------------
    R_mat = np.array(O_T_EE).reshape(4, 4, order='F')[:3, :3]
    quat = R.from_matrix(R_mat).as_quat()    # [x, y, z, w]

    # --- Keep quaternion sign continuous -----------------------------------
    if not hasattr(ee_state_cb, "prev_quat"):
        ee_state_cb.prev_quat = quat.copy()

    if np.dot(quat, ee_state_cb.prev_quat) < 0.0:
        quat *= -1.0                         # flip to same hemisphere
    ee_state_cb.prev_quat = quat

    # --- Re‑normalise (safety) ---------------------------------------------
    quat /= np.linalg.norm(quat)

    # --- Log & publish ------------------------------------------------------
    rospy.loginfo("EE pos  : [%.3f  %.3f  %.3f]", *position)
    rospy.loginfo("EE quat : [%.5f  %.5f  %.5f  %.5f]", *quat)

    pose_msg = Pose()
    pose_msg.position.x, pose_msg.position.y, pose_msg.position.z = position
    pose_msg.orientation.x, pose_msg.orientation.y, \
    pose_msg.orientation.z, pose_msg.orientation.w = quat
    ee_state_cb.pub.publish(pose_msg)

def main():
    rospy.init_node("ee_pose_listener", anonymous=True)
    ee_state_cb.pub = rospy.Publisher("/franka_end_eff_pose",
                                      Pose, queue_size=10)
    rospy.Subscriber("/franka_state_controller/franka_states",
                     FrankaState, ee_state_cb)
    rospy.spin()

if __name__ == "__main__":
    main()
