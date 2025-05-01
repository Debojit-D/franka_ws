#!/bin/bash

# Wait until the topic /franka_state_controller/franka_states becomes available
echo "[wait_and_run_ee_pose.sh] Waiting for /franka_state_controller/franka_states to be available..."
until rostopic info /franka_state_controller/franka_states | grep -q "Type:"; do
  sleep 2
done

# Run the end_effector_pose.py script using ROS Python
echo "[wait_and_run_ee_pose.sh] Topic available. Launching end_effector_pose.py..."
exec python3 "$(rospack find franka_utils)/scripts/end_effector_pose.py"
