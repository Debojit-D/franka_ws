#!/bin/bash

SESSION_NAME="state-machine"
SETUP_COMMANDS=(
  "source install/setup.bash"
  "source install/setup.bash"
  "source install/setup.bash"
  "source install/setup.bash"
  "source install/setup.bash"
  "source install/setup.bash"
  "source install/setup.bash"
  "source install/setup.bash"
)

COMMANDS=(
  "ros2 control load_controller --set-state active joint_trajectory_controller -c /fr3_left/controller_manager"
  "ros2 control load_controller --set-state active joint_trajectory_controller -c /fr3_right/controller_manager"
  "ros2 control load_controller --set-state active initial_state_controller -c /fr3_left/controller_manager"
  "ros2 control load_controller --set-state active initial_state_controller -c /fr3_right/controller_manager"
  "ros2 control switch_controllers --deactivate joint_trajectory_controller -c /fr3_left/controller_manager"
  "ros2 control switch_controllers --deactivate joint_trajectory_controller -c /fr3_right/controller_manager"
  "ros2 control load_controller --set-state active joint_impedance_controller -c /fr3_left/controller_manager"
  "ros2 control load_controller --set-state active joint_impedance_controller -c /fr3_right/controller_manager"
)

tmux new-session -d -s $SESSION_NAME

tmux split-window -h -t $SESSION_NAME:0
tmux split-window -h -t $SESSION_NAME:0
tmux split-window -h -t $SESSION_NAME:0

tmux select-layout even-horizontal 

tmux select-pane -t $SESSION_NAME:0.0
tmux split-window -v -t $SESSION_NAME:0

tmux select-pane -t $SESSION_NAME:0.2
tmux split-window -v -t $SESSION_NAME:0

tmux select-pane -t $SESSION_NAME:0.4
tmux split-window -v -t $SESSION_NAME:0

tmux select-pane -t $SESSION_NAME:0.6
tmux split-window -v -t $SESSION_NAME:0

for i in {0..7}; do
  tmux send-keys -t $SESSION_NAME:0.$i "${SETUP_COMMANDS[i]}" C-m
done

for i in {0..7}; do
  tmux send-keys -t $SESSION_NAME:0.$i "${COMMANDS[i]}" 
done

tmux attach -t $SESSION_NAME
