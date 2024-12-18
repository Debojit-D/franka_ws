## Operations on the arm so far

libfranka provides examples that cover all three combinations of motion generators and controllers as described in the franka_controls.md, all
of which we have tried and works.
The same example controllers have also been provided in franka_ros2, and work identical to libfranka, except joint_position_control. 
The libfranka example for this works fine, but the franka_ros2 controller puts the arm in a safety violation with the error message "reflex 
activated". This happens even after giving the same trajectory in both scripts and even after making the ros2 trajectory more conservative.
Have not figured out the fix for this yet, but we think its related to the collision paramters that are set manually in the script.

Cartesian control examples have been tested but we cannot visualize them in gazebo prior to running on hardware, so most likely we will be making our planners joint planners
