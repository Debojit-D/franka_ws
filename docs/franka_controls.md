## What we understand about controlling FR 3 so far

All implementations for oprating franka arms are built on libfranka, be it franka_ros2, droid, polymetis, etc. ``libfranka`` allows for various configurations to operate the arm.
These are primarily built on the control method provisions of franka::Robot.

To undertsand franka robot builds its control provisions on two primary pillars:
***Motion Generators*** and ***Controllers***
![alt text](https://frankaemika.github.io/docs/_images/rt-interfaces.png)
### Motion Generators 

Motion Generators define a robot's motion in joint or Cartesian space. The provided interfaces under libfranka are joint position, joint velocity, cartessian pose, and cartesian velocity

### Controllers

libfranka provides three controllers:
External controller, where you can calculate torques yourself and send 
Internal Joint impedance controller 
Internal Cartesian impedance controller

robot.control allows three configurations to operate the robot:
- only a motion generator and therefore use one of the two internal controllers to follow the commanded motion
- only an external controller and ignore any motion generator signals, i.e. torque control only
- a motion generator and an external controller to use the inverse kinematics of Control in your external controller

![alt text](https://frankaemika.github.io/docs/_images/rt-loop.png)


### franka_ros2
This implementation does not robot_control. Instead it uses active control, because of threading issues. Robot control implements multithreading, which causes issues. Will update with exact issue, have to go through robot.cpp properly.
### polymetis
This is used by droid. It only allows for external torque control. They have implemented their own kinematics and controllers for cartesian and joint spaces and only send direct torque commands. Their knematics is a torch-wrapper on pinocchio called torchcontrol.
