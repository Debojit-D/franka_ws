# FRANKA IIT GANDHINAGAR
This repository contains the ROS 2 launch files and controller configurations required to operate the Franka robotic arm in both simulation and real hardware.

## Simulation
To launch the robot in simulation, the launch argument `use_fake_hardware` must be set to `true`. In addition, 
the controller_name must be specified when launching the file, using the launch argument `controller_name`.

If you want to control the robot using joint torque control, navigate to the file
`franka_iitgn_bringup/config/franka_iitgn.config.yaml`.
In this file, setting `gazebo_effort` to `true` enables joint torque control. If you wish to use joint velocity 
control, set it to `false`. The controller will fail to load if this setting does not match the selected controller.

To change the configuration of the current controller or to add a new controller, navigate to
`franka_iitgn_bringup/config/gazebo_controllers.yaml` and modify the parameters. The changes will be reflected in the simulation.

```bash
ros2 launch franka_iitgn_bringup example_iitgn.launch.py controller_name:=joint_velocity_controller use_fake_hardware:=true
```

## Hardware
To launch the controllers and operate the real robot, set the launch argument `use_fake_hardware` to `false`.

To change the configuration of the current controller or to add a new controller, navigate to
`franka_iitgn_bringup/config/controllers.yaml` and modify the parameters. The changes will be reflected on the hardware.

```bash
ros2 launch franka_iitgn_bringup example_iitgn.launch.py controller_name:=joint_velocity_controller use_fake_hardware:=false
```
