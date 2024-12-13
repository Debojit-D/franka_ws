# fr3_ros2

Codebase for franka to handle ros2 packages and applications for bimanipulation, teleoperation, policy deployment in ROS2



## Installation for Dev system (User PC's not the one connected to h/w)

Assuming that this system will be running on ROS2 Humble on Ubuntu 22. Add yourself to the organisation of NavIQ Labs.

ROS2 Installation URL: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html

Setup libfranka (RT Kernel not needed for User PC's). Make sure version is " Enter here", and also source installation is done
```
https://github.com/frankaemika/libfranka

```

In your Home directory, 
```
mkdir -p franka_ros2_ws/src
cd franka_ros2_ws/src

git clone https://github.com/NavIQLabs/fr3_ros2.git -b dev --recursive ./
```

Then to update the dependencies, run:
```
cd franka_ros2_ws/

sudo rosdep init
rosdep update

rosdep install --from-paths src -y --ignore-src
```

After dependencies are installed, make sure you have base env (no conda and franka_ros2 core packages installation is followed):

```
 colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release 
 
```

This will install QPOASES through the vendor. Then run:
```
colcon build
source install/local_setup.bash
```

**Note: If you have Zsh then you'll have to source local_setup.zsh**
## Running the Controllers, simulation, and teleop

After that you can Run the simulation and controllers (takes arguments robot_name and debug): (!! keep foot sensor false for sim)

```
ros2 launch bringup_controllers controllers_sim.launch.py robot_name:=go1 debug:=false foot_sensor:=false
```
In a New tab, source the workspace and run:

```
ros2 run gazebo_ros2_control set_model_configuration_node --ros-args -p robot_name:=go1
```

In a New tab, once the simulation has loaded the robot in init pose, source the workspace and run:

```
ros2 run state_machine state_machine_node
```

In a New tab, source the workspace and run:
```
ros2 run teleop key_interface_node
```