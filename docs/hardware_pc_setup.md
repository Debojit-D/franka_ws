# Installation for Robot PC

## Setting up the real-time kernel

In order to control your robot using libfranka, the controller program on the workstation PC must run with real-time priority under a PREEMPT_RT kernel. Follow these steps to set up the real-time kernel on your Ubuntu 22 system.

Installing necessary dependencies
```
sudo apt-get install build-essential bc curl ca-certificates gnupg2 libssl-dev lsb-release libelf-dev bison flex dwarves zstd libncurses-dev

```
Set up your Ubuntu Pro personal-use account. This grants usage of the real-time kernel on 5 different systems. Once this is done run the following commands to activate the real time kernel, using the credentials of the 
```
pro attach
pro enable realtime-kernel
```
Reboot the system and run the following command to verify that the realtime kernel is running 
```
uname -r
```
After the PREEMPT_RT kernel is installed and running, add a group named realtime and add the user controlling your robot to this group:
```
sudo addgroup realtime
sudo usermod -a -G realtime $(whoami)
```
Afterwards, add the following limits to the realtime group in /etc/security/limits.conf:
```
@realtime soft rtprio 99
@realtime soft priority 99
@realtime soft memlock 102400
@realtime hard rtprio 99
@realtime hard priority 99
@realtime hard memlock 102400
```
Log out & log in again for these limits to be applied

## libfranka setup

Installing dependencies
```
sudo apt-get update
sudo apt-get install -y \
    build-essential \
    cmake \
    git \
    libpoco-dev \
    libeigen3-dev \
    dpkg
```
We are using libfranka version > 1.14.0, and thherefore require pinocchio to be installed. This can be done via the following steps
```
sudo apt install -qqy lsb-release curl
sudo mkdir -p /etc/apt/keyrings
curl http://robotpkg.openrobots.org/packages/debian/robotpkg.asc \
     | sudo tee /etc/apt/keyrings/robotpkg.asc
echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/robotpkg.asc] http://robotpkg.openrobots.org/packages/debian/pub $(lsb_release -cs) robotpkg" \
     | sudo tee /etc/apt/sources.list.d/robotpkg.list
sudo apt update
sudo apt install -qqy robotpkg-py3*-pinocchio
```
At this stage pinocchio should be installed, we need to configure environment variables. Add the following commands to your ~/.bashrc :
```
export PATH=/opt/openrobots/bin:$PATH
export PKG_CONFIG_PATH=/opt/openrobots/lib/pkgconfig:$PKG_CONFIG_PATH
export LD_LIBRARY_PATH=/opt/openrobots/lib:$LD_LIBRARY_PATH
export PYTHONPATH=/opt/openrobots/lib/python3.10/site-packages:$PYTHONPATH # Adapt your desired python version here
export CMAKE_PREFIX_PATH=/opt/openrobots:$CMAKE_PREFIX_PATH
```
Building \& installing libfranka from source:
Before building and installing from source, please uninstall existing installations of libfranka to avoid conflicts:
```
sudo apt remove "*libfranka*"
```
Now we clone the repository and build
```
# Clone the repository
git clone --recursive https://github.com/frankaemika/libfranka.git
cd libfranka

#this is the version we are currently running, compatible with our robot version(8)
git checkout 0.14.1

# Update submodules
git submodule update

# Create a build directory and navigate to it
mkdir build
cd build

# You may encounter problems during the cmake configure process
# without first setting:
export CMAKE_PREFIX_PATH=/opt/openrobots/lib/cmake  # for pinocchio, etc...
# or as a parameter to cmake explicitely.

# Configure the project and build
cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF [-DCMAKE_PREFIX_PATH=/opt/openrobots/lib/cmake] ..
cmake --build .
```

## Network setup

We need to configure a static ip to the control of the arm and have a dedicated wired connection profile for this. This has to be done while connected to the ethernet of the arm, via the Desk.
While connected to the arm, enter the following into your browser:
```
robot.franka.de
```
This launches a web app that allows you to configure the Control's IP <fci-ip>. Once this is done move on the next section. This involves synchronization of the franka world account with your robot. The steps on the screen are self explanatory to complete these sections and register your robot with the franka world account. 
We are currently using Ravi sir's account and these arms have been granted licenses linked to this.

At this point we switch the ethernet port from the arm to the control, and the corresponding wirde connection profile, and enter the <fci-ip> in the browser, this should launch the desk interface.
The first time you are doing this, you will need to validate some safety rules in Watchman, as a user with the role of Safety Operator. Once this is done u can switch to your admin user. 
Here, we need to first unlock the brakes, and then activate FCI. Once this is done the lights should go green, indicating we are ready to control it via the FCI.

Run a ping test
```
ping <fci-ip>
```

## Testing libfranka 

To verify that all the steps till now have been completed succesfully, we can run certain tests provided by libfranka. **In all these tests, keep the emergency-stop handy without fail**

```
cd
cd libfranka/build
```
To check robot_state data:
```
./examples/echo_robot_state <fci-ip>
```
To test basic movement and communication:
```
./examples/communication_test <fci-ip>
```

## franka_ros2 installation

Installing required packages
```
sudo apt install -y \
ros-humble-ament-cmake \
ros-humble-ament-cmake-clang-format \
ros-humble-angles \
ros-humble-ros2-controllers \
ros-humble-ros2-control \
ros-humble-ros2-control-test-assets \
ros-humble-controller-manager \
ros-humble-control-msgs \
ros-humble-control-toolbox \
ros-humble-generate-parameter-library \
ros-humble-joint-state-publisher \
ros-humble-joint-state-publisher-gui \
ros-humble-moveit \
ros-humble-pinocchio \
ros-humble-realtime-tools \
ros-humble-xacro \
ros-humble-hardware-interface \
 ros-humble-ros-gz \
python3-colcon-common-extensions
```

Cloning and Building franka_ros2
```
mkdir -p ~/franka_ros2_ws/src
 source /opt/ros/humble/setup.bash
 cd ~/franka_ros2_ws 
 git clone https://github.com/frankaemika/franka_ros2.git src/franka_ros2 
 git clone https://github.com/frankaemika/franka_description.git src/franka_description 
 colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release 
 source install/setup.sh

```
One issue we ran into here is that libfranka could nor be found. If you face that issue try the following build command instead :
```
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DFranka_DIR:PATH=/path/to/libfranka/build
```

To test your installation, run the following :
```
ros2 launch franka_moveit_config moveit.launch.py robot_ip:=dont-care use_fake_hardware:=true
```
