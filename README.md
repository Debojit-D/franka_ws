# **Franka ROS Installation Guide (Ubuntu 20.04, ROS Noetic)**
_Last Updated: **February 26, 2025**_  
📌 **Note:** There have been discrepancies in the official `franka_ros` documentation, especially regarding branch compatibility with `libfranka`. The `noetic-devel` branch is currently unreliable with `libfranka 0.15.0`, so we recommend using the **latest branch** instead.

---

## **1️⃣ Prerequisites**
Before proceeding, ensure you have the necessary dependencies installed:

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y build-essential cmake git libpoco-dev \
    libeigen3-dev libboost-all-dev libyaml-cpp-dev \
    ros-noetic-controller-manager ros-noetic-xacro \
    ros-noetic-joint-state-publisher ros-noetic-moveit \
    ros-noetic-kdl-parser
```

---

## **2️⃣ Install `libfranka` (Version 0.15.0)**
Ensure you have **libfranka 0.15.0** installed:

If not, please follow the link below:

https://github.com/frankaemika/libfranka

---

### **🚀 Build `franka_ros`**
Use `catkin build` instead:

```bash
catkin build --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DFranka_DIR:PATH=~/Debojit_WS/libfranka/build \
    -DBOOST_ROOT=/usr \
    -DBoost_NO_SYSTEM_PATHS=OFF \
    -DBoost_INCLUDE_DIR=/usr/include \
    -DBoost_LIBRARY_DIRS=/usr/lib/x86_64-linux-gnu \
    -DBoost_NO_BOOST_CMAKE=ON
```

---

## **5️⃣ Notes and Troubleshooting**
📌 **Ensure your Franka robot firmware is updated to at least version `5.7.2`.**  
📌 **Always check for the latest `franka_ros` updates** at:  
🔗 [Franka ROS Documentation](https://frankaemika.github.io/docs/installation_linux.html)  

If there are any future changes to the documentation, please update this guide accordingly. 🚀

---


rostopic pub -1 /franka_control/error_recovery/goal franka_msgs/ErrorRecoveryActionGoal "{}"