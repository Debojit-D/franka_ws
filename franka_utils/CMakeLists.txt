cmake_minimum_required(VERSION 3.0.2)
project(franka_utils)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  rospy
  std_msgs
)

catkin_package()

## Include catkin include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
)

## Mark Python scripts as executables and install them
catkin_install_python(PROGRAMS
  scripts/end_effector_pose.py
  scripts/wait_and_run_ee_pose.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
