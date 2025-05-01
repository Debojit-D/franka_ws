cmake_minimum_required(VERSION 3.4)
project(franka_iisc)

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  controller_interface
  franka_hw
  franka_gripper
  hardware_interface
  pluginlib
  realtime_tools
  roscpp
  urdf
  visualization_msgs
  franka_example_controllers  # ✅ Add this line
)

find_package(Eigen3 REQUIRED)
find_package(Franka 0.9.0 QUIET)
if(NOT Franka_FOUND)
  find_package(Franka 0.8.0 REQUIRED)
endif()

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES franka_iisc
  CATKIN_DEPENDS
    controller_interface
    franka_hw
    franka_gripper
    hardware_interface
    pluginlib
    realtime_tools
    roscpp
    urdf
    visualization_msgs
  DEPENDS Franka
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Franka_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

## Add library for joint position controller
add_library(joint_position_controller
  src/joint_position_controller.cpp
  src/joint_impedance_controller.cpp
  src/joint_velocity_controller.cpp
)

add_dependencies(joint_position_controller
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(joint_position_controller PUBLIC
  ${Franka_LIBRARIES}
  ${catkin_LIBRARIES}
)

## Install rules
install(TARGETS joint_position_controller
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES franka_iisc_plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

