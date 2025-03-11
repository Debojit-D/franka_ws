cmake_minimum_required(VERSION 3.8)
project(fr3_iitgn_controllers)

# Require C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(franka_hardware REQUIRED)
find_package(Eigen3 REQUIRED)

# Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# Create controller library
add_library(joint_impedance_example_controller SHARED
  src/joint_impedance_example_controller.cpp
)

# Link dependencies
ament_target_dependencies(joint_impedance_example_controller
  controller_interface
  hardware_interface
  rclcpp
  sensor_msgs
  franka_hardware
  Eigen3
)

# Export as plugin
pluginlib_export_plugin_description_file(
  controller_interface franka_example_controllers.xml
)

# Install headers
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# Install libraries
install(TARGETS joint_impedance_example_controller
  DESTINATION lib
)

# Install config and launch files
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
)

# Dependencies for downstream packages
ament_export_include_directories(include)
ament_export_libraries(joint_impedance_example_controller)
ament_export_dependencies(
  controller_interface
  hardware_interface
  sensor_msgs
  franka_hardware
  Eigen3
)

# Linters and checks
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
