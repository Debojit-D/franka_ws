cmake_minimum_required(VERSION 3.8)
project(fr3_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(teleop_interfaces REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(teleop_core REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(urdf REQUIRED)
find_package(sensor_msgs REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  ament_cmake
  rclcpp
  std_msgs
  Eigen3
  pluginlib
  realtime_tools
  teleop_interfaces
  tf2_eigen
  yaml-cpp
  teleop_core
  kdl_parser
  orocos_kdl
  urdf
  sensor_msgs
)

# Specify additional locations of header files
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# Install config files
install(DIRECTORY
  config launch
  DESTINATION share/${PROJECT_NAME}
)

#################################### Shared library for the dual group joint mapped exo planner #######################################
add_library(dual_group_joint_mapped_exo_planner SHARED
  src/dual_group_joint_mapped_exo_planner.cpp
)

ament_target_dependencies(dual_group_joint_mapped_exo_planner
  pluginlib
  rclcpp
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

install(
  TARGETS
  dual_group_joint_mapped_exo_planner
  DESTINATION lib
)

#################################### Shared library for the dual group joint exo planner #######################################
add_library(dual_group_joint_exo_planner SHARED
  src/dual_group_joint_exo_planner.cpp
)

ament_target_dependencies(dual_group_joint_exo_planner
  pluginlib
  rclcpp
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

install(
  TARGETS
  dual_group_joint_exo_planner
  DESTINATION lib
)

#################################### Shared library for the dual group joint meta planner #######################################
add_library(dual_group_joint_meta_planner SHARED
  src/dual_group_joint_meta_planner.cpp
)

ament_target_dependencies(dual_group_joint_meta_planner
  pluginlib
  rclcpp
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

install(
  TARGETS
  dual_group_joint_meta_planner
  DESTINATION lib
)

#################################### Shared library for the dual group cartesian exo planner####################################
add_library(dual_group_cartesian_exo_planner SHARED
  src/dual_group_cartesian_exo_planner.cpp
)
ament_target_dependencies(dual_group_cartesian_exo_planner
  pluginlib
  rclcpp
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

install(
  TARGETS
  dual_group_cartesian_exo_planner
  DESTINATION lib
)

#################################### Shared library for the dual group cartesian meta planner####################################
add_library(dual_group_cartesian_meta_planner SHARED
  src/dual_group_cartesian_meta_planner.cpp
)
ament_target_dependencies(dual_group_cartesian_meta_planner
  pluginlib
  rclcpp
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

install(
  TARGETS
  dual_group_cartesian_meta_planner
  DESTINATION lib
)

install(PROGRAMS
  scripts/rotation_mapping.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install include directories
install(
  DIRECTORY
    include/
  DESTINATION include
)

ament_export_include_directories(
  include
)
ament_export_libraries(
  dual_group_cartesian_exo_planner
  dual_group_cartesian_meta_planner
  dual_group_joint_exo_planner
  dual_group_joint_meta_planner
  dual_group_joint_mapped_exo_planner

)

pluginlib_export_plugin_description_file(teleop_core dual_group_cartesian_exo_planner.xml)
pluginlib_export_plugin_description_file(teleop_core dual_group_cartesian_meta_planner.xml)
pluginlib_export_plugin_description_file(teleop_core dual_group_joint_exo_planner.xml)
pluginlib_export_plugin_description_file(teleop_core dual_group_joint_meta_planner.xml)
pluginlib_export_plugin_description_file(teleop_core dual_group_joint_mapped_exo_planner.xml)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
