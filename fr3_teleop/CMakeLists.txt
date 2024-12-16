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
)


# Specify additional locations of header files
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# # Add dependencies
# ament_target_dependencies(${PROJECT_NAME}
#   rclcpp
#   std_msgs
#   ${THIS_PACKAGE_INCLUDE_DEPENDS}
# )

# Install config files
install(DIRECTORY
  config launch
  DESTINATION share/${PROJECT_NAME}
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
install(
  DIRECTORY
    include
  DESTINATION include
)

ament_export_include_directories(
  include
)
ament_export_libraries(
  dual_group_cartesian_exo_planner
)

pluginlib_export_plugin_description_file(teleop_core dual_group_cartesian_exo_planner.xml)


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
install(
  DIRECTORY
    include
  DESTINATION include
)

ament_export_include_directories(
  include
)
ament_export_libraries(
  dual_group_cartesian_meta_planner
)

pluginlib_export_plugin_description_file(teleop_core dual_group_cartesian_meta_planner.xml)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
