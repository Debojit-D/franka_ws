cmake_minimum_required(VERSION 3.5)
project(test_fr3_moveit_config)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch srdf rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
