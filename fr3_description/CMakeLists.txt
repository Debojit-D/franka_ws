cmake_minimum_required(VERSION 3.5)
project(fr3_description)
find_package(ament_cmake REQUIRED)

# Install launch files.
install(DIRECTORY
  launch robots end_effectors meshes rviz 
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
