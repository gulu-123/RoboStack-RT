cmake_minimum_required(VERSION 3.16)
project(robostack_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config description launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
