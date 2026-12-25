cmake_minimum_required(VERSION 3.16)
project(robostack_bringup)

find_package(ament_cmake REQUIRED)
if(CMAKE_CXX_CLANG_TIDY)
  message(STATUS "Bringup installs launch and configuration files only, no C++ targets for clang-tidy")
endif()

install(DIRECTORY config description launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
