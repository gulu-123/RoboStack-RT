cmake_minimum_required(VERSION 3.16)
project(robostack_motor_sim VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(robostack_protocol REQUIRED)
find_package(robostack_rt_guard REQUIRED)
find_package(Threads REQUIRED)

set(strict_warnings -Wall -Wextra -Wpedantic -Werror)

add_library(robostack_motor_sim_lib STATIC
  src/motor_sim_core.cpp src/can_fd_socket.cpp src/rt_config.cpp
)
target_include_directories(robostack_motor_sim_lib PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_options(robostack_motor_sim_lib PRIVATE ${strict_warnings})
target_link_libraries(robostack_motor_sim_lib PUBLIC
  robostack_protocol::robostack_protocol Threads::Threads
)

add_executable(robostack_motor_sim src/main.cpp)
target_compile_options(robostack_motor_sim PRIVATE ${strict_warnings})
target_link_libraries(robostack_motor_sim PRIVATE robostack_motor_sim_lib robostack_rt_guard::headers)
install(TARGETS robostack_motor_sim RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_sim test/test_motor_sim.cpp)
  target_compile_options(test_motor_sim PRIVATE ${strict_warnings})
  target_link_libraries(test_motor_sim robostack_motor_sim_lib)

  ament_add_gtest(test_rt_config test/test_rt_config.cpp)
  target_compile_options(test_rt_config PRIVATE ${strict_warnings})
  target_link_libraries(test_rt_config robostack_motor_sim_lib)
endif()

ament_package()
