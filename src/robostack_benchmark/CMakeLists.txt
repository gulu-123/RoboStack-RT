cmake_minimum_required(VERSION 3.16)
project(robostack_benchmark LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(strict_warnings -Wall -Wextra -Wpedantic -Werror)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(jitter_stats STATIC src/jitter_stats.cpp)
target_include_directories(jitter_stats PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_options(jitter_stats PRIVATE ${strict_warnings})

add_executable(vcan_jitter_probe src/vcan_jitter_probe.cpp)
target_link_libraries(vcan_jitter_probe PRIVATE jitter_stats)
target_compile_options(vcan_jitter_probe PRIVATE ${strict_warnings})
install(TARGETS vcan_jitter_probe RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/run_jitter_benchmark.py DESTINATION lib/${PROJECT_NAME})

foreach(node IN ITEMS rmw_pub_node rmw_sub_node)
  add_executable(${node} src/${node}.cpp)
  target_compile_options(${node} PRIVATE ${strict_warnings})
  ament_target_dependencies(${node} rclcpp std_msgs)
  install(TARGETS ${node} RUNTIME DESTINATION lib/${PROJECT_NAME})
endforeach()
install(PROGRAMS scripts/run_rmw_benchmark.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_jitter_stats test/test_jitter_stats.cpp)
  target_link_libraries(test_jitter_stats jitter_stats)
  target_compile_options(test_jitter_stats PRIVATE ${strict_warnings})
endif()

ament_package()
