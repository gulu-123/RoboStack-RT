cmake_minimum_required(VERSION 3.16)
project(robostack_hw_can VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(strict_warnings -Wall -Wextra -Wpedantic -Werror)

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(robostack_protocol REQUIRED)
find_package(robostack_rt_guard REQUIRED)

add_library(robostack_hw_can_core STATIC src/can_hw_core.cpp src/can_fd_socket.cpp src/tx_trace_logger.cpp)
set_target_properties(robostack_hw_can_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(robostack_hw_can_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_options(robostack_hw_can_core PRIVATE ${strict_warnings})
target_link_libraries(robostack_hw_can_core PUBLIC robostack_protocol::robostack_protocol Threads::Threads)

add_library(robostack_hw_can SHARED src/robostack_can_hardware.cpp)
target_include_directories(robostack_hw_can PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(robostack_hw_can PRIVATE ${strict_warnings})
target_link_libraries(robostack_hw_can
  PRIVATE robostack_hw_can_core
  PUBLIC
    robostack_rt_guard::headers
    hardware_interface::hardware_interface
    pluginlib::pluginlib
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    robostack_protocol::robostack_protocol
)

pluginlib_export_plugin_description_file(hardware_interface robostack_hw_can.xml)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS robostack_hw_can EXPORT export_robostack_hw_can LIBRARY DESTINATION lib)
ament_export_targets(export_robostack_hw_can HAS_LIBRARY_TARGET)
ament_export_dependencies(robostack_rt_guard hardware_interface pluginlib rclcpp rclcpp_lifecycle robostack_protocol)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_guard_positive test/test_guard_positive.cpp)
  target_compile_options(test_guard_positive PRIVATE ${strict_warnings})
  target_link_libraries(test_guard_positive robostack_hw_can_core robostack_rt_guard::headers)
  set_tests_properties(test_guard_positive PROPERTIES ENVIRONMENT
    "LD_PRELOAD=$<TARGET_FILE:robostack_rt_guard::robostack_rt_guard>")
  ament_add_gtest(test_spsc_ring_buffer test/test_spsc_ring_buffer.cpp)
  target_compile_options(test_spsc_ring_buffer PRIVATE ${strict_warnings})
  target_link_libraries(test_spsc_ring_buffer robostack_hw_can_core)
  ament_add_gtest(test_can_hw_core test/test_can_hw_core.cpp)
  target_compile_options(test_can_hw_core PRIVATE ${strict_warnings})
  target_link_libraries(test_can_hw_core robostack_hw_can_core)
endif()

ament_package()
