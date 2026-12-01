cmake_minimum_required(VERSION 3.16)
project(robostack_protocol VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

add_library(robostack_protocol STATIC src/crc32.cpp src/codec.cpp)
set_target_properties(robostack_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(robostack_protocol PUBLIC cxx_std_17)
target_compile_options(robostack_protocol PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_include_directories(robostack_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS robostack_protocol EXPORT export_robostack_protocol ARCHIVE DESTINATION lib)
ament_export_targets(export_robostack_protocol HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_codec test/test_codec.cpp)
  target_link_libraries(test_codec robostack_protocol)
  target_compile_options(test_codec PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

ament_package()
