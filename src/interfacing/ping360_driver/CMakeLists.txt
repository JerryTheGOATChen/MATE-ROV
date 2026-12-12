# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
cmake_minimum_required(VERSION 3.8)
project(ping360_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(marine_acoustic_msgs REQUIRED)

add_library(ping360_component SHARED
  src/conversions.cpp
  src/fake_ping360.cpp
  src/ping360_node.cpp
  src/ping360_messages.cpp
  src/ping_protocol.cpp
  src/ping360.cpp
)

target_include_directories(ping360_component
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(ping360_component
  PUBLIC
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    ${marine_acoustic_msgs_TARGETS}
  PRIVATE
    rclcpp_components::component
)

rclcpp_components_register_node(
  ping360_component
  PLUGIN "ping360_driver::Ping360Node"
  EXECUTABLE ping360_node
)

install(
  TARGETS ping360_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(wato_test REQUIRED)
  find_package(lifecycle_msgs REQUIRED)

  add_wato_test(test_conversions test/test_conversions.cpp LIBRARIES ping360_component)
  add_wato_test(test_fake_ping360 test/test_fake_ping360.cpp LIBRARIES ping360_component)
  add_wato_test(test_ping_360_node test/test_ping_360_node.cpp
    LIBRARIES ping360_component ${lifecycle_msgs_TARGETS}
  )
  add_wato_test(test_ping360_messages test/test_ping360_messages.cpp LIBRARIES ping360_component)
  add_wato_test(test_ping360 test/test_ping360.cpp LIBRARIES ping360_component)
endif()

ament_package()
