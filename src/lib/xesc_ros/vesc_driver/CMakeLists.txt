cmake_minimum_required(VERSION 3.16)
project(vesc_driver)

# ROS 2 (Jazzy) port of the xesc_mini driver — hardware-ladder step H2, h2-brief §2/§3.4.
# This file REPLACES the catkin one (cmake_minimum_required 2.8.3 at :1, -std=c++11 at :4,
# find_package(catkin …), catkin_package, and a library named the same as the package), so
# the diff is a rewrite rather than an edit: the four source files it built are unchanged in
# count and the library still has no node of its own (measured at the base: no `int main`
# anywhere in this package — the family's only entry point is
# ../xesc_driver/src/xesc_driver_node.cpp:16, which is the bench node).

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(xesc_interface REQUIRED)
find_package(xesc_msgs REQUIRED)
# The serial seam. This package no longer names `serial::Serial` at all — site 1 of the
# design's seven-site table is now an `ISerialPort&` — so `serial` is not a direct dependency
# here; it arrives through hwcomm_proxy's export.
find_package(hwcomm_proxy REQUIRED)
# boost::crc (vesc_packet.h:93) and boost::noncopyable. Jazzy's CMake config for Boost is not
# needed — headers only — so the tree's lighter form is used, as in ftc_local_planner:28.
find_package(Boost REQUIRED)

add_library(${PROJECT_NAME}
  src/vesc_driver.cpp
  src/vesc_interface.cpp
  src/vesc_packet.cpp
  src/vesc_packet_factory.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${Boost_INCLUDE_DIRS}
)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  xesc_interface
  xesc_msgs
  hwcomm_proxy
)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rclcpp xesc_interface xesc_msgs hwcomm_proxy)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # The five authored VESC scenarios plus the TX-cadence, publish-visibility and
  # delete-through-base cases — 8 cases, all driving the real driver classes over
  # `ReplayPort`. The fixtures are test data in this package (fixtures-doc §3 home rule), so
  # the test is told where they are at build time; they are not installed and not globbed.
  ament_add_gtest(vesc_scenario_test test/vesc_scenario_test.cpp)
  if(TARGET vesc_scenario_test)
    target_link_libraries(vesc_scenario_test ${PROJECT_NAME})
    ament_target_dependencies(vesc_scenario_test rclcpp xesc_interface xesc_msgs hwcomm_proxy)
    target_compile_definitions(vesc_scenario_test PRIVATE
      VESC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  endif()
endif()

ament_package()
