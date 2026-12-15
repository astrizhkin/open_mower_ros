cmake_minimum_required(VERSION 3.8)
project(range_sensor_layer)

# ROS 2 (Jazzy) / nav2 1.3.14 build. This package was catkin + costmap_2d on the ROS 1
# line and was excluded from the build by a COLCON_IGNORE marker; the marker was removed
# in the same commit as this file — at the time by the tree-derived generator
# (docker/gen-colcon-ignore.sh, retired 2026-12-15 by owner ruling, board task-139), which
# kept the marker set a property of the tree; today a stale marker against an ament package
# is caught as an EXCLUSION CONFLICT by tools/package_state.py check.
#
# No dual-compat conditional anywhere in this package (TEAM.md §7.1.1): the ROS 1 form
# is the baseline line's, and it is not carried here.

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/range_sensor_layer.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(${PROJECT_NAME}
  angles
  geometry_msgs
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

# Registers costmap_plugins.xml under the nav2_costmap_2d plugin group and installs the
# XML into the package share dir. This is the line that makes the class loadable: the
# ROS 1 manifest registered it under <export><costmap_2d .../></export> with
# base_class_type="costmap_2d::Layer", which nav2's loader never sees.
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  PROGRAMS scripts/send_message.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  angles
  geometry_msgs
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

ament_package()
