cmake_minimum_required(VERSION 3.16)
project(contact_sensor_layer)

# ROS 2 (Jazzy) build. Until task-193 this package was INTERFACES ONLY: the costmap
# plugin targets were not declared, because the host they plug into had no Jazzy
# equivalent in this tree. They are declared now, on nav2 1.3.14's
# nav2_costmap_2d::CostmapLayer, and the interfaces half is unchanged — same message,
# same names, same wire type (that is the whole reason the interfaces were built in the
# first place: the sim comms node publishes mower/bumper with contact_sensor_layer/msg/Contact).
#
# generate_dynamic_reconfigure_options(cfg/ContactSensorLayer.cfg) stays REMOVED, not
# commented out: dynamic_reconfigure has no Jazzy release and the replacement mechanism
# is a settled decision (plan §4b) — the layer declares its parameters on the node that
# owns the costmap. The .cfg stays in the tree as the record of the parameter set.
#
# No dual-compat conditional anywhere (TEAM.md §7.1.1).

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# The one interface this package generates. Field names unchanged (plan §2g).
rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/Contact.msg"
        DEPENDENCIES std_msgs geometry_msgs
)

find_package(angles REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# NOT named after the package: rosidl_generate_interfaces(${PROJECT_NAME}) already owns a
# target called contact_sensor_layer, and CMake refuses to link or install that UTILITY
# target. The library name is what costmap_plugins.xml must name. Same trap
# ftc_local_planner documents for ftc_nav2_plugins.
add_library(contact_sensor_layer_plugins SHARED
  src/contact_sensor_layer.cpp
)
target_include_directories(contact_sensor_layer_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(contact_sensor_layer_plugins
  angles
  geometry_msgs
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2
  tf2_geometry_msgs
  tf2_ros
)

# Linking the generated C++ typesupport is what orders this library after the interface
# generator: Jazzy's rosidl does not create a `<pkg>__generate_messages_target`, so the
# typesupport target is the dependency.
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(contact_sensor_layer_plugins "${cpp_typesupport_target}")

# Registers costmap_plugins.xml under the nav2_costmap_2d plugin group and installs the
# XML into the package share dir. The ROS 1 manifest registered the plugin under
# <export><costmap_2d .../></export> with base_class_type="costmap_2d::Layer", which is
# invisible to nav2's loader — the reason a built layer still could not be loaded.
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

install(
  TARGETS contact_sensor_layer_plugins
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
ament_export_libraries(contact_sensor_layer_plugins)
ament_export_dependencies(
  angles
  geometry_msgs
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2
  tf2_geometry_msgs
  tf2_ros
)
ament_export_dependencies(rosidl_default_runtime)

ament_package()
