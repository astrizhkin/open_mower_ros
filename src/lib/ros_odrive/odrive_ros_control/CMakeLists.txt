cmake_minimum_required(VERSION 3.16)
project(odrive_ros_control)

# ROS 2 (Jazzy) port of the ODrive ros_control package — hardware-ladder §5 step H3, brief
# h3-brief-2026-12-08.md §2/§3.1. This file REPLACES the catkin one (cmake_minimum 3.0.2,
# catkin_package with an INCLUDE_DIRS/CATKIN_DEPENDS export, and two targets each of which
# re-compiled the same two `odrive_base` sources — README.md:205 records that duplication as it
# was).
#
# cmake_minimum 3.16 per the H1 erratum: the floor the already-merged xesc packages build under.
# C++20 for the same reason `odrive_can` uses it — the ROS 2 original at 6386bf7 asked for
# cxx_std_20 and the vendored `odrive_base` transport uses C++20 designated initialisers, which
# -Wpedantic reports at any earlier standard.

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_manager REQUIRED)
find_package(pluginlib REQUIRED)
find_package(odrive_can REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# The one service this package owns. Listed explicitly, not globbed (the xesc_msgs pattern): a
# dropped file disappears from the generated package and only bites the caller.
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SDO.srv"
)

# The plugin. Class-loader name and library name are the ones this package has always shipped
# (`odrive_hardware_interface.xml:1-2` at base) — the description files reference them.
add_library(odrive_ros_control_plugin SHARED
  src/odrive_hardware_interface.cpp
  ../odrive_base/src/epoll_event_loop.cpp
  ../odrive_base/src/socket_can.cpp
)
target_include_directories(odrive_ros_control_plugin PRIVATE
  include
  ../odrive_base/include
  "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp"
)
ament_target_dependencies(odrive_ros_control_plugin
  rclcpp
  hardware_interface
  pluginlib
  odrive_can
)
rosidl_get_typesupport_target(odrive_ros_control_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(odrive_ros_control_plugin "${odrive_ros_control_typesupport_target}")
add_dependencies(odrive_ros_control_plugin ${PROJECT_NAME}__rosidl_typesupport_cpp)

pluginlib_export_plugin_description_file(hardware_interface odrive_hardware_interface.xml)

install(TARGETS odrive_ros_control_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# The executable. It contains no hardware class: the component is loaded by the class name in the
# robot description (the ROS 1 host linked the class statically instead — README.md:22-34).
add_executable(odrive_ros_control_node
  src/main.cpp
)
ament_target_dependencies(odrive_ros_control_node
  rclcpp
  controller_manager
  hardware_interface
  lifecycle_msgs
  ament_index_cpp
)

install(TARGETS odrive_ros_control_node
  DESTINATION lib/${PROJECT_NAME}
)

# The robot descriptions (brief §5: the 4-joint ODrive description is new scope, and the mock twin
# is what the tier-2 gate runs). Installed, because the executable's default is a share path —
# `ament_index_cpp::get_package_share_directory("odrive_ros_control") + "/description/…"` in
# src/main.cpp.
install(DIRECTORY description/
  DESTINATION share/${PROJECT_NAME}/description
)

# The authored CAN records ride the package (brief §4, D3: product-owned test data), and the
# tier-3 binary reads them from the install space. They are input data, not built artifacts.
install(DIRECTORY test/data/
  DESTINATION share/${PROJECT_NAME}/test/data
)

if(BUILD_TESTING)
  # L-C gate for H3 (brief §4): in-process, no CAN link and no graph. One target exercises the
  # plugin's own decode/dispatch half and the shipped descriptions through the 4.50.0 component
  # parser; the second one deliberately does NOT link the plugin library, because
  # `can_error_formatter.hpp` defines a non-inline function in the header and a TU that both
  # includes it and links the library would collide at link time (recorded as a finding).
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(odrive_ros_control_test test/hardware_interface_test.cpp)
  if(TARGET odrive_ros_control_test)
    target_compile_definitions(odrive_ros_control_test PRIVATE
      ODRIVE_ROS_CONTROL_DESCRIPTION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/description"
    )
    target_include_directories(odrive_ros_control_test PRIVATE
      include
      ../odrive_base/include
      "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp"
    )
    ament_target_dependencies(odrive_ros_control_test
      rclcpp
      hardware_interface
      odrive_can
    )
    target_link_libraries(odrive_ros_control_test odrive_ros_control_plugin)
    rosidl_get_typesupport_target(odrive_ros_control_test_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
    target_link_libraries(odrive_ros_control_test "${odrive_ros_control_test_typesupport_target}")
  endif()

  # The tier-3 rig (brief §4 D2): gtest-linked, but built with
  # `ament_add_gtest_executable` so it is NOT registered as a ctest entry. It needs a vcan on
  # `can0`, which needs `--cap-add NET_ADMIN` (brief §3), and a ctest entry cannot separate
  # "the cap was not there, the question could not be asked" (rc 2) from "the answer is no"
  # (rc 1). The tier-3 step in docker/branch-check.sh runs this binary and owns that
  # distinction; its gtest-case count is reported from the binary's own summary.
  ament_add_gtest_executable(odrive_vcan_tier3_test test/vcan_tier3_test.cpp)
  if(TARGET odrive_vcan_tier3_test)
    target_include_directories(odrive_vcan_tier3_test PRIVATE
      include
      ../odrive_base/include
      "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp"
    )
    ament_target_dependencies(odrive_vcan_tier3_test
      rclcpp
      hardware_interface
      odrive_can
      ament_index_cpp
    )
    target_link_libraries(odrive_vcan_tier3_test odrive_ros_control_plugin)
    rosidl_get_typesupport_target(odrive_tier3_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
    target_link_libraries(odrive_vcan_tier3_test "${odrive_tier3_typesupport_target}")
  endif()

  ament_add_gtest(can_error_formatter_test test/can_error_formatter_test.cpp
    ../odrive_base/src/socket_can.cpp ../odrive_base/src/epoll_event_loop.cpp)
  if(TARGET can_error_formatter_test)
    target_include_directories(can_error_formatter_test PRIVATE ../odrive_base/include)
  endif()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
