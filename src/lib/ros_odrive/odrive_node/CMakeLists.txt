cmake_minimum_required(VERSION 3.16)
project(odrive_can)

# ROS 2 (Jazzy) port of the ODrive CAN message + standalone-node package — hardware-ladder §5
# step H3, brief h3-brief-2026-12-08.md §2/§3. This file REPLACES the catkin one (cmake_minimum
# 3.0.2 — below the runner's floor — plus add_message_files/add_service_files/generate_messages/
# catkin_package). ament's rosidl_generate_interfaces is the equivalent for the three messages
# and the one service; `message_generation`/`message_runtime` have no role here.
#
# cmake_minimum 3.16 per the H1 erratum, not 3.5: the same floor xesc_msgs/xesc_interface build
# under, which the H2 branch already proves is green in the dev image.
#
# `odrive_base` (../odrive_base) stays NON-PACKAGED by decision (brief §1: no manifest, no
# marker; it is the vendored ODrive CAN codec + epoll/socket transport). It is compiled into
# this package by relative path exactly as the catkin file did, so no export of its headers is
# possible or needed — odrive_ros_control adds the same two paths itself.

# C++20, which is what the ROS 2 original asked for (`target_compile_features(odrive_can_node
# PRIVATE cxx_std_20)` at 6386bf7) and what the vendored `odrive_base` transport is written for —
# its `struct msghdr message = { .msg_name = nullptr, … }` designated initialisers are a C++20
# feature, reported by -Wpedantic at any earlier standard. The ROS 1 copy had the standard
# request commented out (`CMakeLists.txt:61` at base), which is how that mismatch survived.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Listed explicitly rather than globbed (the xesc_msgs pattern): an interface not named here is
# silently missing from the generated package and the failure surfaces in the consumer — here,
# in odrive_ros_control, which publishes two of the three messages.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ControlMessage.msg"
  "msg/ControllerStatus.msg"
  "msg/ODriveStatus.msg"
  "srv/AxisState.srv"
  DEPENDENCIES std_msgs
)

add_executable(odrive_can_node
  ../odrive_base/src/epoll_event_loop.cpp
  ../odrive_base/src/socket_can.cpp
  src/odrive_can_node.cpp
  src/main.cpp
)
target_include_directories(odrive_can_node PRIVATE
  include
  ../odrive_base/include
)
ament_target_dependencies(odrive_can_node
  rclcpp
  std_msgs
  std_srvs
)
# The generated types are a library, not an include path: link the C++ typesupport target that
# rosidl generated for this package (the catkin `${PROJECT_NAME}_generate_messages_cpp`
# dependency is the equivalent of this line).
rosidl_get_typesupport_target(odrive_can_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(odrive_can_node "${odrive_can_typesupport_target}")
# Measured at this tip, not assumed: linking the C++ typesupport target does NOT put this
# package's own generated headers on the include path — the typesupport library's interface
# includes do not carry the generator output — so a target in the same package as the
# interfaces also needs the generator directory and an explicit build-order dependency.
# Without these two lines the compile dies on `odrive_can/msg/…: No such file or directory`.
target_include_directories(odrive_can_node PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp")
add_dependencies(odrive_can_node ${PROJECT_NAME}__rosidl_typesupport_cpp)

install(TARGETS odrive_can_node
  DESTINATION lib/${PROJECT_NAME}
)

# `launch/example_launch.yaml` is a roslaunch-2 YAML example from upstream and the catkin file
# had its install commented out; it stays uninstalled on this branch (it is not a ROS 2 launch
# file and the product graph starts the ros_control node, not this one — see
# src/open_mower/launch/ros2/include/_odrive_can4x4.launch.py).

if(BUILD_TESTING)
  # L-C gate for H3 (brief §4): in-process only — no device, no CAN link, no graph. It proves
  # the little-endian helpers the two nodes pack every CAN frame with, and that the three
  # messages and the service survived rosidl generation with their fields.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(odrive_can_test test/odrive_can_test.cpp)
  if(TARGET odrive_can_test)
    target_include_directories(odrive_can_test PRIVATE
      include
      ../odrive_base/include
    )
    ament_target_dependencies(odrive_can_test std_msgs std_srvs)
    rosidl_get_typesupport_target(odrive_can_test_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
    target_link_libraries(odrive_can_test "${odrive_can_test_typesupport_target}")
    target_include_directories(odrive_can_test PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp")
    add_dependencies(odrive_can_test ${PROJECT_NAME}__rosidl_typesupport_cpp)
  endif()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
