cmake_minimum_required(VERSION 3.16)
project(xesc_msgs)

# ROS 2 (Jazzy) port of the xESC message package — hardware-ladder §5 step H1, brief
# h1-brief-2026-12-08.md §2. This file REPLACES the catkin one (cmake_minimum 2.8.3 +
# add_message_files/generate_messages/catkin_package): ament's rosidl_generate_interfaces
# is the equivalent, and `message_generation`/`message_runtime` have no role here.
#
# Same two messages, same names, same field order, same constants. The constant set is the
# safety vocabulary H2's firmware gate and H5's EMERGENCY_ESC path compare against, so a
# rename would be an emergency-path change, not a build fix. rosidl_adapter is the
# enforcement point for field-name legality (plan §2g) and it raises no error on these
# names — proven by this build emitting no adapter output.

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Listed explicitly rather than globbed, as in mower_msgs: an interface not named here is
# silently missing from the generated package and the failure surfaces in a consumer.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/XescState.msg"
  "msg/XescStateStamped.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
