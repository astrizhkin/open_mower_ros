cmake_minimum_required(VERSION 3.16)
project(hwcomm_msgs)

# New rosidl package — task-63 record/replay seam, hardware-ladder step H2
# (hwcomm-proxy-design-2026-12-08.md §1, h2-brief §2).
#
# Shaped exactly like `xesc_msgs` as ported at H1, which §2 names as the template:
# cmake >= 3.16 first line (the H1 counterfactual: the catkin floors 2.8.3/3.1 configure
# with a CMake Deprecation Warning on this image and the zero-warnings gate is
# package-scope, so a new package starts at the convention), the interface files listed
# rather than globbed, and rosidl_default_runtime exported to consumers.

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Listed explicitly rather than globbed, as in mower_msgs and xesc_msgs: an interface not
# named here is silently missing from the generated package and the failure surfaces in a
# consumer — hwcomm_proxy and (from H4/H5 on) three driver packages all include this one.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SerialTraffic.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
