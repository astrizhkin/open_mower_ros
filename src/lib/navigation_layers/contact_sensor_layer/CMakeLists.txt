cmake_minimum_required(VERSION 3.16)
project(contact_sensor_layer)

# ROS 2 (Jazzy) build of this package: INTERFACES ONLY.
#
# Excluded from this build, by CMake target selection (the targets are simply not declared)
# and NOT by any preprocessor conditional:
#   * the costmap_2d plugin library (src/*.cpp, plugin.xml) — costmap_2d's layer API is a
#     ROS 1 nav_core plugin interface with no Jazzy equivalent in this tree;
#   * generate_dynamic_reconfigure_options(cfg/ContactSensorLayer.cfg) — REMOVED, not
#     commented out. `dynamic_reconfigure` has no Jazzy release (measured 2026-12-02:
#     `apt-cache policy ros-jazzy-dynamic-reconfigure` has no candidate in the dev image),
#     and the replacement parameter mechanism is a settled decision (plan §4b), not an
#     omission. The .cfg file stays in the tree as the record of the parameter set.
#
# Why the interfaces are built at all: the sim comms node publishes mower/bumper with
# contact_sensor_layer/msg/Contact, so it needs the type at compile time. The type name on
# the wire is unchanged — that is the whole reason this option was chosen over moving the
# message into another package.
#
# A package whose interfaces build is NOT a ported package. See
# team/acceptance/M2.3/run.md and the generated package-state list.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/Contact.msg"
        DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
