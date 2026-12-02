cmake_minimum_required(VERSION 3.16)
project(xbot_positioning)

# ROS 2 (Jazzy) build of this package: INTERFACES ONLY.
#
# The node target (src/xbot_positioning.cpp, src/xbot_positioning_core.*, the four
# measurement-model headers) is NOT built on this branch. It is excluded by CMake target
# selection — the target is simply not declared here — and NOT by a preprocessor
# conditional. The ROS 1 sources stay in the tree unchanged; ROS 1 is not carried on this
# branch in any form.
#
# Why only the interfaces: the sim comms node (mower_simulation/mower_comms_sim) calls the
# xbot_positioning/set_robot_pose service, so it needs xbot_positioning/srv/SetPoseSrv at
# compile time. The node itself needs roscpp + Boost/Kalman APIs that are not ported yet.
#
# A package whose interfaces build is NOT a ported package. The generated package-state
# list and team/acceptance/M2.3/run.md both say so; do not read a green build as a port.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/KalmanState.msg"
        "srv/GPSControlSrv.srv"
        "srv/SetPoseSrv.srv"
        DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
