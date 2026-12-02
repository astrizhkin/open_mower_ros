cmake_minimum_required(VERSION 3.16)
project(xbot_positioning)

# ROS 2 (Jazzy) build of this package: INTERFACES + THE NODE.
#
# This file previously declared the interfaces only, because the sim comms node needed
# srv/SetPoseSrv at compile time while the node was not ported. The node target is now
# declared, so the package is a ported package rather than an interface-only one — the
# generated package-state list says which, and `check` mode fails if the two disagree.
#
# Exclusion on this branch is done by CMake target selection (a target is declared or it is
# not) and by the COLCON_IGNORE markers M0.3 generated for the packages that are not built.
# This package's marker was removed when its node was ported; that removal is a commit of
# its own, because a package silently re-entering the build is the stale-list failure in the
# dangerous direction. There is no preprocessor conditional anywhere in this tree.
#
# The vendored kalman/ headers need Eigen. Eigen is a SYSTEM package here
# (/usr/include/eigen3, pulled in by tf2-eigen); `ros-jazzy-eigen` has no candidate in the
# dev image, so do not add it as a ROS dependency — it cannot resolve.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(xbot_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/KalmanState.msg"
        "srv/GPSControlSrv.srv"
        "srv/SetPoseSrv.srv"
        DEPENDENCIES std_msgs geometry_msgs
)

# The CMake target is named xbot_positioning_node, NOT xbot_positioning: rosidl_generate_interfaces
# already created a utility target with the project name, and CMake refuses to link into or
# install a utility target ("Utility target \"xbot_positioning\" must not be used as the target of a
# target_link_libraries call"). The installed executable keeps the name the launch files and the
# pinned expected-node list use, via OUTPUT_NAME — the wire name does not move.
add_executable(xbot_positioning_node
        src/xbot_positioning.cpp
        src/xbot_positioning_core.cpp
)
set_target_properties(xbot_positioning_node PROPERTIES OUTPUT_NAME xbot_positioning)

target_include_directories(xbot_positioning_node PRIVATE
        include
        src
        /usr/include/eigen3
)

ament_target_dependencies(xbot_positioning_node
        geometry_msgs
        nav_msgs
        sensor_msgs
        std_msgs
        xbot_msgs
        rclcpp
        tf2
        tf2_ros
        tf2_geometry_msgs
)

# The node uses this package's own generated interfaces (KalmanState, SetPoseSrv,
# GPSControlSrv), so it has to be built after them and linked against them.
target_link_libraries(xbot_positioning_node
        ${${PROJECT_NAME}_EXPORTED_TARGETS}
        ${PROJECT_NAME}__rosidl_typesupport_cpp
)

install(TARGETS xbot_positioning_node
        DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
