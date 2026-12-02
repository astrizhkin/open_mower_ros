cmake_minimum_required(VERSION 3.16)
project(mower_simulation)

# ROS 2 (Jazzy) build of this package.
#
# Built: mower_comms_sim — the simulation comms node. This is the first real product node on
# the ROS 2 graph; the M2.2 readiness gate measures it against the pinned expected-node list.
#
# NOT built on this branch, by CMake target selection (the target is not declared) and not by
# a preprocessor conditional:
#   * mower_simulation (src/mower_simulation.cpp) — it runs a dynamic_reconfigure SERVER over
#     its own cfg/MowerSimulation.cfg. dynamic_reconfigure has no Jazzy release (measured:
#     no apt candidate) and the replacement parameter mechanism is the settled decision in
#     plan §4b. The .cfg stays in the tree as the record of the parameter set; porting this
#     node means transcribing those bounds into parameter descriptors, which is a separate task.
# The ROS 1 sources stay in the tree unchanged; ROS 1 is not carried on this branch.

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(mower_msgs REQUIRED)
find_package(contact_sensor_layer REQUIRED)
find_package(xbot_positioning REQUIRED)

add_executable(mower_comms_sim src/mower_comms_sim.cpp)
ament_target_dependencies(mower_comms_sim
        rclcpp
        builtin_interfaces
        geometry_msgs
        nav_msgs
        sensor_msgs
        std_msgs
        tf2
        tf2_geometry_msgs
        mower_msgs
        contact_sensor_layer
        xbot_positioning
)

install(TARGETS mower_comms_sim
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

ament_package()
