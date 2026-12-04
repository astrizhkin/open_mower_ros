cmake_minimum_required(VERSION 3.16)
project(mower_utils)

# ROS 2 (Jazzy) build of this package — catkin -> ament_cmake, plan §15.3 rung 1.
#
# What builds: xbot_pose_converter, the one executable with a consumer on this branch
# (launch/ros2/test_playback.launch.py starts it twice, converter1 and converter2,
# with the topic and frame parameters).
#
# Exclusion on this branch is done by CMake target selection (a target is declared or
# it is not) and by the COLCON_IGNORE markers; there is no ROS-version conditional
# anywhere in this tree — no ROS 1/ROS 2 preprocessor switch, no dual-compat form. (The
# tree does carry other preprocessor conditionals that are not ROS-version switches —
# e.g. #ifdef DEBUG_AREA in slic3r_coverage_planner and #ifdef SEND_VEL_COMD in
# xbot_monitoring — corrected per the task-259 review, which measured them.) This
# package's marker was removed in a commit of its own, because a package silently
# re-entering the build is the stale-list failure in the dangerous direction.
#
# Deferred from the build, sources kept visible as the porting reference (owner rule,
# 2026-12-04: ROS 1 sources stay in the tree while excluded):
#
#   planner_test — calls the get_mowing_area / get_mowing_areas services of mower_map
#     and the plan_path service of slic3r_coverage_planner. Both packages are still
#     catkin and excluded from the build, so their generated service headers do not
#     exist on this branch and this target cannot compile. Re-enable at plan §15.3
#     rung 3, when those two packages are ported:
#       add_executable(planner_test src/planner_test.cpp)
#
#   ftc_planner_test — superseded in function by the nav2 controller port of
#     ftc_local_planner (see that package's README), launched by nothing in this tree,
#     and it speaks ROS 1 topic names (/tf, /move_base_flex/FTCPlanner/global_point).
#     Not ported: inventing ROS 2 topic names for a tool nothing launches would create
#     a contract out of nothing. Whether to delete the source is an owner decision:
#       add_executable(ftc_planner_test src/ftc_planner_test.cpp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(xbot_msgs REQUIRED)

add_executable(xbot_pose_converter src/xbot_pose_converter.cpp)
ament_target_dependencies(xbot_pose_converter rclcpp geometry_msgs xbot_msgs)

install(TARGETS xbot_pose_converter
  DESTINATION lib/${PROJECT_NAME})

ament_package()
