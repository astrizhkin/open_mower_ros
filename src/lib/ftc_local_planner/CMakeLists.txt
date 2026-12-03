cmake_minimum_required(VERSION 3.8)
project(ftc_local_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)

# The two interfaces the ROS 1 package generated with add_service_files/add_message_files.
# Names and field names are unchanged; `time` becomes builtin_interfaces/Time because rosidl has no
# `time` primitive (plan §2g).
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PID.msg"
  "srv/PlannerGetProgress.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

# ONE library for both plugin classes and the registry, and it is NOT named after the package:
# rosidl_generate_interfaces(${PROJECT_NAME}) already owns a target called ftc_local_planner, and CMake
# refuses to link or install a UTILITY target. The library name is what the plugin XML must name.
add_library(ftc_nav2_plugins SHARED
#
# Not two libraries: the FTC goal checker reads the controller's completion state through a process-local
# registry (completion_state.h). Two libraries would each carry their own copy of that map and the checker
# would never see the controller. One library is dlopened once per process, so both classes share it.
  src/ftc_planner.cpp
  src/ftc_goal_checker.cpp
  src/completion_registry.cpp
  src/recovery_behaviors.cpp
)
target_include_directories(ftc_nav2_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${EIGEN3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)
ament_target_dependencies(ftc_nav2_plugins
  builtin_interfaces
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(ftc_nav2_plugins "${cpp_typesupport_target}")

# Linking the generated C++ typesupport is what orders this library after the interface generator: Jazzy's
# rosidl does not create a `<pkg>__generate_messages_target`, so the typesupport target is the dependency.

pluginlib_export_plugin_description_file(nav2_core ftc_plugins.xml)

install(
  TARGETS ftc_nav2_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(ftc_nav2_plugins)
ament_export_dependencies(
  builtin_interfaces
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)
ament_export_dependencies(rosidl_default_runtime)

# Everything below BUILD_TESTING is scaffolding: it is built and installed to prove the
# plugin works, not to run a mower.
#
# WHY THE GATE MOVED HERE (task-199; the condition was named by the task-157 review and
# re-named by the task-181 review §5, and it was live at every tip since). The harness
# target and both installs sat OUTSIDE this block, so a plain `colcon build` — the same
# command a production image build runs — compiled a 10.5 MB test executable and shipped it
# and both test configs into the install space:
#   install/lib/ftc_local_planner/ftc_controller_harness
#   install/share/ftc_local_planner/test/config/{ftc_controller_server.yaml,ftc_planner_server.yaml}
# TEAM.md §7.3.2: scaffolding does not ride into the product install prefix.
#
# What this does NOT break: `colcon build` leaves BUILD_TESTING ON, so the standing harness
# (test/run_harness.sh) and the two gtests are unchanged for every dev, review and QA run.
# The harness execs the INSTALLED binary but reads its parameter files from the SOURCE tree
# (`PKG_SHARE="$WS/src/lib/ftc_local_planner/test/config"`, run_harness.sh:27), so gating the
# config install cannot break it either way — a stronger conclusion than the sentence this
# replaces corrected. Only a build that asks for `-DBUILD_TESTING=OFF` — the production shape —
# loses them, which is the point.
if(BUILD_TESTING)
  # The controller-level harness: a simulated plant + map + TF + odom + a FollowPath client, which drives
  # the plugin inside nav2's released controller_server. It is scaffolding, not product code, and it is the
  # instrument the task's evidence rests on.
  add_executable(ftc_controller_harness test/ftc_controller_harness_node.cpp)
  ament_target_dependencies(ftc_controller_harness
    geometry_msgs
    lifecycle_msgs
    nav2_msgs
    nav_msgs
    rclcpp
    rclcpp_action
    std_msgs
    tf2
    tf2_geometry_msgs
    tf2_ros
  )

  install(
    TARGETS ftc_controller_harness
    DESTINATION lib/${PROJECT_NAME}
  )
  install(
    DIRECTORY test/config
    DESTINATION share/${PROJECT_NAME}/test
  )

  find_package(ament_cmake_gtest REQUIRED)

  # The goal checker's semantics, including the case where the stock nav2 checker and the FTC checker
  # disagree at the same pose.
  ament_add_gtest(test_ftc_goal_checker test/test_ftc_goal_checker.cpp)
  target_link_libraries(test_ftc_goal_checker ftc_nav2_plugins)
  ament_target_dependencies(test_ftc_goal_checker nav2_costmap_2d rclcpp rclcpp_lifecycle)

  # The plugin XML is only loadable if the export, the library and the exported symbols all line up.
  ament_add_gtest(test_plugin_load test/test_plugin_load.cpp)
  target_link_libraries(test_plugin_load ftc_nav2_plugins)
  ament_target_dependencies(test_plugin_load nav2_core pluginlib)
endif()

ament_package()
