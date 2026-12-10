cmake_minimum_required(VERSION 3.16)
project(mower_logic)

# ROS 2 (Jazzy, ament_cmake) build of mower_logic — task-278.
#
# ONE BUILD SYSTEM. There is no catkin fallback, no dual-compat preprocessor conditional and no
# second manifest in this package: exclusion from a build on this branch is done by COLCON_IGNORE
# markers and by whether a CMake target is declared, never by #if. The package's COLCON_IGNORE
# marker was deleted in its own commit, because a package re-entering the build is the stale-list
# failure in the dangerous direction.
#
# WHAT THIS FILE REPLACES
#   The catkin file found: dynamic_reconfigure, mbf_msgs, rosbag, roscpp, robot_localization and
#   resolved CryptoPP with `pkg_check_modules(CRYPTOPP REQUIRED libcrypto++)`. None of those five
#   ROS packages exist on Jazzy and libcrypto++ is not in the pinned dev image. Each replacement is
#   named where it happens:
#     dynamic_reconfigure  -> ROS 2 parameter declarations (include/mower_logic/MowerLogicConfig.h);
#                             cfg/MowerLogic.cfg is kept as the record the names/types/defaults come
#                             from, and is no longer fed to a generator.
#     mbf_msgs             -> nav2_msgs actions behind the thin adapters in
#                             include/mower_logic/nav_adapters.h.
#     rosbag (C++ API)     -> rosbag2_cpp, see include/mower_logic/checkpoint_store.h. The on-disk
#                             checkpoint format changes; that is product-visible and stated there.
#     CryptoPP SHA256      -> OpenSSL EVP SHA256, see include/mower_logic/plan_digest.h. Same
#                             algorithm, same input bytes, same hex encoding; the byte-for-byte
#                             comparison against the reference implementation is recorded in
#                             PORT-NOTES.md at the commit that introduced it.
#     roscpp               -> rclcpp.
#     robot_localization   -> not used by this package; the find_package was dead.
#
# The .cfg file is deliberately NOT generated from: there is no dynamic_reconfigure on Jazzy, and
# re-declaring 61 parameters by hand is exactly the point — the deployed parameter files speak to
# those names, so they are declared with the same names, types and defaults.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(mower_msgs REQUIRED)
find_package(mower_map REQUIRED)
find_package(xbot_msgs REQUIRED)
find_package(xbot_positioning REQUIRED)
find_package(ftc_local_planner REQUIRED)
find_package(slic3r_coverage_planner REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)

# The plan digest. OpenSSL is a system dependency, not a ROS one; it is in the dev image recipe
# (libssl-dev) and is declared under its rosdep key in package.xml.
find_package(OpenSSL REQUIRED)

# The message is unchanged from the catkin build (same five fields, same names); only the generator
# moved. It is the type stored in the checkpoint.
rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/CheckPoint.msg"
        DEPENDENCIES builtin_interfaces
)

# The CMake target is named mower_logic_node, NOT mower_logic: rosidl_generate_interfaces already
# created a utility target with the project name, and CMake refuses to use a utility target as the
# target of target_link_libraries. The installed executable keeps the name the launch files and the
# pinned expected-node list use, via OUTPUT_NAME — the wire name does not move.
add_executable(mower_logic_node
        src/mower_logic/mower_logic.cpp
        src/mower_logic/behaviors/Behavior.h
        src/mower_logic/behaviors/DockingBehavior.h
        src/mower_logic/behaviors/DockingBehavior.cpp
        src/mower_logic/behaviors/DebugBehavior.h
        src/mower_logic/behaviors/DebugBehavior.cpp
        src/mower_logic/behaviors/UndockingBehavior.h
        src/mower_logic/behaviors/UndockingBehavior.cpp
        src/mower_logic/behaviors/IdleBehavior.h
        src/mower_logic/behaviors/IdleBehavior.cpp
        src/mower_logic/behaviors/MowingBehavior.h
        src/mower_logic/behaviors/MowingBehavior.cpp
        src/mower_logic/behaviors/PerimeterDocking.h
        src/mower_logic/behaviors/PerimeterDocking.cpp
        src/mower_logic/behaviors/AreaRecordingBehavior.h
        src/mower_logic/behaviors/AreaRecordingBehavior.cpp
        src/mower_logic/behaviors/ManualBehavior.h
        src/mower_logic/behaviors/ManualBehavior.cpp
)
set_target_properties(mower_logic_node PROPERTIES OUTPUT_NAME mower_logic)

target_include_directories(mower_logic_node PRIVATE
        include
        src
)

ament_target_dependencies(mower_logic_node
        builtin_interfaces
        ftc_local_planner
        geometry_msgs
        mower_map
        mower_msgs
        nav2_msgs
        nav_msgs
        rclcpp
        rclcpp_action
        rcl_interfaces
        sensor_msgs
        slic3r_coverage_planner
        std_msgs
        tf2
        tf2_geometry_msgs
        visualization_msgs
        xbot_msgs
        xbot_positioning
)

target_link_libraries(mower_logic_node
        ${${PROJECT_NAME}_EXPORTED_TARGETS}
        ${PROJECT_NAME}__rosidl_typesupport_cpp
        OpenSSL::Crypto
        rosbag2_cpp::rosbag2_cpp
        rosbag2_storage::rosbag2_storage
)

add_executable(monitoring src/monitoring/monitoring.cpp)

target_include_directories(monitoring PRIVATE
        include
        src
)

ament_target_dependencies(monitoring
        builtin_interfaces
        geometry_msgs
        mower_msgs
        nav_msgs
        rclcpp
        rcl_interfaces
        sensor_msgs
        std_msgs
        tf2
        tf2_geometry_msgs
        xbot_msgs
)

add_executable(mag_calibration src/mag_calibration/mag_calibration.cpp)

target_include_directories(mag_calibration PRIVATE
        include
        src
)

ament_target_dependencies(mag_calibration
        rclcpp
        sensor_msgs
)

install(TARGETS mower_logic_node
        monitoring
        mag_calibration
        DESTINATION lib/${PROJECT_NAME}
)

# H5 enabling edit (coordinator authorization 2026-12-09): export include/ so the config plane's
# single source — the 61-name cfg table in mower_logic/MowerLogicConfig.h — can be consumed by
# mower_comms' parameter client instead of a duplicated name list. The directory holds SIX headers
# (measured at this tip: MowerLogicConfig.h, checkpoint_store.h, nav_adapters.h, node_state.h,
# plan_digest.h, service_call.h); all six are inline/static/template-only (grep of top-level
# definitions at this tip: none non-inline), and no library is exported, so a consumer that used a
# would-be out-of-line symbol would get a link error, not a silent ABI mismatch. No library is
# installed; mower_logic's own targets keep compiling from the src-tree include/ unchanged.
install(DIRECTORY include/ DESTINATION include/mower_logic)
ament_export_include_directories(include/mower_logic)

# task-87: the controller -> goal_checker pairing (nav_adapters.h, goalCheckerIdForController)
# is a pure string mapping whose other half lives in the controller host's parameter file; the
# test pins the three cases the product seam depends on. The end-to-end proof is NOT here —
# it is the mowing-bench app-seam run (team/epic/epic-1-ros2/acceptance/T87/).
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_nav_adapters test/test_nav_adapters.cpp)
  target_include_directories(test_nav_adapters PRIVATE include)
  ament_target_dependencies(test_nav_adapters
          geometry_msgs
          nav2_msgs
          nav_msgs
          rclcpp
          rclcpp_action
  )
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
