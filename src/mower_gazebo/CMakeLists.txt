# mower_gazebo — M1 skeleton (board task-158) + M2 pose mirror (board task-160).
#
# M1 posture (historical, kept for provenance): `find_package` ONLY ament_cmake, and
# that WAS load-bearing then: the package built in the gz-free DEV-PIN chain image.
# M2 changes that posture by RULING, not by drift (lead ruling 2026-12-26, option (a)
# of the BLOCKED-choice recorded in acceptance/T160): the dev recipe now carries the
# vendored gz-transport/gz-msgs vendor debs (docker/dev/ros2/Dockerfile, one apt step),
# so `find_package(gz-transport13 REQUIRED)` resolves in the chain too and the chain
# COMPILES pose_mirror every run — the "the chain compiles every kept package" invariant
# stays whole. The M1 comment's promise — "the dev-pin consequence is re-measured, not
# assumed" — is discharged by raw/03 (twin libs) + raw/05 (dev-pin absence, the risk
# made measurable) + the chain run naming pose_mirror in its build lines.
#
# NO conditional find_package / NO silent-skip guard here: a skip that reports itself is
# still a skip, and M3/M6 add more gz-facing C++ (lead: "that is how regressions
# hibernate"). If a future environment lacks gz, this package must go RED there, not
# quietly install fewer files.
cmake_minimum_required(VERSION 3.8)
project(mower_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

# Assets and launch entries install verbatim into the share dir:
#   launch/sensors.launch.py  the gazebo-ON entry: gz server + pose_mirror (+ M3 sensor
#                             injection; M2 wires server/spawn/mirror — see the file)
#   urdf/urdf-sim.xml         STRIGA urdf + tof_0..4 at the exact uss_0..4 origins
#                             (drift story + re-sync procedure in README.md)
#   worlds/obstacles.sdf      starter world (M1; plan §1 row 2)
#   models/mower.sdf.in       M2 model TEMPLATE rendered by pose_mirror at spawn
#   config/                   placeholder dir — the bridge config table (plan D-3) lands in M3
install(DIRECTORY launch urdf worlds config models
  DESTINATION share/${PROJECT_NAME})

# M2: the pose mirror node — FIRST C++ of the epic (PLAN-v2 §1 M2 files row).
add_executable(pose_mirror src/pose_mirror.cpp)
target_include_directories(pose_mirror PRIVATE include)
ament_target_dependencies(pose_mirror rclcpp std_msgs nav_msgs geometry_msgs ament_index_cpp)
target_link_libraries(pose_mirror gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
install(TARGETS pose_mirror DESTINATION lib/${PROJECT_NAME})

# M3a: the D-4 cloud adapter — frame rewrite + D-3 rename + §2.6 re-stamping. Deliberately
# carries NO gz linkage: it speaks the bridge's ROS-side output only, so the dev-pin chain
# compiles it from the same manifests as everything else (no new vendor surface).
add_executable(tof_cloud_adapter src/tof_cloud_adapter.cpp)
target_include_directories(tof_cloud_adapter PRIVATE include)
ament_target_dependencies(tof_cloud_adapter rclcpp std_msgs sensor_msgs geometry_msgs)
install(TARGETS tof_cloud_adapter DESTINATION lib/${PROJECT_NAME})

# Pose-geometry unit test — plan §1 row 8 ("tests (pose and cloud geometry)") and
# PLAN-v2 §1 M2 ("tests (pose geometry per plan §1 row 8)"): the pure header carries the
# compose/validate contract, so this test compiles and runs with NO gz linkage and
# covers the M2 math in every environment regardless.
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pose_geometry test/test_pose_geometry.cpp)
  target_include_directories(test_pose_geometry PRIVATE include)
  # M3a seam tests (board task-164): F-6 presence tracker + D-4 stamp pairing rule —
  # header-only logic, no gz/rclcpp linkage, so the dev-pin chain runs them too.
  ament_add_gtest(test_m3_logic test/test_m3_logic.cpp)
  target_include_directories(test_m3_logic PRIVATE include)
endif()

ament_package()
