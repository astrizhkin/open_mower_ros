cmake_minimum_required(VERSION 3.16)
project(mower_comms)

# The tree's C++ standard convention (xbot_driver_gps/CMakeLists.txt, hwcomm_proxy,
# vesc_driver all carry these two lines; the catkin original's commented C++11 note
# is history). C++17, not C++20: the tree stays on the Jazzy default floor.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(serial REQUIRED)
find_package(hwcomm_proxy REQUIRED)
find_package(hwcomm_msgs REQUIRED)
find_package(mower_msgs REQUIRED)
find_package(mower_logic REQUIRED)
find_package(xbot_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(contact_sensor_layer REQUIRED)
find_package(xesc_msgs REQUIRED)
find_package(xesc_driver REQUIRED)
find_package(xesc_interface REQUIRED)
find_package(odrive_can REQUIRED)
find_package(odrive_ros_control REQUIRED)
find_package(hoverboard_driver REQUIRED)

# boost/crc.hpp at sendLLMessage(:154)/the LL read loop — same find as the catkin original
# (`find_package(Boost)`, bare); the vendored serial library already puts Boost headers on
# the include path, the explicit find keeps that honest.
find_package(Boost REQUIRED)

# mower_logic's exported include/ (the enabling export at mower_logic/CMakeLists.txt) is what
# puts mower_logic/MowerLogicConfig.h — the single-source 61-name cfg table — on this target's
# include path; the dependency below is what carries it.

# ── Four add_executable sites from the catkin original (:171, :179, :185, :191): three build,
#    one is withheld AT THE TARGET with its reason (§0.2). uss_slowdown is not ported by H5 and
#    not built; its source stays untouched on disk (a ported uss_slowdown would double-drive
#    /uss_vel against uss_slowdown_costmap — the two are mutually exclusive by priority design,
#    and the pair's port order is a ladder decision, not an H5 one). The uss_slowdown.cpp file
#    is left in src/ exactly as the ROS 1 original wrote it.
add_executable(mower_comms
        src/mower_comms.cpp
        src/COBS.h
        src/ll_datatypes.h
        )
# odrive_enums.h (the AXIS_*/MOTOR_* fault enums ODriveDrive.hpp's mapToXescStatus reads) lives
# in `src/lib/ros_odrive/odrive_base/include/`, which H3 left NON-PACKAGED by decision
# (odrive_node/CMakeLists.txt:13: "stays NON-PACKAGED by decision (brief §1: no manifest…)" —
# its transport sources are re-compiled into each ros_odrive target PRIVATEly). The header is
# enum-only, nothing to link; the include-path hop mirrors how the ros_odrive packages reach it.
# Not in h5-brief §1 row 2's dep set — recorded as a brief correction in acceptance/H5/run.md.
target_include_directories(mower_comms PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../lib/ros_odrive/odrive_base/include"
)

ament_target_dependencies(mower_comms
        rclcpp
        serial
        hwcomm_proxy
        hwcomm_msgs
        mower_msgs
        mower_logic
        xbot_msgs
        sensor_msgs
        nav_msgs
        geometry_msgs
        std_msgs
        contact_sensor_layer
        xesc_msgs
        xesc_driver
        xesc_interface
        odrive_can
        odrive_ros_control
        hoverboard_driver
)

add_executable(antislip
        src/antislip.cpp
        )
ament_target_dependencies(antislip
        rclcpp
        tf2
        sensor_msgs
        nav_msgs
        geometry_msgs
        std_msgs
)

# WITHHELD (h5-brief §0.2): the old site
#   add_executable(uss_slowdown src/uss_slowdown.cpp)
# is deliberately NOT re-created. Reason carried at the target's old position: uss_slowdown is
# not ported by H5 — it still reads dynamic_reconfigure and the costmap client of ROS 1, and its
# replacement on this branch is the costmap-TTC node below (launch already names
# _uss_slowdown_costmap; the brief's build set is mower_comms, antislip, uss_slowdown_costmap).
# src/uss_slowdown.cpp remains on disk unedited for the record; it belongs to the audit of
# whether the two slowdown modes merge or both get ported (ladder §5.H5 deferral row).

add_executable(uss_slowdown_costmap
        src/uss_slowdown_costmap.cpp
        )
ament_target_dependencies(uss_slowdown_costmap
        rclcpp
        nav_msgs
        geometry_msgs
        std_msgs
        mower_msgs
        mower_logic
        tf2
        tf2_ros
        tf2_geometry_msgs
        sensor_msgs
)
# tf2::getYaw pulls tf2::fromMsg — an out-of-line symbol in libtf2; the modern import target
# makes the link explicit (ament_target_dependencies(tf2) alone did not pull it, measured at
# acceptance/H5/raw/17: undefined reference tf2::fromMsg(geometry_msgs::msg::Quaternion…)).
target_link_libraries(uss_slowdown_costmap tf2::tf2)

install(TARGETS mower_comms antislip uss_slowdown_costmap
        DESTINATION lib/${PROJECT_NAME}
)

# launch/, params/, srv-shape consumers install: the package carries no launch or params of its
# own (the launch tree under src/open_mower owns those); test/data fixtures are installed for
# the runtime test legs (§4).
install(DIRECTORY test/data/
        DESTINATION share/${PROJECT_NAME}/test/data
)

# Tests (h5-brief §4): L-C unit suites + the L-B pty gate suite. The unit suites link the
# package's own COBS/ll_datatypes headers and the hwcomm_proxy library directly — the monolithic
# main is never linked into a unit test (§4 rule).
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(cobs_crc_test test/cobs_crc_test.cpp)
  target_include_directories(cobs_crc_test PRIVATE src)
  ament_target_dependencies(cobs_crc_test Boost)

  ament_add_gtest(ll_frame_test test/ll_frame_test.cpp)
  target_include_directories(ll_frame_test PRIVATE src)
  ament_target_dependencies(ll_frame_test Boost)
  target_compile_definitions(ll_frame_test PRIVATE
      MOWER_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")

  ament_add_gtest(replay_send_guard_test test/replay_send_guard_test.cpp TIMEOUT 120)
  target_include_directories(replay_send_guard_test PRIVATE src)
  ament_target_dependencies(replay_send_guard_test hwcomm_proxy rclcpp Boost)
  target_compile_definitions(replay_send_guard_test PRIVATE
      MOWER_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")

  # L-B node-level gate suite: forks the built binary against a stdlib pty emitter on its
  # own ROS_DOMAIN_ID (§4). Generous timeout: it is a graph, not a unit.
  ament_add_gtest(comms_gates_pty_test test/comms_gates_pty_test.cpp TIMEOUT 300)
  target_include_directories(comms_gates_pty_test PRIVATE src)
  ament_target_dependencies(comms_gates_pty_test rclcpp hwcomm_msgs mower_msgs geometry_msgs
        sensor_msgs std_msgs Boost mower_logic)
  target_compile_definitions(comms_gates_pty_test PRIVATE
      MOWER_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data"
      # the blade leg (G5) replays H2's OWN committed VESC fixtures — the fixture is the
      # wire and the H2 driver parser is the thing under test; re-used, not copied.
      VESC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../lib/xesc_ros/vesc_driver/test/data")
  # the forked node binary is addressed as ./mower_comms: ctest (and standalone runs) execute
  # each test from the package BUILD directory, where the node target was just compiled.
  # install/lib/<pkg> is NOT on PATH — no ament hook puts executables there (raw/32).
endif()

ament_package()
