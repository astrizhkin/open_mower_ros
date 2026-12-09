cmake_minimum_required(VERSION 3.16)
project(e3_lib)

# BUILT ON THE ROS 2 LINE SINCE H6 (task-79, 2026-12-09; ladder step H6, G1 answered PORT).
#
# What this package ships: the two E3KV interfaces (msg/E3KVInput.msg, srv/ScheduleE3KV.srv),
# the header-only E3 wire codec in include/e3_lib/, and since H6 the ROS 2 bridge executable
# `radio_bridge_node` — the port of the ROS 1 node, zero serial usage (the device and the E3
# framing are `radio_node`'s, H4; ⚑3 of the H6 brief: the withheld-deps comment's claim about
# "the serial device and the ESPHome/radio side" measured false for the node's sources; the
# node's real new deps are rclcpp + std_msgs). tools/PACKAGE_STATE.txt carries the state the
# instrument records for this shape; the description in package.xml says the same, post-H6.
#
# DATED HISTORY of the carve-out (what was true from the coordinator's task-281 ruling until
# H6, recorded here so the sentence cannot be rediscovered as a lie): the package was
# INTERFACES ONLY on this branch — no add_executable()/add_library() target, src/radio_bridge_node.cpp
# present but not built, state `interfaces-only`, and the comment then made the E3 radio path's
# non-functionality explicit because no configuration on the branch had a working /radio_bridge.
# That claim is NOT carried forward: the owner's G1 answer (2026-12-08) records the E3 radio as
# physically working incl. RTK, and H6 built the node, so the path is expressible AND running
# on this branch (graph proof: team/epic/epic-1-ros2/acceptance/H6/).
#
# src/e3_lib_dummy.cpp (the catkin dummy, 1 line) stays UNBUILT deliberately: header-only needs
# no archive in this tree — consumers take the header (install rule below) and the rosidl
# typesupports; the empty catkin library export is not resurrected (H6 brief §0.4).

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# Field names reproduced verbatim from the catkin definitions, including `kvs` and the
# untyped `uint8[] payload`. rosidl puts the field names straight onto the wire, and the
# other side of that service is firmware-adjacent code we do not rebuild here.
rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/E3KVInput.msg"
        "srv/ScheduleE3KV.srv"
)

# The codec header is header-only in the ROS 1 build too (catkin carried a dummy .cpp purely
# so it had something to link). It has to reach the consumer as `#include "e3_lib/e3parser.h"`.
#
# The doubled `e3_lib/e3_lib` in the destination is not a typo and not churn: it is the one
# include directory this package actually propagates. Measured at the consumer —
# ament_target_dependencies(xbot_monitoring … e3_lib) put only
#     -I /ws/install/include/e3_lib
# into build/xbot_monitoring/CMakeFiles/xbot_monitoring.dir/flags.make, so a plain
# ament_export_include_directories(include) never arrives (the first compile said
# `fatal error: e3_lib/e3parser.h: No such file or directory` while the generated
# e3_lib/msg/e3_kv_input.hpp resolved fine in the same file). rosidl packages already lay their
# headers out as <prefix>/include/<pkg>/<pkg>/…, so the codec follows the same layout as the
# generated types and resolves through the same -I, with no include-directory work in the
# consumer.
install(FILES include/e3_lib/e3parser.h
        DESTINATION include/e3_lib/e3_lib
)

# ── The bridge node (H6) ─────────────────────────────────────────────────────
# C++17: the source already uses structured bindings (radio_bridge_node.cpp:118) — the
# H1-erratum family floor and standard, per xbot_driver_gps/CMakeLists.txt:1.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(radio_bridge_node src/radio_bridge_node.cpp)
# Its OWN include dir for the codec header: the installed doubled path does not exist yet at
# compile time in a cold build, and an incremental install space masks exactly this — the
# cold-build proof requirement (H6 brief §0.4 / gate G1).
target_include_directories(radio_bridge_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(radio_bridge_node rclcpp std_msgs)
# Compile the generated types INSIDE the generating package: the H4 precedent
# (xbot_driver_gps/CMakeLists.txt:101,:106).
target_link_libraries(radio_bridge_node ${PROJECT_NAME}__rosidl_typesupport_cpp)
add_dependencies(radio_bridge_node ${PROJECT_NAME}__rosidl_typesupport_cpp)
install(TARGETS radio_bridge_node
        DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # H6 brief §4 floors: 2 suites / >= 9 cases. e3_codec_test is the L-C in-process suite
  # against the already-built header codec (the fixtures doc's reuse rule 3; §H6 scenarios).
  # bridge_bringup_test is the L-B topic leg: the BUILT binary runs as a subprocess with the
  # launch remaps passed verbatim, so endpoints join at production wire names (the H4
  # datum_service_test precedent). The three-node split-graph bring-up and the census capture
  # pairs are deliberately NOT ctest entries — they are the named gates under
  # team/epic/epic-1-ros2/acceptance/H6/ so "could not ask" stays distinguishable (H3/H4 rule).
  ament_add_gtest(e3_codec_test test/e3_codec_test.cpp)
  if(TARGET e3_codec_test)
    target_include_directories(e3_codec_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(bridge_bringup_test test/bridge_bringup_test.cpp TIMEOUT 300)
  if(TARGET bridge_bringup_test)
    target_include_directories(bridge_bringup_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    ament_target_dependencies(bridge_bringup_test rclcpp std_msgs)
    target_link_libraries(bridge_bringup_test ${PROJECT_NAME}__rosidl_typesupport_cpp)
    add_dependencies(bridge_bringup_test ${PROJECT_NAME}__rosidl_typesupport_cpp radio_bridge_node)
    target_compile_definitions(bridge_bringup_test PRIVATE
        BRIDGE_BINARY="$<TARGET_FILE:radio_bridge_node>"
        TEST_LOG_DIR="$<TARGET_FILE_DIR:radio_bridge_node>/bridge_logs")
  endif()
endif()

ament_package()
