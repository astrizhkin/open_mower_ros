cmake_minimum_required(VERSION 3.8)
project(e3_lib)

# INTERFACES ONLY ON THE ROS 2 LINE (coordinator ruling, task-281).
#
# What this package ships here: the two E3KV interfaces (msg/E3KVInput.msg,
# srv/ScheduleE3KV.srv) and the header-only E3 wire codec in include/e3_lib/. That is all
# xbot_monitoring needs to compile: it uses e3_lib::msg::E3KVInput, e3_lib::srv::ScheduleE3KV
# and the e3:: enums from e3parser.h. It does not use the frame parser's C++ functions.
#
# What this package does NOT build: src/radio_bridge_node.cpp (294 lines of roscpp) and the
# catkin dummy source src/e3_lib_dummy.cpp. No add_executable()/add_library() target is declared
# for them, so colcon generates the interfaces and stops — the same shape xbot_driver_gps
# already has on this branch, and the state tools/package_state.py calls `interfaces-only`
# ("rosidl interfaces only, NO target, unbuilt sources present, therefore NOT a ported package").
# Porting the bridge node is hardware work (plan §15.3 item 7 defers e3_lib); it is not something
# a monitoring port can do honestly in passing, because the node talks to a radio.
#
# THE PRODUCT LINE, stated here so it cannot be discovered later by an operator:
#   The E3 radio path is not functional on this branch and this change does not make it
#   functional. radio_bridge_node was already not built here (the package was catkin and
#   COLCON_IGNORE'd), so no configuration on this branch had a working /radio_bridge today.
#   What this carve-out pins is that the configuration which BREAKS when the interfaces
#   stopped compiling at all — hardware + the ESPHome radio remote (the E3KV telemetry out,
#   the 0x02xx action commands in) — stays expressible in the tree until the node is ported.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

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

ament_export_dependencies(rosidl_default_runtime)
ament_package()
