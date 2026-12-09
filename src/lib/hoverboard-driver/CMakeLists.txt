cmake_minimum_required(VERSION 3.8)
project(hoverboard_driver)

# H5 msgs-only carve-out (h5-brief §0.4/§1 row 18, ruling per ladder §7).
# What this build produces: the two message interfaces below, byte-identical .msg files —
# hoverboard_driver/msg/HoverboardState* is the wire type token for records and off-branch
# consumers, and mower_comms' HoverboardDrive.hpp compiles against it (the selection branch
# at mower_comms.cpp:1242 keeps its shape, §0.4 finding: drive_type=hoverboard is fatal at
# startup even in the ROS 1 original; the port preserves that, so the DRIVER stays deferred).
#
# The driver targets are WITHHELD, with the reason at the target:
#   the ROS 1 `add_executable(hoverboard_driver src/hoverboard.cpp src/pid.cpp src/main.cpp)`
#   (CMakeLists.txt:47-55 at the pre-port tip) is not ported. Ladder §7 breakage line,
#   re-quoted: a non-ported hoverboard driver "breaks only hoverboard4x4 bodies, and this
#   mower selects odrive_can4x4" — the STRIGA selection is `OM_DRIVE_ESC_TYPE=odrive_can4x4`
#   (`_comms.launch.py` include of `_%(OM_DRIVE_ESC_TYPE)s.launch.py`). Its ros_control stack
#   (hardware_interface/controller_manager on Jazzy, the modified firmware protocol, and
#   config/Hoverboard.cfg's dynamic_reconfigure surface, which has no Jazzy release —
#   see src/mower_logic/include/mower_logic/MowerLogicConfig.h header note) is deferred work,
#   not a gap in this carve-out. src/**, include/**, config/**, launch/** stay in the tree
#   as the record for that work, uncompilable by design.
#
# generate_dynamic_reconfigure_options(config/Hoverboard.cfg) is gone with the driver:
# dynamic_reconfigure has no Jazzy release in this image (measured: dpkg grep rc=1 in the
# dev pin). config/Hoverboard.cfg stays as the record of that parameter surface, like
# src/mower_logic/cfg/MowerLogic.cfg does for mower_logic.

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Listed explicitly rather than globbed (mower_msgs convention): an interface that is not
# named here is silently missing from the generated package, and the failure surfaces in a
# consumer, not here.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HoverboardState.msg"
  "msg/HoverboardStateStamped.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
