cmake_minimum_required(VERSION 3.8)
project(xbot_driver_gps)

# INTERFACES ONLY ON THE ROS 2 LINE (coordinator ruling, task-263).
#
# This package owns exactly one interface file, srv/SetDatumSrv.srv, and nothing else:
# zero .msg, zero .action. `mower_map` includes the generated type at compile time and
# calls the service at runtime, so the type has to exist for the map service to build.
#
# The driver node itself is NOT built here. Its sources stay in src/ untouched, and no
# add_executable() is declared for them, so colcon configures and generates the interface
# and stops. This is the same exclusion mechanism task-259 used in mower_utils (exclude by
# CMake target selection, not by splitting the tree into a second one-file package), and
# tools/package_state.py already has a word for the result: `interfaces-only`, which the
# tool defines as "rosidl interfaces only, NO target, unbuilt sources present, therefore
# NOT a ported package". The ignore generator counts this package as kept, so the built
# count moves by one while the ported-package count does not.
#
# Why no split: a separate *_interfaces package would force the driver, when it is
# eventually ported, to re-point its include and its Request/Response names into a new
# namespace. Keeping the interface in its own package means zero source churn then.
#
# The driver's real dependencies (serial, NemaTode fetched from GitHub at build time,
# GeographicLib, rtcm_msgs, e3_lib, nmea_msgs) are deliberately NOT find_package()d here.
# Declaring them would make this package depend on things nothing in it uses, and would
# pull the network fetch back into the build. They are recorded in package.xml as a
# comment for whoever ports the node.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# The field names in srv/SetDatumSrv.srv are reproduced verbatim, including the upstream
# typo `longitute`. That name is on the wire: a client built against the ROS 1 definition
# sends `longitute`, and rosidl puts the field name straight into the serialised message.
# "Fixing" the spelling is a wire-format break, not a cleanup.
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetDatumSrv.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
