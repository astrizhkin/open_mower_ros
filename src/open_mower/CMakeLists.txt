cmake_minimum_required(VERSION 3.8)
project(open_mower)

# ament_cmake, not catkin. This package compiles nothing: it *ships* the launch tree and the
# parameter files, and until now it was never installed anywhere, so `ros2 launch open_mower
# <file>` could not resolve it and the product could not be started the way ROS 1 starts it.
# Every gate run to date reached these files by path — a launch file executed by path is not a
# product start.
find_package(ament_cmake REQUIRED)

# The launch tree finds its own resources by walking up from launch/ros2/om_env.py
# (OPEN_MOWER_DIR -> params/, launch/ros2/, rviz/), so the install layout must preserve those
# directories as siblings under share/open_mower. Verified by installing and then resolving,
# not by reading this file.
install(
  DIRECTORY launch params rviz config
  DESTINATION share/${PROJECT_NAME}
  # launch/tools/ is test scaffolding — the readiness gate, the expected-node lists, the env
  # parity checker and their generators. It is not part of the product and must not ride into
  # the install prefix as a by-product of installing launch/. The gate runs from the source
  # tree; if it ever needs to run from an installed prefix, that is a decision to make
  # explicitly, not one to take quietly here.
  PATTERN "tools" EXCLUDE
)

ament_package()
