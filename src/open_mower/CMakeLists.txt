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
  # The *.launch files under launch/ are the ROS 1 roslaunch tree (24 files: launch/*.launch,
  # launch/include/*.launch, launch/debug/*.launch). This branch is ROS 2 only (§7.1.1): the
  # product start is launch/ros2/open_mower.launch.py, and no ROS 2 launch file includes a
  # *.launch — a grep of launch/ros2/ finds one, and it is a comment at
  # ros2/move_around.launch.py:23. They stay in the tree as the migration reference that the
  # env-contract tables in launch/README.md and launch/ros2/om_env.py are transcribed from, but
  # they are not product and must not be installed, for two reasons that are one defect:
  #   1. `ros2 launch <pkg> <name>` resolves the name by exact match over the whole share
  #      directory with no extension appended (ros2launch/api/api.py,
  #      get_share_file_path_from_package), so an installed launch/open_mower.launch is what the
  #      start command reaches — ahead of launch/ros2/open_mower.launch.py.
  #   2. launch/include/_move_base.launch:18 and :21 load params/move_base_flex.yaml and
  #      params/global_planner_params.yaml, which this branch deleted in 72eaacd. An installed
  #      launch file naming files the package does not ship is a graph that cannot start, and a
  #      grep for move_base_flex finds it looking live.
  # PATTERN matches complete names at the end of the full path, so "*.launch" excludes exactly
  # those 24 files and no *.launch.py. Deleting the ROS 1 tree from the branch is the end state
  # and is a separate task; it must land before any final port is cut into WORKING_BRANCH.
  PATTERN "*.launch" EXCLUDE
)

ament_package()
