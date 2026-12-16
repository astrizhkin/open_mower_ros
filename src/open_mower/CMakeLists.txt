cmake_minimum_required(VERSION 3.8)
project(open_mower)

# ament_cmake, not catkin. This package compiles nothing: it *ships* the launch tree and the
# parameter files, and until now it was never installed anywhere, so `ros2 launch open_mower
# <file>` could not resolve it and the product could not be started the way ROS 1 starts it.
# Every gate run to date reached these files by path — a launch file executed by path is not a
# product start.
find_package(ament_cmake REQUIRED)

# The launch tree finds its own resources by walking up from launch/om_env.py
# (OPEN_MOWER_DIR -> params/, launch/, rviz/), so the install layout must preserve those
# directories as siblings under share/open_mower. Verified by installing and then resolving,
# not by reading this file.
install(
  DIRECTORY launch params rviz config
  DESTINATION share/${PROJECT_NAME}
  # A `tools/` directory under launch/ is test scaffolding, not product, and must not ride into the
  # install prefix as a by-product of installing launch/. It is a GUARD PATTERN, not a description of
  # what exists here: as of the owner ruling of 2026-12-16 (board task-144) there is no launch/tools/
  # in this repository at all — the readiness gate's manifest reader, the dependency cross-check, the
  # expected-node lists and their companions moved to team/epic/epic-1-ros2/tools/, outside the tree.
  # They never rode in while they were here (this pattern is why), which is why their move changes
  # nothing an installed product sees. The pattern stays so that if a tools/ ever appears under
  # launch/ again, it stays out of the install prefix; if a future gate ever needs to run from an
  # installed prefix, that is a decision to make explicitly, not one to take quietly here.
  PATTERN "tools" EXCLUDE
  # The *.launch files under launch/ are ROS 1 roslaunch behaviour specs kept as holds, not
  # product. task-83 deleted 20 of the 24 (the GREEN ledger in
  # team/epic/epic-1-ros2/acceptance/R86/review.md); four survive at launch/include/:
  # _odrive_can4x4, _hoverboard4x4, _gps (behavioural holds — F2 param pile, F15/F13/F19)
  # and _ntrip_client.launch, kept because the held _gps.launch includes it (line 7).
  # This branch is ROS 2 only (§7.1.1): the product start is
  # launch/open_mower.launch.py, and no ROS 2 launch file includes a
  # *.launch — a grep of launch/ finds one, and it is a comment at
  # move_around.launch.py:27. The survivors stay in the tree as the behavioural spec their
  # named blockers must land against before they too go; the env-contract tables in
  # launch/README.md and launch/om_env.py are transcribed from the full XML tree as it
  # stood at ros2_dev @ 27eb49254a6a (deleted files: `git show` at that commit), but
  # they are not product and must not be installed, for two reasons that are one defect:
  #   1. `ros2 launch <pkg> <name>` resolves the name by exact match over the whole share
  #      directory with no extension appended (ros2launch/api/api.py,
  #      get_share_file_path_from_package), so an installed launch/include/_gps.launch (or
  #      any other XML name) is what a start command could reach — same-name collisions are
  #      how a roslaunch file shadows the python graph.
  #   2. launch/include/_move_base.launch:18 and :21 — deleted by task-83 — used to load
  #      params/move_base_flex.yaml and params/global_planner_params.yaml, which this branch
  #      deleted in 72eaacd. That reason is now history; the exclusion pattern stays because
  #      reason 1 outlives every XML survivor.
  # PATTERN matches complete names at the end of the full path, so "*.launch" excludes exactly
  # the surviving *.launch files and no *.launch.py.
  PATTERN "*.launch" EXCLUDE
)

ament_package()
