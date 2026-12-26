# mower_gazebo — M1 skeleton (board task-158, PLAN-v2 §1 M1).
#
# `find_package` ONLY ament_cmake, and that is load-bearing, not laziness: this package must
# build in the DEV-PIN chain image, which carries no gz stack at all (T155 §2 pin table — the gz
# stack lives in the desktop base the twin builds on). Anything that `find_package`s gz here
# would red the cold chain before M2 ever writes a line of C++ against gz. The C++ bridge nodes
# (D-6) land in M2 with their own find_package and their own build deps, at which point the
# dev-pin consequence is re-measured, not assumed.
cmake_minimum_required(VERSION 3.8)
project(mower_gazebo)

find_package(ament_cmake REQUIRED)

# Assets and the placeholder launch entry install verbatim into the share dir:
#   launch/sensors.launch.py  M1 placeholder (starts nothing yet — M2 fills it; see the file)
#   urdf/urdf-sim.xml         STRIGA urdf + tof_0..4 at the exact uss_0..4 origins (M1's main
#                             product; drift story + re-sync procedure in README.md)
#   worlds/obstacles.sdf      starter world (plan §1 row 2: physics/user-commands/scene-
#                             broadcaster/sensors-ogre2 + ground + light + wall + offset box)
#   config/                   placeholder dir — the bridge config table (plan D-3) lands in M3
install(DIRECTORY launch urdf worlds config
  DESTINATION share/${PROJECT_NAME})

ament_package()
