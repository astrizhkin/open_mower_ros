cmake_minimum_required(VERSION 3.8)
project(mower_map)

# ROS 2 (ament_cmake / colcon) port, task-263. The catkin form of this file is gone:
# there is no dual-compat conditional and no second manifest on this branch.

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_cv REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(xbot_msgs REQUIRED)
find_package(xbot_driver_gps REQUIRED)
find_package(robot_localization REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# OpenCV and nlohmann/json are ordinary CMake packages, not ament packages, so they are
# find_package()d and linked directly rather than passed to ament_target_dependencies.
find_package(OpenCV REQUIRED)
find_package(nlohmann_json REQUIRED)

# JSON comes from the distro package `nlohmann-json3-dev` (3.11.3-1 on noble), which is
# the SAME upstream version this build used to download. The previous file fetched
#   FetchContent_Declare(json URL .../releases/download/v3.11.3/json.tar.xz)
# which made every build of this package depend on network access to GitHub at compile
# time. A build that phones home during compilation cannot be built in a depot, and the
# dependency was already pinned to a version the distro ships, so the fetch is deleted
# rather than mirrored. If the apt candidate ever falls behind a version this code needs,
# that is a recipe decision to make out loud, not something to hide in a build file.

# The vendored Slic3r fork, consumed as a CMake package named `slic3r_wrapper` (the
# <name> in src/lib/Slic3r/package.xml — since 2026-12-23, board task-153, that manifest at
# the gitlink root IS the ament package this workspace builds; until then the build package
# was a separate wrapper at src/lib/slic3r_wrapper and the manifest at that path was the
# fork's catkin one, which this branch did not build). This is a PREREQUISITE, not something
# this branch
# provides: on the ROS 1 line the package was resolved as a catkin COMPONENT, and there is
# no ament-side equivalent yet. Owner ruling (2026-12-05): build the vendored library and
# keep the geometry calls exactly as they are; do NOT re-implement the wrapper on raw
# Clipper. So this line states what the consumer needs and nothing more.
#
# What `mower_map` actually needs from it, measured from the only file that uses it
# (src/mower_map_service.cpp):
#   header:            "ClipperUtils.hpp"  (flat on the include path, i.e.
#                      src/lib/Slic3r/xs/src/libslic3r/ must be an include directory)
#   transitively:      libslic3r.h, clipper.hpp, Polygon.hpp, MultiPoint.hpp, Point.hpp,
#                      ExPolygon.hpp, Surface.hpp
#   symbols used:      Slic3r::Polygon (points, area(), simplify(t, Polygons&)),
#                      Slic3r::Point, Slic3r::Polygons, Slic3r::scale_, Slic3r::unscale
#   link:              libslic3r (Polygon.cpp / MultiPoint.cpp / ClipperUtils.cpp and their
#                      transitive objects) plus the Clipper library the fork bundles
#   a trap for the packager: the unqualified names above work because
#                      xs/src/libslic3r/libslic3r.h ends with `using namespace Slic3r;`.
#                      Anything that hides that header behind a namespace-qualified
#                      wrapper changes this package's source, not just its link line.
#
# `libpolyclipping-dev` is NOT used here: the owner ruled that the vendored Clipper is the
# one that gets built, so the distro copy would be a second, different Clipper in the same
# binary.
# The node target sits behind an explicit option. It now defaults **ON**.
#
# It defaulted OFF because `slic3r_wrapper` was not resolvable in this tree — the work that
# builds it existed but was not merged into the integration branch. That reason expired:
# task-269 merged `src/lib/slic3r_wrapper`, an ament_cmake wrapper that builds the vendored
# fork and exports `slic3r_wrapper::slic3r_wrapper` exactly to the consumer contract written
# above (flat `xs/src/libslic3r/` include path, the fork's own bundled Clipper, unqualified
# names reachable via `using namespace Slic3r;`). An option whose stated reason has expired
# is scaffolding that hides a build gap, so the default follows the tree.
#
# The option is kept, not deleted, for one honest reason: a tree that does **not** carry a
# buildable `slic3r_wrapper` package — an older integration branch (before 2026-12-23 that
# meant one without the separate `src/lib/slic3r_wrapper` wrapper merged), or a partial
# checkout where `src/lib/Slic3r` was never fetched — can still
# build the rosidl half of this package with `-DMOWER_MAP_BUILD_NODE=OFF`. That is the same
# tree-relative statement as before, with the polarity reversed.
#
# Two build-step requirements the option does NOT cover, restated here because they bite
# (until 2026-12-23 both were written in src/lib/slic3r_wrapper/README.md — deleted by board
# task-153, revival `git show 7f9de50:src/lib/slic3r_wrapper/README.md`; the fork's root
# CMakeLists and this workspace's AGENTS pages carry them now):
#   1. `git submodule update --init src/lib/Slic3r` — the submodule is empty in a fresh
#      worktree. Since task-153 the pin's own manifest IS the package this package depends
#      on, so an unfetched pin removes it from the build entirely — the package-state census
#      goes red with its row absent and the find_package below fails — rather than tripping a
#      separate wrapper's FATAL_ERROR.
#   2. No build-time marker, since 2026-12-23: the pin sits on the fork's `ros2` branch,
#      whose root manifest is the ament package this build wants, and the duplicate-name
#      hazard ended with the deleted wrapper. (Era: `src/lib/Slic3r/COLCON_IGNORE` had to
#      exist at build time — the fork's then-catkin manifest declared the same package name,
#      and without the marker colcon died with `Duplicate package names not supported:
#      slic3r_wrapper` — and the marker lived inside a submodule, so it could not be
#      versioned from this repository.)
#
# Consequence, stated plainly: with the node built, `lib/mower_map/mower_map_service` is
# installed and the launch-level failure that named this package should stop naming it.
# Whether the product actually starts is a separate question with its own evidence; a green
# build is not proof of that.
option(MOWER_MAP_BUILD_NODE
  "Build the mower_map_service node. Requires the vendored Slic3r library (slic3r_wrapper) to be resolvable in this workspace." ON)

# Every interface is listed explicitly. rosidl does not glob, and a file that is not named
# here is silently absent from the generated package: the package still "builds green" and
# a consumer fails at compile time.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MapArea.msg"
  "srv/AddMowingAreaSrv.srv"
  "srv/AppendMapSrv.srv"
  "srv/ClearMapSrv.srv"
  "srv/ClearNavPointSrv.srv"
  "srv/ConvertToNavigationAreaSrv.srv"
  "srv/DeleteMowingAreaSrv.srv"
  "srv/GetDockingPointSrv.srv"
  "srv/GetMowingAreaSrv.srv"
  "srv/GetMowingAreasSrv.srv"
  "srv/NewMapSrv.srv"
  "srv/SetDockingPointSrv.srv"
  "srv/SetNavPointSrv.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

if(MOWER_MAP_BUILD_NODE)
  find_package(slic3r_wrapper REQUIRED)

  add_executable(mower_map_service
    src/mower_map_service.cpp
  )

  ament_target_dependencies(mower_map_service
    rclcpp
    rcl_interfaces
    std_msgs
    geometry_msgs
    nav_msgs
    sensor_msgs
    visualization_msgs
    tf2_geometry_msgs
    grid_map_core
    grid_map_cv
    grid_map_ros
    xbot_msgs
    xbot_driver_gps
    robot_localization
  )

  # Interfaces generated by this same package are reached through the typesupport target;
  # a plain ament_target_dependencies() on ${PROJECT_NAME} does not work from inside the
  # package that generates them.
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(mower_map_service "${cpp_typesupport_target}")
  target_link_libraries(mower_map_service
    ${OpenCV_LIBS}
    nlohmann_json::nlohmann_json
    slic3r_wrapper::slic3r_wrapper
    # GeographicLib, by plain link name. The linker, not a guess, forced this:
    # robot_localization's navsat_conversions.hpp is header-only and its inline functions
    # call GeographicLib::UTMUPS::Forward / Reverse and GeographicLib::MGRS::Forward /
    # Reverse, so the consumer must link the compiled library. robot_localization does NOT
    # export it — its ament export list contains `geographic_msgs`, which is a different
    # package and the obvious trap when reading that list. There is no
    # GeographicLibConfig.cmake in the dev image (checked), so find_package() is not
    # available; pkg-config reports `-lGeographicLib` and libGeographicLib.so is on the
    # default library path, which is what this name resolves to.
    #
    # WHY THIS IS SAFE AT RUNTIME, and why nobody should "fix" it into
    # find_library()/link_directories()/an rpath: the shared library is guaranteed to be
    # installed because `ros-jazzy-robot-localization` itself declares
    # `<depend>geographiclib</depend>` (checked in its shipped package.xml), and the
    # library file is owned by the distro package `libgeographiclib26`
    # (/usr/lib/x86_64-linux-gnu/libGeographicLib.so.26). So the same dependency that
    # supplies the header supplies the runtime library; the plain link name resolves
    # against the system library path that package installs into. If that dependency ever
    # goes away, this link breaks at build time on a developer's machine — which is the
    # right place to discover it — not at runtime on the mower.
    GeographicLib
  )
  target_include_directories(mower_map_service PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )

  install(TARGETS mower_map_service
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(WARNING
    "mower_map: the mower_map_service NODE IS NOT BUILT. Cause: the package "
    "slic3r_wrapper is not resolvable in THIS workspace, and the node's geometry calls "
    "come from it. Only the rosidl interfaces of this package are built. Re-check with "
    "-DMOWER_MAP_BUILD_NODE=ON once slic3r_wrapper is resolvable in the tree being built — "
    "since 2026-12-23 that means the Slic3r gitlink is fetched and its package built "
    "(era wording: once the wrapper package was merged). "
    "This is a blocked rung with a named cause, tracked in team/epic/epic-1-ros2; it is "
    "not a feature removal.")
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
