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
# <name> in src/lib/Slic3r/package.xml). This is a PREREQUISITE, not something this branch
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
# The node target is behind an explicit option that defaults OFF, and that is a stop-gap
# with a named cause, not a permanent shape.
#
# Why it is OFF: `slic3r_wrapper` is not resolvable **in this tree**. The work that builds it
# exists, but it is not merged into the integration branch this branch is based on, so a
# `find_package` here would fail. Stating it tree-relative on purpose: a sentence like "the
# vendored Slic3r does not build on the ROS 2 line" is a claim about the project, it was
# already false elsewhere, and it would silently rot. This one is true or false depending
# only on what is merged here, and it goes away when the prerequisite is merged. Declaring
# the target anyway makes `colcon build` fail on a missing prerequisite, which says nothing
# about this port and will be read as a
# defect in it. Deleting the target would drop a feature, which is the mistake this branch
# is explicitly not allowed to repeat. So the target stays written out in full, and the
# option is the one line that changes when the prerequisite lands:
#     cmake -DMOWER_MAP_BUILD_NODE=ON
# The WARNING below is printed on every configure so the gap is visible in build output
# rather than discoverable only by someone looking for a missing executable.
#
# Consequence, stated plainly: with the node not built, nothing installs
# lib/mower_map/mower_map_service, so the product-form simulation start still fails naming
# `package 'mower_map' not found` at the launch level. The product-start failure marker does
# NOT move on this branch. The rosidl half of the port does build, and that is what this
# package contributes until Slic3r lands.
option(MOWER_MAP_BUILD_NODE
  "Build the mower_map_service node. Requires the vendored Slic3r library (slic3r_wrapper) to be resolvable." OFF)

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
    "-DMOWER_MAP_BUILD_NODE=ON once slic3r_wrapper is merged into the tree being built. "
    "This is a blocked rung with a named cause, tracked in team/epic/epic-1-ros2; it is "
    "not a feature removal.")
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
