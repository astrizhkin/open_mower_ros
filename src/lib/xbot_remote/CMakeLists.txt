cmake_minimum_required(VERSION 3.11)
include(FetchContent)
project(xbot_remote)

## Compile as C++17
add_compile_options(-std=c++17)

## One build system: ament_cmake.
##
## This file used to carry a catkin branch behind -DXBOT_ROS2, defaulting from
## $ENV{ROS_VERSION}. The owner ruled it out on the ROS 2 branch: "there is no need
## to keep the code ROS1 and ROS2 compatible. ROS2 branch is only for ROS2." So the
## gate, the catkin find_package, the catkin_package() call and the policy trap the
## gate needed are all gone, and package.xml now declares
## <build_type>ament_cmake</build_type> with format="3".
##
## That removes a whole class of failure this file used to document at length. With
## no build_type in package.xml, colcon read the default (`catkin`) and built the
## package through its plain-CMake path, so `source install/setup.bash` put ZERO
## entries on AMENT_PREFIX_PATH even though the build and the ament index marker
## succeeded; the evidence scripts had to source the package-level local_setup.bash
## as a workaround. With the manifest declaring ament_cmake, colcon uses the ament
## package hook and the workspace setup is correct. The workaround is deleted below,
## not kept "just in case".
##
## What this means for the other branch, stated so nobody re-litigates it:
## `catkin_make` on this checkout now fails, and that is expected, not a defect.
## This branch is ROS 2 only; the ROS 1 build lives on the flat ROS 1 branch. The
## only build gate here is colcon.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

# No find_package(Boost) here, deliberately. The one this file used to carry had no
# REQUIRED, no COMPONENTS and its result was never read - `Boost_FOUND` was never
# tested and no Boost target was ever linked, so it could not fail the build, could
# not succeed at anything, and its only observable effect was to make the manifest's
# libboost-dev look like a CMake requirement. Boost reaches this target through
# websocketpp: `find_package(websocketpp REQUIRED)` loads websocketpp's config, which
# finds Boost and carries its interface through the imported target that
# target_link_libraries below already links. Removing the dead call removes a
# half-statement; the dependency itself stays declared in package.xml, where rosdep
# reads it.
find_package(websocketpp REQUIRED)


###########
## Build ##
###########

# JSON: a deliberate pin, not an accident of convenience.
#
# This is a build-time fetch from github.com, and it sits in the path the product
# image build takes, so it is stated rather than glossed. What is pinned and why:
# nlohmann/json 3.11.3, the release whose BSON behaviour the M1.1 evidence run
# exercised (the joystick frames on port 9002 are BSON).
#
# What the pin is NOT, said plainly so nobody defends it on a false claim: it is not
# buying a version the distro cannot provide. Verified in striga-ros2-dev:jazzy
# (Ubuntu 24.04) on 2026-12-01: `apt-cache policy nlohmann-json3-dev` gives candidate
# **3.11.3-1** - the same upstream release - and the rosdep key `nlohmann-json-dev`
# resolves to that apt package (`rosdep resolve --rosdistro jazzy nlohmann-json-dev`
# -> `nlohmann-json3-dev`). So the cheaper shape is an apt dependency: no network at
# build time, no tarball, and the warning below disappears with it.
#
# It is not switched to apt in this commit for one reason, and it is not a code
# reason: the dev image does not install nlohmann-json3-dev, and image changes are
# outside this task's scope right now. The change, when that scope opens, is two
# lines - `find_package(nlohmann_json REQUIRED)` here (the apt package ships
# nlohmann_jsonConfig.cmake and the nlohmann_json::nlohmann_json target this file
# already links) and the apt package in the image. Until then the fetch stays, the
# version stays pinned, and the timestamp policy is set explicitly so the configure
# step does not print a warning that reads like a defect. DOWNLOAD_EXTRACT_TIMESTAMP
# needs CMake >= 3.24; the build path on this branch is the jazzy image, which
# configures with CMake 3.28 (seen in the colcon output path
# /usr/share/cmake-3.28/Modules/FetchContent.cmake).
FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(json)

add_executable(xbot_remote
        src/xbot_remote.cpp)

ament_target_dependencies(xbot_remote rclcpp geometry_msgs)
target_link_libraries(xbot_remote nlohmann_json::nlohmann_json websocketpp::websocketpp)

install(TARGETS xbot_remote
        DESTINATION lib/${PROJECT_NAME})

ament_package()
