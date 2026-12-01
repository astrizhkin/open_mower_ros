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

find_package(
        Boost
)

find_package(websocketpp REQUIRED)


###########
## Build ##
###########

# Fetch JSON
FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
FetchContent_MakeAvailable(json)

add_executable(xbot_remote
        src/xbot_remote.cpp)

ament_target_dependencies(xbot_remote rclcpp geometry_msgs)
target_link_libraries(xbot_remote nlohmann_json::nlohmann_json websocketpp::websocketpp)

install(TARGETS xbot_remote
        DESTINATION lib/${PROJECT_NAME})

ament_package()
