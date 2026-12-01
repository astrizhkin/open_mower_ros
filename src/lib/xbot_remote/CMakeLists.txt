cmake_minimum_required(VERSION 3.11)
include(FetchContent)
project(xbot_remote)

## Compile as C++17
add_compile_options(-std=c++17)

## One package, two build systems - chosen EXPLICITLY, not by what is findable.
##
## Which side builds is decided by `-DXBOT_ROS2=ON`, defaulting to the ROS_VERSION
## of the environment. Choosing it by `find_package(ament_cmake QUIET)` success was
## the first version and it is wrong in two ways: a catkin workspace that happens to
## have a ROS 2 install on CMAKE_PREFIX_PATH would silently build the ROS 2 variant,
## and it implied that colcon knew which variant this was. It does not.
##
## What colcon actually does with this package, verified in striga-ros2-dev:jazzy
## (colcon-core 0.21.3, colcon-ros 0.5.0, catkin_pkg 1.1.1): it reads package.xml,
## which has no <build_type> element, so catkin_pkg reports the default - `catkin` -
## and colcon builds the package through its plain-CMake path. There is no second
## manifest involved: a file named package_ament_cmake.xml is read by nothing (zero
## hits for that name anywhere in colcon's or ROS's own trees), and it was removed
## for that reason. The ROS 2 variant exists purely because this CMakeLists asks for
## it.
##
## The consequence, so nobody is surprised a second time: because colcon does not
## identify this as an ament package, `source install/setup.bash` puts ZERO entries
## on AMENT_PREFIX_PATH even though the build and the ament index marker succeed.
## Sourcing the package-level `install/<pkg>/share/<pkg>/local_setup.bash` puts one.
## The evidence scripts do that. It is a workaround, not a fix - the fix would make
## package.xml declare build_type ament_cmake, and that was tried and breaks the ROS
## 1 build: catkin_make then refuses the whole workspace with "This workspace
## contains non-catkin packages in it, and catkin cannot build a non-homogeneous
## workspace without isolation". Since `catkin_make` on this checkout has to stay
## green (plan section 3), the packaging question is structural and belongs to the
## plan, not to a CMakeLists.
##
## Same source file, same wire protocol, two node APIs.
## Default to the ROS version of the environment so the ordinary flows need no
## flags, while an explicit -DXBOT_ROS2=ON/OFF always wins over the default.
##
## Deliberately not `option()`: this project sets cmake_minimum_required(3.11), so
## policy CMP0077 is OLD and `option()` overwrites a normal variable of the same
## name with its cache default. The first version of this gate used option() and
## silently built the catkin variant in a ROS 2 environment - the failure was
## `Could not find a package configuration file provided by "catkin"`, which is a
## confusing way to say "the switch defaulted and then lost".
## Known rough edge, deliberately not coded around: a -DXBOT_ROS2=OFF left in
## CMakeCache.txt outlives the environment that set it, so a build directory reused
## across a ROS 1/ROS 2 switch keeps the old variant even though ROS_VERSION now
## says otherwise. The cure is a fresh build directory (or `cmake -UXBOT_ROS2 .`).
## A warning when the cache disagrees with $ENV{ROS_VERSION} is the right fix and
## belongs with whichever task next touches this file - not a silent re-default,
## which would make the cache lie in the other direction.
if(DEFINED XBOT_ROS2)
    # -DXBOT_ROS2=ON/OFF on the command line wins.
elseif(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "2")
    set(XBOT_ROS2 ON)
else()
    set(XBOT_ROS2 OFF)
endif()
if(XBOT_ROS2)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(geometry_msgs REQUIRED)
else()
    find_package(catkin REQUIRED COMPONENTS
            xbot_msgs
            roscpp
            geometry_msgs
            std_msgs
            )


    catkin_package(

    )
endif()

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

if(XBOT_ROS2)
    add_executable(xbot_remote
            src/xbot_remote.cpp)

    # The source selects its node API on this define; the websocket/BSON half is
    # shared and must not be forked into two files that can drift apart.
    target_compile_definitions(xbot_remote PRIVATE XBOT_ROS2=1)

    ament_target_dependencies(xbot_remote rclcpp geometry_msgs)
    target_link_libraries(xbot_remote nlohmann_json::nlohmann_json websocketpp::websocketpp)

    install(TARGETS xbot_remote
            DESTINATION lib/${PROJECT_NAME})

    ament_package()
else()
    include_directories(
            # include
            ${catkin_INCLUDE_DIRS}
    )

    add_executable(xbot_remote
            src/xbot_remote.cpp)


    add_dependencies(xbot_remote ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS})
    target_link_libraries(xbot_remote ${catkin_LIBRARIES} nlohmann_json::nlohmann_json websocketpp::websocketpp)
endif()
