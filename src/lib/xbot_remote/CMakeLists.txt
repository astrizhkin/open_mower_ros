cmake_minimum_required(VERSION 3.11)
include(FetchContent)
project(xbot_remote)

## Compile as C++17
add_compile_options(-std=c++17)

## One package, two build systems.
##
## The ROS 1 path below is exactly what it was: `catkin_make` on this checkout has
## to stay green (plan section 3 - no big-bang branch). The ROS 2 path is taken only
## when ament_cmake is findable, which is how colcon reaches this package: colcon
## reads package_ament_cmake.xml instead of package.xml for an ament_cmake build.
## Same source file, same wire protocol, two node APIs.
find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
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

if(ament_cmake_FOUND)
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
