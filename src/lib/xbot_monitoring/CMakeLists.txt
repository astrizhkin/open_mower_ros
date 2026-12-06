cmake_minimum_required(VERSION 3.11)
project(xbot_monitoring)
include(FetchContent)

## Compile as C++17
add_compile_options(-std=c++17)

# ROS 2 (ament) build — task-281. There is no catkin form of this file on this branch and no
# conditional that could carry one: the owner's ruling for HW_0.1.X_ROS2 is ROS 2 only, and a
# dual-compat CMakeLists is a merge blocker. `colcon build` is the only build gate.

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(xbot_msgs REQUIRED)
find_package(e3_lib REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS regex)

# Paho MQTT: C++ over C. Ubuntu's libpaho-mqttpp-dev ships the upstream config package and the
# imported target the ROS 1 build already used, so the link line is the same name — only the
# dependency KEYS in package.xml changed, because `paho-mqtt-cpp` has no rosdep rule (measured in
# the pinned image's rosdep db) and the production recipe makes an unresolvable key fatal.
find_package(PahoMqttCpp REQUIRED)
set(PahoMqttCpp_LIBRARIES PahoMqttCpp::paho-mqttpp3)

# Fetch JSON — UNCHANGED from the ROS 1 build, deliberately. Board task-51 records that this
# downloads nlohmann/json at configure time and so makes an offline build impossible; switching
# to the apt package (nlohmann-json3-dev 3.11.3-1, the same upstream version, already in the dev
# image) is a change someone else owns, and the dev-recipe comment says so in the same words.
FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
FetchContent_MakeAvailable(json)

###########
## Build ##
###########

add_executable(xbot_monitoring
        src/xbot_monitoring.cpp)
target_link_libraries(xbot_monitoring ${PahoMqttCpp_LIBRARIES} nlohmann_json::nlohmann_json Boost::regex)
ament_target_dependencies(xbot_monitoring
        rclcpp
        rcl_interfaces
        std_msgs
        geometry_msgs
        nav_msgs
        xbot_msgs
        e3_lib
)

add_executable(xbot_sensor_example
        src/xbot_sensor_example.cpp)
ament_target_dependencies(xbot_sensor_example
        rclcpp
        xbot_msgs
)

add_executable(heatmap_generator
        src/heatmap_generator.cpp)
target_link_libraries(heatmap_generator Boost::regex)
ament_target_dependencies(heatmap_generator
        rclcpp
        sensor_msgs
        xbot_msgs
        grid_map_core
        grid_map_ros
        grid_map_msgs
)

install(TARGETS xbot_monitoring
        xbot_sensor_example
        heatmap_generator
        DESTINATION lib/${PROJECT_NAME}
)

ament_package()
