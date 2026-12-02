cmake_minimum_required(VERSION 3.8)
project(xbot_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Every interface is listed explicitly. rosidl does not glob, and a file that is not
# named here is silently absent from the generated package - which is how a message
# package "builds green" while a consumer fails at runtime.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AbsolutePose.msg"
  "msg/ActionData.msg"
  "msg/ActionInfo.msg"
  "msg/ActionRequest.msg"
  "msg/ActionResponse.msg"
  "msg/GNSSInfo.msg"
  "msg/Map.msg"
  "msg/MapArea.msg"
  "msg/MapOverlay.msg"
  "msg/MapOverlayPolygon.msg"
  "msg/RobotState.msg"
  "msg/SensorDataDouble.msg"
  "msg/SensorDataString.msg"
  "msg/SensorInfo.msg"
  "srv/RegisterActionsSrv.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
