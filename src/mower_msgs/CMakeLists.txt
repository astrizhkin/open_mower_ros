cmake_minimum_required(VERSION 3.8)
project(mower_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Listed explicitly rather than globbed: an interface that is not named here is silently
# missing from the generated package, and the failure surfaces in a consumer, not here.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ESCStatus.msg"
  "msg/HighLevelStatus.msg"
  "msg/Perimeter.msg"
  "msg/Status.msg"
  "srv/EmergencyModeSrv.srv"
  "srv/GPSControlSrv.srv"
  "srv/HighLevelControlSrv.srv"
  "srv/MowerControlSrv.srv"
  "srv/PerimeterControlSrv.srv"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
