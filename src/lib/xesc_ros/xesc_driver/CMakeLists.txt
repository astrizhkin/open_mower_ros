cmake_minimum_required(VERSION 3.16)
project(xesc_driver)

# ROS 2 (Jazzy) port of the xesc family façade — hardware-ladder step H2, h2-brief §2/§3.2.
# Replaces the catkin file. The two variant drivers this used to link (xesc_2040_driver,
# xesc_yfr4_driver) are NOT dependencies: on this branch they were catkin packages under a
# COLCON_IGNORE and were deleted from the tree on 2026-12-15 by owner ruling (board task-136,
# VESC being the shipping hardware). The façade therefore dispatches to one driver and refuses
# every other type name — the refusal stays live because a deployed parameter file can still
# name a driver that is no longer in the tree.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(xesc_interface REQUIRED)
find_package(xesc_msgs REQUIRED)
find_package(vesc_driver REQUIRED)

add_library(${PROJECT_NAME}
  src/xesc_driver.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  xesc_interface
  xesc_msgs
  vesc_driver
)

# The bench node (h2-brief §3.2). Not a product node: no launch line in this tree starts it,
# and the product-form commander (mower_comms) is not ported here.
add_executable(${PROJECT_NAME}_node src/xesc_driver_node.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  std_msgs
  xesc_msgs
)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rclcpp xesc_interface xesc_msgs vesc_driver)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # 5 cases: the two named refusals, the unset-type refusal, "xesc_mini is accepted and
  # stays up on an absent port", and the delete-through-base call site.
  ament_add_gtest(facade_test test/facade_test.cpp)
  if(TARGET facade_test)
    target_link_libraries(facade_test ${PROJECT_NAME})
    ament_target_dependencies(facade_test rclcpp xesc_interface xesc_msgs)
  endif()
endif()

ament_package()
