cmake_minimum_required(VERSION 3.16)
project(hwcomm_proxy)

# The serial seam for record/replay (task-63; hardware-ladder step H2, h2-brief §2).
# A library package: three backends behind one interface, plus the record-mode tap.
# No node, no product entry point — the drivers own the nodes, and H2 ships no product
# node (h2-brief §1/§5 "nodes: unchanged").

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hwcomm_msgs REQUIRED)
# `serial` is the vendored ament package, linked with ament_target_dependencies because it
# exports the legacy way (include + library, no namespaced `serial::serial` target — H0
# review N1, and h2-brief §6.4 says do not invent one here either).
find_package(serial REQUIRED)

add_library(${PROJECT_NAME}
  src/serial_tap.cpp
  src/proxy_serial.cpp
  src/publishing_port.cpp
  src/replay_port.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hwcomm_msgs
  serial
)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include
)

# Export the same way `serial` does (H0 convention): include + library. The dependency
# export is what makes a consumer's `find_package(hwcomm_proxy)` pull the message
# typesupport and the vendored library, so drivers do not have to re-declare them.
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rclcpp hwcomm_msgs serial)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # The seam's own contract: fixture parsing (including the refusals), the replay semantics
  # (partial reads, timeout-then-empty, captured writes), and the record-mode tap seen from
  # a real in-process subscriber on the pinned topic.
  #
  # This test writes its OWN tiny probe fixtures into a temp directory instead of reaching
  # into another package's test data: the VESC protocol fixtures belong to `vesc_driver`
  # (fixtures-doc §3 home rule), and a seam test that depends on a consumer's files would
  # break when that package's scenarios move.
  ament_add_gtest(seam_test test/seam_test.cpp)
  if(TARGET seam_test)
    target_link_libraries(seam_test ${PROJECT_NAME})
    ament_target_dependencies(seam_test rclcpp hwcomm_msgs serial)
  endif()
endif()

ament_package()
