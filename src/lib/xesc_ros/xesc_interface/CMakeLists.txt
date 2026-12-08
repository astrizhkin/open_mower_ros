cmake_minimum_required(VERSION 3.16)

project(xesc_interface)

# ROS 2 (Jazzy) port of the header-only xESC driver interface — hardware-ladder §5 step H1,
# brief h1-brief-2026-12-08.md §2. This file REPLACES the catkin one (`catkin_package(
# INCLUDE_DIRS include)` + the `CATKIN_PACKAGE_INCLUDE_DESTINATION` install); ament does the
# same two things — put the headers on the include path, export them — and nothing else.
#
# HEADER-ONLY BY DESIGN, AND IT STAYS THAT WAY: there is no add_library and no
# ament_export_libraries, because the package has never had a translation unit. The four pure
# virtuals are the compile-time contract H2's driver implements, so the value of this package
# is its headers and the `xesc_msgs` dependency that makes them compile.
#
# H1 ships no executable and performs no device I/O; the only target below is a test, and it is
# BUILD_TESTING-gated so it cannot ride into an install prefix (§5 rule 19 / §7.3.2).

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(xesc_msgs REQUIRED)
find_package(rosidl_default_runtime REQUIRED)

install(
  DIRECTORY include/
  DESTINATION include
)

# The header includes a generated `xesc_msgs` type, so the msgs package has to be exported as
# a dependency of this one — not just depended on here — otherwise a consumer of
# xesc_interface is left to find xesc_msgs itself. That is the ROS 1 latent bug (the catkin
# manifest declared no dependency at all) this step fixes; see package.xml.
ament_export_include_directories(include)
ament_export_dependencies(xesc_msgs rosidl_default_runtime)

if(BUILD_TESTING)
  # L-C gate for H1 (brief §4): in-process only, no device, no graph, no fixture. It proves
  # two things the later steps depend on: that the message constants survive generation
  # (they are the safety vocabulary H2's firmware gate and H5's emergency path compare
  # against), and that the four-virtual contract is constructible through a base pointer —
  # which is exactly the shape H2's driver is built in.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(interface_smoke_test test/interface_smoke_test.cpp)
  if(TARGET interface_smoke_test)
    # The package has no library target to inherit include dirs from (header-only), so the
    # test asks for this package's own headers directly — which is also what makes the test
    # prove the header compiles STANDALONE, rather than only as a side effect of a consumer's
    # include path.
    target_include_directories(interface_smoke_test PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    ament_target_dependencies(interface_smoke_test xesc_msgs)
  endif()
endif()

ament_package()
