cmake_minimum_required(VERSION 3.16)
project(serial CXX)

# Vendored `wjwwood/serial` (MIT) wrapped as an ament_cmake package — hardware-ladder
# §5 step H0; the decision and the measurements behind it are plan.md §3b. The five
# source files are upstream's, byte for byte, from the pinned commit recorded in
# README.md and in the commit that added this package. Nothing in them is edited: the
# whole point of the vendoring is that the six `serial::Serial` call sites port with
# their I/O code unchanged (§3b.4), so a local patch here would be the defect.
#
# This file REPLACES upstream's CMakeLists.txt. Upstream used `find_package(catkin)`
# for packaging and install destinations only (§3b.4: "the library itself is
# add_library(${PROJECT_NAME} ${serial_SRCS}) over plain POSIX termios, with no Boost
# and no ROS dependency in the code") — ament_cmake does the same packaging here, and
# the library itself is unchanged. No dual-compat conditional (§7.1.1): this branch is
# ament-only.
#
# The three files upstream builds for other platforms, and the trio that backs the
# port-enumeration function, are deliberately NOT vendored:
#   src/impl/win.cc, include/serial/impl/win.h          — arm64 Linux only (§3b.4)
#   src/impl/list_ports/list_ports_{linux,osx,win}.cc   — nothing calls it
# Measured at the pinned commit, the enumeration function is
# `std::vector<PortInfo> serial::list_ports()` — declared in serial.h (line 771) and
# defined ONLY in those list_ports files. (plan §3b.3's table row calls this gap
# "`getPorts()`"; there is no symbol of that name at this commit — the row's point,
# "not used", is true, its symbol name is not. Recorded here so nobody goes looking
# for a `getPorts`.) `grep -rn list_ports src/` over this repository, excluding this
# package, returns nothing: the function is declared and never called, so leaving its
# definition out is safe, and a future call site would fail at LINK time rather than
# silently.

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)

# The two translation units upstream compiles for a POSIX target. `serial.cc` is the
# façade over the impl, `impl/unix.cc` is the termios implementation.
add_library(${PROJECT_NAME} SHARED
  src/serial.cc
  src/impl/unix.cc
)

# PUBLIC, not PRIVATE: every consumer compiles against these headers, and the include
# path has to keep the `serial/` prefix so `#include <serial/serial.h>` — the spelling
# all six call sites keep — resolves unchanged (§3b.3: "every one of them includes only
# <serial/serial.h>"). INSTALL_INTERFACE is bare `include`, because the install rule
# below puts the tree at `include/serial/…`; `include/${PROJECT_NAME}` here would make
# the compiler look for `include/serial/serial/serial.h`.
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# C++17, not C++11. Upstream's own CMakeLists pins NO standard (verified: no
# `CMAKE_CXX_STANDARD` and no `-std=` in the pinned commit), and this branch's direction
# of travel is away from `-std=c++11` assumptions (TEAM.md §Direction of travel). Jazzy's
# gtest needs C++17 anyway, and the five vendored files compile clean at it unchanged.
set_target_properties(${PROJECT_NAME} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)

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

# N2 (H0 review): the licence travels with the package. This is a vendored third-party
# library and the install space is where anyone shipping it looks; without this rule the
# licence text stays in the source tree while the built package carries only the
# ament package.xml `<license>` tag. Not part of the six blob-set files — a build-rule
# addition around them, which is what the review asked for (H2 carries it).
install(
  FILES LICENSE
  DESTINATION share/${PROJECT_NAME}
)

# What a consumer of this package gets: the headers and the library. No ROS runtime
# dependency is exported, because there is none to export — the package has no
# `find_package(rclcpp)`, no `ament_target_dependencies`, and no message or node
# targets (contract: hardware-ladder §5 H0 "No ROS dependency in the library").
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

if(BUILD_TESTING)
  # The pty loopback test — the acceptance line H0 names: open a pty pair, write and
  # read bytes, and show `setTimeout` bounds a read on a silent port. It is the
  # cheapest proof that the three API gaps which got `serial_driver` rejected (§3b.3)
  # are actually filled here: `setTimeout`, raw-pointer `read`/`write`, and `available`.
  # It also asserts the throwing contract the hot-plug reconnect loops depend on
  # (§3b.3: "That works because serial::Serial throws").
  #
  # Scaffolding, not product code: built only under BUILD_TESTING so it cannot ride
  # into the install prefix (§5 rule 19 / §7.3.2).
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(loopback_test test/loopback_test.cpp)
  if(TARGET loopback_test)
    target_link_libraries(loopback_test ${PROJECT_NAME})
  endif()
endif()

ament_package()
