cmake_minimum_required(VERSION 3.16)
project(xbot_driver_gps)

# ROS 2 (Jazzy) port of the GPS driver + radio node — hardware-ladder step H4
# (h4-brief-2026-12-08.md). This file replaces the task-263 interfaces-only form:
# the interface stays EXACTLY where it was (same package, same spelling, the
# `longitute` typo preserved — it is on the wire) and the two node targets the
# carve-out withheld are now declared and installed: names pinned by the launch
# tree (`_gps.launch.py:77,:97`) and by EXPECTED_NODES.hardware.txt:20-21.
#
# NemaTode returns to the build by OWNER decision (ladder G2): the fetch is the
# pre-port catkin shape at `fbcabca^` — GitHub repo, pinned commit, shallow off,
# install step skipped, direct static-library link. package README names this
# hazard ("will return the moment the node target is written"); it returns here.
# A failed fetch is an environment failure — report it, do not vendor, do not
# edit this file to dodge it.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(xbot_msgs REQUIRED)
find_package(serial REQUIRED)
find_package(robot_localization REQUIRED)
find_package(e3_lib REQUIRED)
find_package(hwcomm_proxy REQUIRED)
find_package(rtcm_msgs REQUIRED)
find_package(nmea_msgs REQUIRED)
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)

# Geographiclib installs FindGeographicLib.cmake to this non-standard location
# (the pre-port catkin file carried the same line; measured still true of the
# libgeographiclib-dev deb in the pinned dev image).
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "/usr/share/cmake/geographiclib/")
find_package(GeographicLib REQUIRED)

# The field names in srv/SetDatumSrv.srv are reproduced verbatim, including the upstream
# typo `longitute`. That name is on the wire: a client built against the ROS 1 definition
# sends `longitute`, and rosidl puts the field name straight into the serialised message.
# "Fixing" the spelling is a wire-format break, not a cleanup.
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetDatumSrv.srv"
)

# ── NemaTode, fetched at build time (ladder G2 — see file header) ──────────
include(ExternalProject)
set(EP_NEMATODE "NemaTode")
ExternalProject_Add(
        ${EP_NEMATODE}

        PREFIX ${CMAKE_CURRENT_BINARY_DIR}/${EP_NEMATODE}
        GIT_REPOSITORY https://github.com/astrizhkin/NemaTode
        GIT_TAG 66cc95850cda40b4a29e513ba455848217cc900b
        GIT_SHALLOW OFF

        BUILD_ALWAYS OFF

        INSTALL_COMMAND cmake -E echo "Skipping install step."

        CMAKE_CACHE_ARGS
        BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> --config Release
)
ExternalProject_Get_property(${EP_NEMATODE} SOURCE_DIR)
ExternalProject_Get_property(${EP_NEMATODE} BINARY_DIR)

# ── The GPS driver node ─────────────────────────────────────────────────────
add_executable(driver_gps_node
        src/driver_gps_node.cpp
        src/gps_log.h
        src/devices/gps_device.cpp
        src/devices/gps_device.h
        src/devices/serial_gps_device.cpp
        src/devices/serial_gps_device.h
        src/devices/tcp_gps_device.cpp
        src/devices/tcp_gps_device.h
        src/interfaces/gps_interface.cpp
        src/interfaces/gps_interface.h
        src/interfaces/nmea_gps_interface.cpp
        src/interfaces/nmea_gps_interface.h
        src/interfaces/ublox_gps_interface.cpp
        src/interfaces/ublox_gps_interface.h
        src/interfaces/ubx_datatypes.h
)
target_include_directories(driver_gps_node PRIVATE ${SOURCE_DIR}/include)
ament_target_dependencies(driver_gps_node
  rclcpp std_msgs sensor_msgs geometry_msgs tf2 tf2_geometry_msgs
  xbot_msgs serial robot_localization hwcomm_proxy rtcm_msgs nmea_msgs Boost
)
# Own generated interface (the package both generates and uses SetDatumSrv — no
# include/name churn was needed when the node was ported, which was the point of
# keeping the interface in this package at task-263): link the C++ typesupport.
target_link_libraries(driver_gps_node
  ${PROJECT_NAME}__rosidl_typesupport_cpp
  ${GeographicLib_LIBRARIES}
  ${BINARY_DIR}/libNemaTode.a
  Threads::Threads
)
add_dependencies(driver_gps_node ${EP_NEMATODE} ${PROJECT_NAME}__rosidl_typesupport_cpp)

# ── The radio node ──────────────────────────────────────────────────────────
add_executable(radio_node
        src/radio_node.cpp
        src/radio/rtcmparser.cpp
        src/radio/rtcmparser.h
)
ament_target_dependencies(radio_node
  rclcpp std_msgs rtcm_msgs e3_lib hwcomm_proxy
)
target_link_libraries(radio_node Threads::Threads)

install(
  TARGETS driver_gps_node radio_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # h4-brief §4 suite floors. In-process, no pty, no NET_ADMIN: the unit-level byte
  # source is the frozen hwcomm_proxy ReplayPort over the authored fixtures in
  # test/data/ (fixtures grammar: synthetic-fixtures-2026-12-08.md §2). The
  # pty/graph bring-up legs are deliberately NOT ctest entries — they are the named
  # gates under team/epic/.../acceptance/H4/ so "could not ask" stays distinguishable
  # from failure (H3 precedent).

  # gps_seam_test (floor 5): the §3.1 call order incl. the lvalue setTimeout idiom;
  # read-chunk concatenation == fixture byte-for-byte; write passthrough byte-identical;
  # invalid device_type -> named refusal rc 2 (the built binary, subprocess).
  #
  # The "deliberately NOT ctest entries" sentence above owns the fixture BYTE-source legs
  # (all four suites feed fixtures, never live devices, into in-process parsers). The
  # datum_service_test block below is the one §4 leg whose subject is a running product
  # node + service pair, where a ctest failure is already loud — that distinction, not a
  # reversal of the H3 precedent.
  ament_add_gtest(gps_seam_test test/gps_seam_test.cpp
    src/devices/gps_device.cpp
    src/devices/serial_gps_device.cpp
  )
  if(TARGET gps_seam_test)
    ament_target_dependencies(gps_seam_test rclcpp serial hwcomm_proxy)
    target_link_libraries(gps_seam_test Threads::Threads)
    target_compile_definitions(gps_seam_test PRIVATE
      GPS_DRIVER_BINARY="$<TARGET_FILE:driver_gps_node>"
      GPS_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    add_dependencies(gps_seam_test driver_gps_node)
  endif()

  # driver_parse_test (floor 4): fixture -> the node's real parser path (NmeaGpsInterface
  # over the same device + ReplayPort the product uses); NMEA fix -> pose fields match the
  # fixture's authored lat/lon; short_no_fix -> no fresh valid publish; datum-missing
  # (absolute mode) -> named refusal rc 2; the F-4 bound assertion for file-mode EOF
  # (node does not exit; no stale fix republished as fresh).
  ament_add_gtest(driver_parse_test test/driver_parse_test.cpp
    src/devices/gps_device.cpp
    src/devices/serial_gps_device.cpp
    src/interfaces/gps_interface.cpp
    src/interfaces/nmea_gps_interface.cpp
  )
  if(TARGET driver_parse_test)
    target_include_directories(driver_parse_test PRIVATE ${SOURCE_DIR}/include)
    ament_target_dependencies(driver_parse_test
      rclcpp std_msgs sensor_msgs geometry_msgs robot_localization serial hwcomm_proxy)
    # GeographicLib because the parse path reaches it: navsat_conversions.h (inlined) calls
    # UTMUPS::Forward/MGRS::Forward from gps_interface.cpp and nmea_gps_interface.cpp, exactly
    # as it does for the node target — the test target has to carry the same link line.
    target_link_libraries(driver_parse_test
      ${BINARY_DIR}/libNemaTode.a ${GeographicLib_LIBRARIES} Threads::Threads)
    target_compile_definitions(driver_parse_test PRIVATE
      GPS_DRIVER_BINARY="$<TARGET_FILE:driver_gps_node>"
      GPS_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    add_dependencies(driver_parse_test driver_gps_node)
  endif()

  # radio_test (floor 5): fixture -> the node's own scanner (RTCMParser, the real
  # rtcmparser.cpp): rtcm_in frames byte-equal; crc_corrupt frame dropped (invalid_count,
  # no callback); silence -> bounded empty reads, loop alive; tx_e3 wire bytes (0xE3 +
  # 2-byte len + sender + CRC-24Q via the SAME e3_lib::e3::crc24q the node links)
  # round-trip through the scanner; missing port/baud -> named refusal rc 1 (binary).
  ament_add_gtest(radio_test test/radio_test.cpp
    src/radio/rtcmparser.cpp
  )
  if(TARGET radio_test)
    ament_target_dependencies(radio_test rclcpp e3_lib hwcomm_proxy)
    target_link_libraries(radio_test Threads::Threads)
    target_compile_definitions(radio_test PRIVATE
      RADIO_BINARY="$<TARGET_FILE:radio_node>"
      RADIO_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    add_dependencies(radio_test radio_node)
  endif()

  # datum_service_test — the §4 `gps__datum_needs_set__auth` leg, closed on the H4 review
  # fix round (review.md note 2 / task-72): the set_datum CALL proof. The built
  # driver_gps_node runs as a subprocess over a fixture-fed pty (never device_type=file —
  # task-71, raw/11-12), and an in-process rclcpp client carries the frozen mower_map
  # literal `xbot_driver_gps/set_datum` verbatim, joining at the launch file's remapped
  # wire name. The round trip is asserted for real (the empty Response arrives) and each
  # branch is pinned by effect + named line, because on Jazzy the inherited `return
  # false` channel is DEAD — rclcpp always sends (raw/45a measured it failing the ROS 1
  # expectation; the test header cites the image's own rclcpp). TIMEOUT 300 because two
  # subprocess nodes + DDS discovery are in the leg, not because the arithmetic is slow.
  # The pty here is the running-node service contract, not a unit byte source — the
  # ReplayPort-only ruling above still owns the three suites (why this leg is
  # nevertheless ctest: test/datum_service_test.cpp header).
  ament_add_gtest(datum_service_test test/datum_service_test.cpp TIMEOUT 300)
  if(TARGET datum_service_test)
    ament_target_dependencies(datum_service_test rclcpp xbot_msgs)
    target_link_libraries(datum_service_test
      ${PROJECT_NAME}__rosidl_typesupport_cpp Threads::Threads util)  # util: openpty
    target_compile_definitions(datum_service_test PRIVATE
      GPS_DRIVER_BINARY="$<TARGET_FILE:driver_gps_node>"
      GPS_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    add_dependencies(datum_service_test driver_gps_node)
  endif()
endif()

ament_package()
