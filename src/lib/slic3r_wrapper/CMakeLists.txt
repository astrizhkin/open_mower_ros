cmake_minimum_required(VERSION 3.16)
project(slic3r_wrapper VERSION 1.3.0 LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)

# ---------------------------------------------------------------------------------------
# What this package is, and what it deliberately is not
# ---------------------------------------------------------------------------------------
# `slic3r_wrapper` is the ament_cmake build wrapper for the vendored Slic3r fork checked
# out at src/lib/Slic3r — a git submodule pinned at 48ab075c, remote
# https://github.com/astrizhkin/Slic3r. It builds the geometry library the coverage planner
# and the map service consume, `libslic3r`, together with the geometry libraries that fork
# bundles with it, and exports them as a CMake package so a consumer writes:
#
#     find_package(slic3r_wrapper REQUIRED)
#     target_link_libraries(<consumer> slic3r_wrapper::slic3r_wrapper)
#
# It does NOT build the Slic3r application or its GUI. The vendored `src/CMakeLists.txt`
# declares `add_executable(slic3r slic3r.cpp)` unconditionally, so the subdirectory is
# added with EXCLUDE_FROM_ALL: that target is configured but never compiled, because
# nothing in this workspace links it. (It does not compile against g++ 13 anyway —
# `src/slic3r.cpp` uses std::ifstream without including <fstream>. That is a defect in the
# fork's application, not in the library, and it is reported rather than patched: nothing
# inside src/lib/Slic3r is edited by this package.)
#
# The fork's own catkin wrapper — src/lib/Slic3r/CMakeLists.txt and its package.xml, whose
# package name is also `slic3r_wrapper` — is NOT used here and cannot be: this branch has
# one build system. It is also why the submodule directory must carry a COLCON_IGNORE at
# build time, otherwise colcon discovers a second package called `slic3r_wrapper` with
# build type `ros.catkin`. That marker cannot be versioned from this repository (a file
# inside a submodule belongs to the fork), so it is a build-step requirement: see
# README.md in this directory.
#
# The consumer contract this file is written to is the one the map-service port wrote into
# src/mower_map/CMakeLists.txt: `xs/src/libslic3r/` FLAT on the include path, so a consumer
# writes `#include "ClipperUtils.hpp"`; the fork's own bundled Clipper, never a distro
# Clipper; and the classes reachable by their unqualified names, because
# xs/src/libslic3r/libslic3r.h ends with `using namespace Slic3r;`. Nothing here wraps the
# classes behind a qualified alias — that would be a source change to the consumers, not a
# build fix.
# ---------------------------------------------------------------------------------------

set(SLIC3R_VENDORED_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../Slic3r"
  CACHE PATH "Populated checkout of the vendored Slic3r fork (git submodule src/lib/Slic3r)")

if(NOT EXISTS "${SLIC3R_VENDORED_DIR}/src/CMakeLists.txt")
  message(FATAL_ERROR
    "slic3r_wrapper: the vendored Slic3r submodule is not populated at "
    "'${SLIC3R_VENDORED_DIR}'. It is a git submodule pinned at 48ab075c and is empty in a "
    "fresh worktree. Remedy: git submodule update --init src/lib/Slic3r")
endif()
get_filename_component(SLIC3R_VENDORED_DIR "${SLIC3R_VENDORED_DIR}" ABSOLUTE)

set(SLIC3R_XS_SRC "${SLIC3R_VENDORED_DIR}/xs/src")
# `src/standalone/config.h` is the empty header xs/src/admesh/stl_io.c includes. It is part
# of the include set the vendored build uses, so it is repeated here rather than guessed at.
set(SLIC3R_STANDALONE "${SLIC3R_VENDORED_DIR}/src/standalone")

# The include set the vendored build uses, in the source tree. `xs/src` itself is on it,
# which is what makes `#include "clipper.hpp"` and `#include "poly2tri/.../..."` work;
# `xs/src/libslic3r` flat is what makes `#include "ClipperUtils.hpp"` work.
set(SLIC3R_INCLUDE_DIRS_SOURCE
  "${SLIC3R_XS_SRC}"
  "${SLIC3R_STANDALONE}"
  "${SLIC3R_XS_SRC}/expat"
  "${SLIC3R_XS_SRC}/admesh"
  "${SLIC3R_XS_SRC}/BSpline"
  "${SLIC3R_XS_SRC}/poly2tri"
  "${SLIC3R_XS_SRC}/poly2tri/sweep"
  "${SLIC3R_XS_SRC}/poly2tri/common"
  "${SLIC3R_XS_SRC}/libslic3r"
  "${SLIC3R_XS_SRC}/libslic3r/IO"
)

# The same set once installed. The headers are copied below preserving the xs/src layout,
# so the install-side paths are the source-side paths under include/slic3r_wrapper.
set(SLIC3R_INCLUDE_DIRS_INSTALL
  "include/${PROJECT_NAME}"
  "include/${PROJECT_NAME}/expat"
  "include/${PROJECT_NAME}/admesh"
  "include/${PROJECT_NAME}/BSpline"
  "include/${PROJECT_NAME}/poly2tri"
  "include/${PROJECT_NAME}/poly2tri/sweep"
  "include/${PROJECT_NAME}/poly2tri/common"
  "include/${PROJECT_NAME}/libslic3r"
  "include/${PROJECT_NAME}/libslic3r/IO"
)

# The libraries the fork bundles. `clipper` here is the fork's own vendored Clipper
# (xs/src/clipper.hpp, CLIPPER_VERSION "6.4.2") — deliberately not a distro Clipper: the
# behaviour of Polygon::simplify() and of the planner's _clipper() calls is the behaviour
# of this copy.
set(SLIC3R_BUNDLED_LIBS
  libslic3r
  admesh
  BSpline
  clipper
  expat
  polypartition
  poly2tri
  ZipArchive
  miniz
)

find_package(Threads REQUIRED)

# Boost is found by the vendored build itself (find_package(Boost REQUIRED COMPONENTS
# system thread filesystem), with Boost_NO_BOOST_CMAKE ON). It is not re-found here in the
# parent scope, because a second find in a different mode would change which libraries the
# vendored objects are built against. The cache entries FindBoost leaves behind are used.
add_subdirectory("${SLIC3R_VENDORED_DIR}/src" "${CMAKE_CURRENT_BINARY_DIR}/slic3r"
                 EXCLUDE_FROM_ALL)

if(NOT TARGET libslic3r)
  message(FATAL_ERROR
    "slic3r_wrapper: the vendored build did not define the libslic3r target — the vendored "
    "src/CMakeLists.txt changed, or the submodule at ${SLIC3R_VENDORED_DIR} is not the "
    "checkout this wrapper was written against (48ab075c).")
endif()

# The vendored targets carry absolute source-tree include directories as PUBLIC. Those are
# right while building and wrong once exported, so they are replaced here — in this file,
# not in the vendored tree.
foreach(_lib IN LISTS SLIC3R_BUNDLED_LIBS)
  set_target_properties(${_lib} PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "")
  target_include_directories(${_lib} SYSTEM INTERFACE
    "$<BUILD_INTERFACE:${SLIC3R_INCLUDE_DIRS_SOURCE}>"
    "$<INSTALL_INTERFACE:${SLIC3R_INCLUDE_DIRS_INSTALL}>")
endforeach()

add_library(${PROJECT_NAME} INTERFACE)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

# EXCLUDE_FROM_ALL means the vendored targets are not in the default `all` target — which is
# how the `slic3r` application is kept out of the build. The price is that nothing would
# build the nine archives either, and install(TARGETS) then fails with
# `file INSTALL cannot find .../liblibslic3r.a`. This target is what pays that price: it
# names exactly the libraries this package exports, so `all` builds them and still does not
# build the application. It is not exported.
add_custom_target(${PROJECT_NAME}_libs ALL
  DEPENDS ${SLIC3R_BUNDLED_LIBS}
  COMMENT "Building libslic3r and the geometry libraries the vendored fork bundles")

# Link order matters for static archives: the bundled libraries first, then Boost, whose
# symbols libslic3r references (boost::filesystem in IO.cpp / Model.cpp / Print.cpp /
# IO/AMF.cpp, boost::thread in libslic3r.h). The bundled names are rewritten to their
# namespaced imported names on export, because they are all in the export set below.
#
# Boost is named as plain link names, not as Boost::* imported targets, on purpose. The
# Boost imported targets are created inside the vendored subdirectory's scope and are not
# visible here, and an exported target may only reference imported targets the consumer
# can recreate — ament_export_dependencies() re-finds a package with no COMPONENTS, which
# would leave Boost::filesystem undefined for the consumer. The linker resolves these names
# from the system library path, which is where libboost-*-dev put them.
target_link_libraries(${PROJECT_NAME} INTERFACE
  ${SLIC3R_BUNDLED_LIBS}
  boost_thread
  boost_filesystem
  boost_system
)
target_include_directories(${PROJECT_NAME} INTERFACE
  "$<BUILD_INTERFACE:${SLIC3R_INCLUDE_DIRS_SOURCE}>"
  "$<INSTALL_INTERFACE:${SLIC3R_INCLUDE_DIRS_INSTALL}>")

install(TARGETS ${SLIC3R_BUNDLED_LIBS}
        EXPORT ${PROJECT_NAME}Targets
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

install(TARGETS ${PROJECT_NAME}
        EXPORT ${PROJECT_NAME}Targets)

# Headers, copied from the submodule into the install space preserving the xs/src layout.
# This is the same wholesale copy the fork's catkin wrapper did — it is crude, the fork's
# own two-line README says so, and it is kept because the consumers include these names
# unqualified and unpathed. Nothing is generated here; these are the submodule's files.
install(DIRECTORY "${SLIC3R_XS_SRC}/"
        DESTINATION "include/${PROJECT_NAME}"
        FILES_MATCHING
        PATTERN "*.h"
        PATTERN "*.hpp"
        PATTERN "*.hxx")

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_package()
