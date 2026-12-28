# ROS 2 development container - NOT shipped, NOT part of the production image path.
#
# The production build is docker/Dockerfile.proxy (Gitea Actions, devops only).
# This file exists so ROS 2 work can start before the owner has chosen a distro:
# the distro is a build argument, never a code decision.
#
#   docker build --platform linux/arm64 --build-arg ROS2_DISTRO=jazzy   -t striga-ros2-dev:jazzy   docker/dev
#   docker build --platform linux/arm64 --build-arg ROS2_DISTRO=lyrical -t striga-ros2-dev:lyrical docker/dev
#
# Day-to-day work on the x86_64 host builds the amd64 variant (TEAM.md §4.5: native, never
# QEMU): same file, `--platform linux/amd64`, tag `striga-ros2-dev:jazzy-amd64`. Pin by image
# id when the evidence must name the image — a floating tag has resolved to arm64 here before.
#
# The build context is this directory: the image copies nothing in, and the tree
# carries ~200 MB of catkin build output with no .dockerignore to exclude it.
#
# Both bases publish linux/arm64/v8 on Docker Hub, which is what matters: the Pi
# runner is the only place the production image is built, so a dev container that
# only ran on amd64 would hide arm64 breakage until it was expensive.

ARG ROS2_DISTRO=jazzy
FROM ros:${ROS2_DISTRO}-ros-base

# Re-declare after FROM so it is usable in the body of the stage.
ARG ROS2_DISTRO

ENV DEBIAN_FRONTEND=noninteractive

# colcon and colcon-common-extensions already ship in ros-*-ros-base. They are
# installed explicitly anyway: this container promises them, so it should not
# inherit them by luck from whichever base tag is current.
#
# ros2doctor is the acceptance probe for this file (it must report 0 errors).
# rmw-cyclonedds-cpp is installed because the RMW choice is an open question on
# ARM (see README.md) and swapping it later should not require a rebuild.
#
# libwebsocketpp-dev + boost are the third-party deps xbot_remote needs (M1.1).
# They are here rather than fetched at build time because a dev container that
# needs the network to compile the first package is not a dev container.
#
# Be precise about why the three boost components are here, because "the components
# the package uses" is not the reason and someone will prune the wrong one on the
# strength of that sentence: xbot_remote's CMakeLists does a bare `find_package(Boost)`
# with no COMPONENTS list, and the only Boost use in the source is the dead
# `boost/regex` include on the ROS 1 side. websocketpp is what actually pulls in
# boost system/thread at build and link time. regex is installed because it is what
# the ROS 1 build has always had, not because anything in the ROS 2 path needs it.
#
# nav2 (task-153, 2026-12-03): derived from the ported packages' own manifests, not a guess-list.
# The only nav2 consumer on this branch is ftc_local_planner (M4.1, branch
# task/37-ftc-nav2-controller); its package.xml declares exactly:
#   <depend>nav2_core</depend>                  -> ros-${ROS2_DISTRO}-nav2-core
#        the nav2_core::Controller base class FTCPlanner re-parents onto (plan §11.5, owner chose A)
#   <depend>nav2_costmap_2d</depend>            -> ros-${ROS2_DISTRO}-nav2-costmap-2d
#        the costmap the controller reads
#   <depend>nav2_msgs</depend>                  -> ros-${ROS2_DISTRO}-nav2-msgs
#        FollowPath + error codes: the plugin's failure signalling contract
#   <exec_depend>nav2_controller</exec_depend>  -> ros-${ROS2_DISTRO}-nav2-controller
#        the controller-level harness execs /opt/ros/<distro>/lib/nav2_controller/controller_server
#        (test/run_harness.sh) — the host that dlopens the plugin is a runtime dep of the harness
# apt resolves the rest: installing exactly these four on the amd64 index adds 36 packages
# (8 ros-jazzy-nav2-* + 28 support libs), nav2 1.3.14 — measured 2026-12-03 with
# `apt-get install -s` inside striga-ros2-dev:jazzy-amd64 (image id dca90752754e, 206 ros-jazzy
# packages, 0 nav2). Before this change the M4.1 developer had to apt-install the closure by
# hand inside the running container, and the installs died with it.
# Already in the base, verified by dpkg -l, deliberately NOT added: ament_cmake_gtest
# (ftc test_depend), tf2_eigen, visualization_msgs, eigen3 headers, boost headers.
#
# nav2 planner (task-180, 2026-12-03): the navigation bring-up design (plan §12, task-160)
# rules planner_server IN (§12.2) and picks NavFn as its plugin (§12.6:
# `GridBased.plugin: "nav2_navfn_planner/NavfnPlanner"`, the pick and its lineage rationale
# already written down in-tree at src/lib/ftc_local_planner/test/config/ftc_planner_server.yaml).
# The current image (id 2112d5d2ea34, built from the task-153 recipe) carries 8 nav2 packages
# and neither of these two — verified absent by `ros2 pkg list` in a fresh container from that
# id. So the bring-up task (plan §12.8 step 3) could not run planner_server at all without a
# manual apt-install, the task-153 failure mode this file exists to prevent.
#   planner_server (plan §12.2 YES: the two drive-to-pose hops, MowingBehavior first-point +
#     DockingBehavior approach) -> ros-${ROS2_DISTRO}-nav2-planner
#   NavFn plugin (plan §12.6 GridBased pick) -> ros-${ROS2_DISTRO}-nav2-navfn-planner
# Closure measured 2026-12-03 with `apt-get install -s` inside image 2112d5d2ea34 on the amd64
# index: exactly these 2 packages, 1.3.14-1noble.20261109.090519, zero additional deps — the
# task-153 closure already satisfies nav2_core/-costmap-2d/-msgs/-util/-common.
# Deliberately NOT added, per the same §12.2 rulings: bt_navigator, behavior_server,
# smoother_server, velocity_smoother, map_server, amcl (all ruled NO), and
# nav2_lifecycle_manager (§12.2 recommends launch_ros' built-in lifecycle handlers:
# "no new apt package").
#
# Map-service port surface + the simulation graph (2026-12-04). Twelve names added, in ONE
# apt step: separate steps would multiply the layers for the same closure, and the host is at
# 97 % disk. Every candidate below was re-measured from a REFRESHED amd64 index inside the
# image this file built on 2026-12-04 (`apt-get update` rc 0, 38.9 MB fetched, 22 hit/get
# lines) — an installed list is not an available list, and this image's own index is empty by
# design (`rm -rf /var/lib/apt/lists/*` below), which is exactly how `twist-mux` came to be
# recorded as "not available" for days. Evidence:
# team/epic/epic-1-ros2/artifacts/task-258/ (+ raw/, candidate strings and architectures).
#
# grid_map — `grid_map::GridMap`, `PolygonIterator`, `GridMapCvConverter`,
# `GridMapRosConverter` in the map service. amd64 candidates: core 2.2.2-2noble.20261025.230136,
# cv 2.2.2-2noble.20261105.103105, ros 2.2.2-2noble.20261105.141014,
# msgs 2.2.2-2noble.20261105.085856. The epic's pin names the **arm64** build stamps; these are
# the **amd64** ones — same 2.2.2 series, different build timestamps, and the two sets must not
# be mixed. `msgs` is in grid_map-ros's own closure but is named anyway: the port's manifests
# name it, and the recipe check can only see what is declared.
#   grid_map-filters is deliberately NOT added: plan §2d records it as a phantom component
#   (declared in mower_map's manifest, included by no source). Measured available at
#   2.2.2-2noble.20261105.165017 if that ruling ever changes.
# libopencv-dev 4.6.0+dfsg-13.1ubuntu1 — `cv::Mat`, `cv::blur`, `CV_8UC1` in the map build path.
# nlohmann-json3-dev 3.11.3-1 (arch `all`) — the geojson reader. This line is the apt half of a
#   two-part change: the product build FetchContents nlohmann/json **3.11.3** from GitHub
#   (src/lib/xbot_remote/CMakeLists.txt, src/lib/xbot_monitoring/CMakeLists.txt). The apt
#   candidate is the same upstream version, so the image now makes the apt route possible; the
#   CMake switch to `find_package(nlohmann_json REQUIRED)` is a product change and has NOT been
#   made here. Until it lands, the FetchContent path still runs and still needs network at build
#   time — this line does not by itself make the build offline-capable.
# ros-jazzy-robot-localization 3.8.4-1noble.20261105.105419 — NavsatConversions LLtoUTM/UTMtoLL
#   on every geojson read and write. The Jazzy deb ships `navsat_conversions.hpp` (not `.h`) in
#   namespace `robot_localization::navsat_conversions`; the include rename is the port's, not this
#   file's.
# libgeographiclib-dev 2.3-1build1 — named EXPLICITLY, and that is a decision, not a reflex.
#   Measured: it is a hard `Depends` of ros-jazzy-robot-localization (alongside
#   libgeographiclib26), so apt would pull it anyway, and naming it adds zero packages. It is
#   declared because any translation unit that includes navsat_conversions.hpp includes
#   <GeographicLib/MGRS.hpp> and <GeographicLib/UTMUPS.hpp> — a direct build dependency of the
#   product, not an accident of someone else's closure — and because the recipe check asserts
#   declared ⊆ installed, so an undeclared direct dependency is invisible to it by construction.
#   The name matters: `libgeographic-dev` has **no candidate at all** on noble (measured
#   `Candidate: (none)`), and a line typed from memory fails the build.
#
# The simulation graph. Under the shipped environment (`OM_TELEOP_ENABLED` default True,
# `OM_GAMEPAD=xbox_bt`) the ROS 2 launch tree names three packages no recipe on this branch
# declared; the product-form sim start aborts on `joy` for exactly that reason. Measured from
# the same refreshed index:
#   ros-jazzy-joy 3.3.0-3noble.20261105.094108 — `joy_node`, launch/ros2/include/_teleop.launch.py
#   ros-jazzy-joy-teleop 2.1.0-1noble.20261105.085605 — the `OM_GAMEPAD` != xbox360 path
#   ros-jazzy-twist-mux 4.5.0-1noble.20261105.114808 — the sole /cmd_vel arbiter
#     (launch/ros2/open_mower.launch.py, sim_mower_logic, sim_navigation, move_around)
#   NOT declared, named so nobody re-derives it: ros-jazzy-teleop-twist-joy (measured available,
#   2.6.5-1noble.20261105.115428) is reachable only with `OM_GAMEPAD=xbox360`, which the shipped
#   environment does not select. Declaring the three does not make the teleop path start: the
#   released joy-teleop deb ships `/opt/ros/jazzy/lib/joy_teleop/joy_teleop`, while the launch
#   tree asks for `joy_teleop.py` — a product defect, not an image gap.
#
# ros-jazzy-robot-state-publisher 3.3.4-1noble.20261105.103958 — declared EXPLICITLY, and the
#   reason it was thought to need a decision was measured wrong: it does NOT arrive through the
#   nav2 closure (measured: none of the six declared nav2 debs references it), it is a hard
#   `Depends` of `ros-jazzy-ros-base`, i.e. it comes from the base image's own metapackage. It is
#   installed today and naming it costs zero extra packages. It is named because the launch graph
#   names the node (launch/ros2/include/_move_base.launch.py, uss_slowdown_sim.launch.py) and both
#   pinned expected-node lists require it: a package the graph needs that no recipe declares is
#   invisible to the recipe check by construction, and a base-image change would drop a node with
#   nothing going red.
#
# libpolyclipping-dev (6.4.2-7, the polygon clipping library) is NOT declared — and as of
#   2026-12-05 that is a ruling, not an open question. The owner decided Slic3r stays in the
#   product and is built as before, so the map service keeps calling the vendored library's own
#   geometry wrapper and the packaged Clipper is needed by nothing; declaring it would add a
#   dependency for a design that has just been cancelled. Re-measured here from a refreshed amd64
#   index: candidate 6.4.2-7, "Polygon and line clipping and offsetting library (development
#   files)" — the same Clipper 6.4.2 the vendored fork bundles.
#   The name stays a trap worth recording: `libclipper-dev` (2.1.20201109-2build1, amd64) is an
#   "object oriented development kit for crystallographic computing" — it installs happily and
#   the build still fails. If the Slic3r ruling ever reverses, the line is `libpolyclipping-dev`,
#   never `libclipper-dev`.
#
# libboost-filesystem-dev (task-271, 2026-12-05) — the one package the restored Slic3r build needs and
#   this image did not carry. The vendored fork's own build file calls
#   `find_package(Boost REQUIRED COMPONENTS system thread filesystem)` (src/lib/Slic3r/src/CMakeLists.txt,
#   the line right after `set(Boost_NO_BOOST_CMAKE ON)`), and `libslic3r` really does use
#   `boost::filesystem` (IO.cpp, Model.cpp, Print.cpp, IO/AMF.cpp), so the requirement is not a stale
#   find-module. The fork's own root manifest `src/lib/Slic3r/package.xml` declares the same name as a
#   build_depend (since 2026-12-23, board task-153: the packaging moved into the fork; before that it
#   was declared by the deleted workspace wrapper `src/lib/slic3r_wrapper/package.xml`), and the
#   rosdep key resolves to this apt package of the same name.
#   The gap has a sharper shape than "a header is missing", and it matters for diagnosis:
#   `/usr/include/boost/filesystem.hpp` **is** in the image already — it comes from `libboost1.83-dev`,
#   which the regex/system/thread lines pull — while `/usr/lib/x86_64-linux-gnu/libboost_filesystem*`
#   is **not**. So the build does not fail at compile: it fails at
#   `Could NOT find Boost (missing: filesystem) (found version "1.83.0")`, i.e. at find/link.
#   Measured 2026-12-05 from a REFRESHED amd64 index inside image `adfb93c00231…` (`apt-get update`
#   rc 0, 22 `Get:` lines) — not typed from memory:
#     candidate `1.83.0.1ubuntu2`, arch **amd64**, `noble/universe`
#     `apt-get install -s --no-install-recommends` = **3 Inst lines**, all amd64:
#       libboost-filesystem1.83.0 (1.83.0-2.1ubuntu3.3), libboost-filesystem1.83-dev (same),
#       libboost-filesystem-dev (1.83.0.1ubuntu2)
#     Installed-Size over those three = 10 + 2565 + 2279 = **4 854 KB** (≈4.7 MiB), download ≈0.57 MB.
#   The other components the fork asks for were **already in the closure**, measured from `dpkg -l` in
#   that image: `libboost-system-dev` / `libboost-system1.83-dev` / `…1.83.0` and
#   `libboost-thread-dev` / `libboost-thread1.83-dev` / `…1.83.0` (the recipe declares the -dev pair),
#   plus `libboost1.83-dev` and `libboost-dev` for the headers. Only `filesystem` was missing.
#   `nowide` is **not** declared, and that is measured, not assumed: the fork re-finds Boost with
#   `OPTIONAL_COMPONENTS nowide` at ≥1.74, but the only place it needs a *compiled* nowide is inside
#   `IF (WIN32)` (the `boost-nowide` static-library target), and `libboost-nowide-dev` — candidate
#   `1.83.0.1ubuntu2`, amd64, not installed — was absent from the container in which the wrapper and
#   the planner built green.
#   Why the static archive matters here: the fork sets `Boost_USE_STATIC_LIBS ON` whenever
#   `SLIC3R_STATIC` is ON, and `SLIC3R_STATIC` defaults ON, so `find_package` looks for
#   `libboost_filesystem.a`, not only the `.so`. `libboost-filesystem1.83-dev` ships both; the image
#   check in the task-271 evidence lists the paths a link would actually use.
#   **arm64 is NOT verified for this name.** Nothing built on this host says anything about the arm64
#   index; the arm64 image on this host predates this line and every name added since it was cut.
#
# ros-jazzy-controller-manager 4.50.0-1noble.20261105.140731 (amd64) — the apt package behind the
#   name the product manifest declares as `controller_manager`: "the main runnable entrypoint of
#   ros2_control and home of controller management and resource management". Measured from a
#   refreshed amd64 index on 2026-12-05, not typed from memory; `ros-jazzy-ros2-control`
#   (4.50.0-1noble.20261105.150451) is the metapackage and is NOT declared — the manifest names
#   the one package, so the recipe names the one package.
#   Why it was missing and why nothing complained: the manifest declares it, neither the recipe
#   nor the image carried it (measured: `dpkg -l` no match; `apt-cache rdepends --installed`
#   empty, so nothing already declared pulls it), and the recipe check cannot see that gap **by
#   construction** — it asserts declared ⊆ installed, so a needed-but-undeclared package is
#   invisible to it no matter what the image holds. The instrument that does read the manifest
#   (`dep_crosscheck`) never looks at the image. The two instruments never meet, and that seam is
#   where this package sat.
#   Size, measured before building and CORRECTED after review: `apt-get install -s` run the way this
#   recipe installs — with `--no-install-recommends` — = 42 Inst lines, 42 new, 0 already installed:
#   21 `ros-jazzy-*` plus 21 Ubuntu support libs (the ruby stack the gz/sdformat vendors pull,
#   libcap-dev, libelf-dev, libdw-dev, libexpected-dev, liburdfdom-headers-dev). Installed-Size over
#   those 42 = 64 901 KB (63 MiB), and the built image grew 2 332 476 390 -> 2 396 147 806 B =
#   63 671 416 B (60.7 MiB) — the two agree. The figure first written here was 49 packages /
#   107 195 KB (104 MiB): that was the bare `apt-get install -s` form, which counts 7 recommends this
#   recipe never installs (fonts-lato, libgpm2, python-babel-localedata, python3-babel, python3-tz,
#   unzip, zip) — a ~65 % overstatement of the footprint this line adds. **Size a simulation with the
#   same flags the recipe uses.** `--print-uris` in simulate mode returns 0 URIs on this apt, so no
#   download size was measured.
#
# libpaho-mqtt-dev + libpaho-mqttpp-dev (task-284, 2026-12-06) — the two packages the merged tree needs and
#   this image did not carry. `src/lib/xbot_monitoring/src/xbot_monitoring.cpp` includes
#   `<mqtt/async_client.h>`, and its build file calls `find_package(PahoMqttCpp REQUIRED)` and links
#   `PahoMqttCpp::paho-mqttpp3` (`src/lib/xbot_monitoring/CMakeLists.txt`). `xbot_monitoring` became a kept
#   package on the integration branch at `6102c61`, so from that commit forward a red at the build step of
#   branch verification says something about this image, not about the tree.
#   **Why a C++ client library belongs in a dev image, in one line: the product links it, so a dev image
#   without it is a dev image in which a merged package does not compile.** That is the failure mode this
#   file exists to prevent — task-153 on record: a port compiled green only because a session apt-installed
#   the closure by hand inside a running container, and the installs died with the container. The C package
#   is not decoration next to the C++ one: the C++ client builds on the C client, its deb is what ships the
#   `PahoMqttC` config the C++ config package resolves against, and the product manifest declares both.
#   Measured 2026-12-06 from a REFRESHED amd64 index inside the pinned image `9d7b0eeb20d8…`
#   (`apt-get update` rc 0, 22 `Get:` lines) — read from the index, not typed from memory:
#     `libpaho-mqtt-dev`   candidate `1.3.13-1build2`, arch **amd64**, `noble/universe`
#     `libpaho-mqttpp-dev` candidate `1.2.0-2`,         arch **amd64**, `noble/universe`
#     `apt-get install -s --no-install-recommends` of these two names = **4 Inst lines**, all amd64:
#       libpaho-mqtt1.3 (1.3.13-1build2), libpaho-mqtt-dev (1.3.13-1build2),
#       libpaho-mqttpp3-1 (1.2.0-2), libpaho-mqttpp-dev (1.2.0-2)
#     Installed-Size over those four = 717 + 1683 + 265 + 321 = **2 986 KB** (≈2.9 MiB).
#   The gap in the image being replaced, measured in that same container before this edit:
#   `dpkg -l | grep -ci paho` = **0** (1091 debs installed), `ls /usr/include/mqtt/async_client.h` →
#   `No such file or directory`, and `find /usr -iname '*paho*' -print` printed **nothing** — no header, no
#   library, no CMake config. Transcript:
#   team/epic/epic-1-ros2/artifacts/task-284/raw/02-gap-probe-old-pin-9d7b0eeb20d8-devops-2026-12-06.log.
#   Where that failure actually lands, measured by building the same tree in that image: at **CMake
#   configure**, not at the include and not at the link — `find_package(PahoMqttCpp REQUIRED)`
#   (`src/lib/xbot_monitoring/CMakeLists.txt:30`) dies before any compiler runs. Byte-exact from the
#   transcript, `Failed   <<< xbot_monitoring [5.22s, exited with code 1]` after:
#     CMake Error at CMakeLists.txt:30 (find_package):
#          Could not find a package configuration file provided by "PahoMqttCpp" with
#          any of the following names:

#   and that one failure is what colcon's fail-fast then multiplies: `Summary: 7 packages finished
#   [5min 9s] / 1 package failed: xbot_monitoring / 3 packages aborted / 6 packages not processed`,
#   exit 1. Red control transcript (same tree, same cold command, the image being replaced):
#   team/epic/epic-1-ros2/artifacts/task-284/raw/14-cold-build-red-control-old-pin-9d7b0eeb20d8-devops-2026-12-06.log.
#   Why these two names and not the ROS 1 key: `src/lib/xbot_monitoring/package.xml` declares
#   `<build_depend>libpaho-mqtt-dev</build_depend>` and `<build_depend>libpaho-mqttpp-dev</build_depend>`,
#   and in this image's own rosdep database each resolves to `#apt` + the same name (exit 0). The key the
#   ROS 1 manifest carried, `paho-mqtt-cpp`, is **not a rosdep key**: `rosdep resolve paho-mqtt-cpp` and
#   `rosdep resolve paho-mqtt-c` both print `ERROR: no rosdep rule for …` (exit 1), measured in the same
#   container. `docker/Dockerfile` makes an unresolvable key FATAL for every kept package, and **that gate is
#   correct and stays**: a manifest naming `paho-mqtt-cpp` must stop the production build naming the key,
#   rather than ship an image missing a library and stop 20 minutes later at a `find_package()` that reads
#   like a compiler bug. The fix belongs in the manifest (the developer landed it at `6162b5a`), not here.
#   **arm64 is NOT verified for either name**, as for every name added since the arm64 image was cut.
#
# can-utils + socat (D6 dev-recipe change, 2026-12-08 — coordinator green-lit; this change does NOT
#   touch the prod or QA images) — the two tools the CAN/serial integration-test emitters need and
#   this image did not carry (researcher flag F-3: nearly every planned test emitter leans on
#   pty/vcan). can-utils gives candump/cansend/cangen on a vcan link; socat gives the PTY relays
#   the serial-side tests need. The vcan link itself is HOST-side setup (module + `ip link add`),
#   and the container shapes that can use it are written down in AGENTS.md in this directory
#   ("CAN bus integration tests") — the image only has to carry the tools that talk on the link.
#   Measured 2026-12-08 from a REFRESHED amd64 index inside the pinned image `a41bcaf095f5…`
#   (`apt-get update` rc 0, 22 index lines) — read from the index, not typed from memory:
#     `can-utils`  candidate `2023.03-1`,          arch **amd64**, `noble/universe`
#     `socat`      candidate `1.8.0.0-4ubuntu0.1`, arch **amd64**, `noble-updates/main` +
#                  `noble-security/main` (the plain `noble/main` copy is `1.8.0.0-4build3`)
#     `apt-get install -s --no-install-recommends` of these two names = **3 Inst lines**, all amd64:
#       can-utils (2023.03-1), libwrap0 (7.6.q-33 — socat's dependency), socat (1.8.0.0-4ubuntu0.1)
#     Installed-Size over those three = 662 + 107 + 1614 = **2 383 KB** (≈2.3 MiB).
#   **arm64 is NOT verified for either name**, as for every name added since the arm64 image was cut.
#
# ros2-controllers + ros2controlcli (D6b dev-recipe change, 2026-12-08 — coordinator green-lit; this
#   change does NOT touch the prod or QA images) — the ros2_control controller family and the `ros2
#   control` CLI, which this image did not carry (gap dev-h0 measured, re-confirmed here): no
#   ros2-controllers family, no `ros2 control` verb; controller-manager itself was already present.
#   ros-jazzy-ros2-controllers is the metapackage pulling the controller family (diff-drive-controller,
#   velocity-controllers, joint-state-broadcaster, position-controllers, ...); ros-jazzy-ros2controlcli
#   is the `ros2 control` CLI extension (list/load/unload controllers, list hardware types).
#   Measured 2026-12-08 from a REFRESHED amd64 index inside the pinned image `a4958165adc2…`
#   (`apt-get update` rc 0) — read from the index, not typed from memory:
#     `ros-jazzy-ros2-controllers`  candidate `4.43.1-1noble.20261105.164907`, arch **amd64**,
#                  Installed-Size 45 (metapackage)
#     `ros-jazzy-ros2controlcli`    candidate `4.50.0-1noble.20261105.141421`, arch **amd64**,
#                  Installed-Size 170
#     `apt-get install -s --no-install-recommends` of these two names = **34 Inst lines**, all amd64:
#       the whole controller family + control-toolbox + ackermann-msgs + kinematics-interface +
#       python3-graphviz; total Installed-Size **17 853 KB** (≈17.4 MiB).
#   Version skew, measured: the family is at 4.43.1 while ros2controlcli and the already-present
#   controller-manager are at 4.50.0 — separate release cycles (ros2_controllers vs ros2_control);
#   apt resolved the set cleanly (34 newly installed, 0 to remove). Runtime compatibility is the
#   probe battery's job, not asserted here.
#   **arm64 is NOT verified for either name**, as for every name added since the arm64 image was cut.
#
# ros-jazzy-rtcm-msgs + ros-jazzy-nmea-msgs (D6c dev-recipe change #3, 2026-12-08 — coordinator green-lit;
#   this change does NOT touch the prod or QA images) — the two GNSS/radio message packages the H4 GPS/NTRIP
#   hooks address and this image does not carry: rtcm_msgs is the RTCM corrections stream (RTK), nmea_msgs is
#   the NMEA sentence wrapper, both named by the positioning/GPS surface of the hardware ladder (H4).
#   H4's step-0 probe measured them available-but-not-installed in the current dev pin `ccebf9bb4616…`
#   (container omdev-h4-probe0, measured 2026-12-08 by dev-h4; dpkg lines byte-exact from
#   team/epic/epic-1-ros2/acceptance/H4/raw/00-step0-probe-rtcm-nmea-ccebf9bb4616.log):
#     ros-jazzy-rtcm-msgs:  Installed: (none)  Candidate: 1.1.6-4noble.20261105.062333
#     ros-jazzy-nmea-msgs:  Installed: (none)  Candidate: 2.1.0-3noble.20261105.061337
#   Re-measured 2026-12-08 by devops from a REFRESHED amd64 index inside that same pin (`apt-get update`
#   rc 0, 22 index lines — the image's own index is empty by design): candidates IDENTICAL to H4's lines;
#   `Installed-Size` read from the index: rtcm-msgs **449** KB, nmea-msgs **1 775** KB, both arch **amd64**,
#   `noble/main` of the ROS 2 repo. Transcript:
#   team/epic/epic-1-ros2/artifacts/task-D6c-dev-msgs-iproute2/raw/10-apt-candidates-rtcm-nmea-iproute2-devops-2026-12-08.log.
#   **arm64 is NOT verified for either name**, as for every name added since the arm64 image was cut.
#
# iproute2 (D6c dev-recipe change #3, 2026-12-08 — coordinator green-lit; this change does NOT touch the
#   prod or QA images) — the `ip` utility, which this image does not carry: the CAN/vcan section of this
#   directory's AGENTS.md records the gap measured (no `ip` in the image) and the workaround it forces —
#   a vcan test that creates or configures a link inside the container had to `apt-get install iproute2`
#   at test time (task-D6 raw/43 did exactly that, inside a throwaway container). Declaring it makes the
#   container-local vcan shape self-contained: `--cap-add NET_ADMIN` (guard-permitted, measured:
#   team/epic/epic-1-ros2/artifacts/task-h3-netadmin-confirm/raw/00-cap-bind-probe-devops-2026-12-08.log)
#   + `ip link add dev vcan0 type vcan` (kernel autoloads vcan on demand) + candump/cansend (can-utils, D6).
#   Measured 2026-12-08 by devops from the SAME refreshed amd64 index inside pin `ccebf9bb4616…` (raw/10):
#     `iproute2`  candidate `6.1.0-1ubuntu6.4`, arch **amd64**, `noble-updates/main` (the plain
#               `noble/main` copy is `6.1.0-1ubuntu6`; the updates copy is the candidate), `Installed-Size` 3 033
#   `apt-get install -s --no-install-recommends` of the three D6c names together = **6 Inst lines**, all
#   amd64: libbpf1 (416), libmnl0 (46), libxtables12 (103) — iproute2's own deps — plus iproute2 (3 033),
#   ros-jazzy-nmea-msgs (1 775), ros-jazzy-rtcm-msgs (449): 6 newly installed, 0 to remove, total
#   Installed-Size **5 822 KB** (≈5.7 MiB). The two message packages add no closure beyond ros-base deps.
#   **arm64 is NOT verified for this name either**, and the availability caveat is Ubuntu-side not ROS-side:
#   the candidate comes from `noble-updates`, so an arm64 re-check must read the arm64 index for that
#   pocket rather than assume the amd64 string.
#
# gz vendor debs — epic-3 M2 pose mirror (task-160, 2026-12-26; lead ruling = option (a) of the
# BLOCKED-choice recorded in team/epic/epic-3-gazebo/acceptance/T160 FINDINGS §5). The two names
# provide the CMake CONFIG packages `find_package(gz-transport13)` / `find_package(gz-msgs10)`
# resolve: src/mower_gazebo/src/pose_mirror.cpp is the tree's first C++ that links against
# gz-transport, and the standing chain invariant — every kept package's CODE compiles at step 7 —
# must survive that. Measured facts behind the line, all in acceptance/T160 raw/:
#   NAMES: taken by `dpkg -S` ownership inside twin 5c946e0a84ee, which owns the ament_vendor
#     prefixes /opt/ros/jazzy/opt/gz_transport_vendor (libgz-transport13.so.13.5.0 + headers +
#     gz-transport13-config.cmake + imported target gz-transport13::gz-transport13) and
#     gz_msgs_vendor (gz-msgs10 10.3.2) — raw/03/06/08. A compile TU against both ran green in
#     the twin (raw/07), which is the plan §2.4 "development libraries match the runtime" leg.
#   THE GAP THIS LINE CLOSES: the dev-pin measured WITHOUT both prefixes (only cmake/math/tools/
#     utils + sdformat vendor dirs; find_package QUIET -> FOUND=0, raw/05) — that absence is why
#     the M2 C++ was a chain-RED risk and why option (a) rebuilds this image instead of guarding
#     the C++ away.
#   VERSIONS MEASURED, NOT PINNED: twin carries 0.0.7 / 0.0.6 (raw/08); the refreshed amd64
#     candidates at measure time are `ros-jazzy-gz-transport-vendor 0.0.11-1noble.20261212.050504`
#     and `ros-jazzy-gz-msgs-vendor 0.0.8-1noble.20261212.044549` (raw/10). No versions are
#     declared here (the file pins none anywhere); gz ABI series match (transport 13 / msgs 10)
#     on both sides — the dev-pin compiles against candidates, the twin runs its own vendors,
#     and the pairing is recorded in FINDINGS §5.
#   CLOSURE, measured 2026-12-26 with `apt-get install -s --no-install-recommends` of these two
#     names inside dev-pin 083bd87e1a35 on a REFRESHED index (raw/10): **9 Inst lines** — the two
#     vendor debs plus 7 Ubuntu support packages (cppzmq-dev, libprotobuf-lite32t64,
#     libprotoc32t64, python3-protobuf, libprotobuf-dev, libprotoc-dev, protobuf-compiler),
#     9 newly installed / 0 to remove, all amd64. Nothing OSRF-repo: these are ROS-repo vendor
#     packages, the same vendored-gz mechanism the twin image uses (owner answer D-5
#     "Vendored 8.11"); the epic's zero-OSRF-deb posture (T155/T158) is unchanged by this line.
#
# Size, measured before building: `apt-get install -s` of these 12 names in the previous image
# = 389 Inst lines, 380 new + 9 already installed.
#
# ccache (board task-166, 2026-12-28, devops) — the dev-cache provisioning named by TEAM.md
# §2.3 BUILD DISCIPLINE clause (6) under the owner's 2026-12-28 role-split order ("cold chain
# builds are done only by devops. developer always must use build with colcon build cache"):
# developer chains run the eight steps with the build step CACHED; the cold proof stays a
# devops/lead action and runs `CCACHE_DISABLE=1`. Caching changes HOW the chain builds, never
# WHAT it builds — the eight steps and their own counts are identical in both modes.
#   ACTIVATION: ccache is a compiler LAUNCHER, and CMake is only pointed at one through
#   configuration, not through luck: docker/branch-check.sh step 7 passes
#   `-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache` when and only
#   when the run declares `CHAIN_CACHED=1`; COLD mode passes no launcher args, so a cold build
#   structurally never consults ccache (CCACHE_DISABLE=1 remains defense-in-depth per clause (6)).
#   No CMakeLists in the tree changes; nothing here forces the launcher on cold runs.
#   MEASURED 2026-12-28 by devops inside the pinned dev image `a0135b36dc94` on a REFRESHED
#   amd64 index (team/epic/epic-1-ros2/acceptance/T166/raw/02, 02b — read from the index, not
#   typed from memory):
#     `ccache`  candidate `4.9.1-1`, arch **amd64**, `Ubuntu:24.04/noble` — Installed-Size 1 579 KB
#     closure `apt-get install -s --no-install-recommends ccache` = **2 Inst lines**, both amd64:
#       libhiredis1.1.0 (1.2.0-6ubuntu3, Installed-Size 136 KB — ccache's own dep) + ccache —
#       total Installed-Size **1 715 KB** (≈1.7 MiB), 2 newly installed / 0 to remove.
#     The old pin carried NO ccache at all: `dpkg -l ccache` no match, not on PATH (raw/02).
#   /dev/shm is NOT a cache home: the container's shm is 64 MB tmpfs (measured, raw/02) — two
#   orders too small for the 2 G cache cap — and tmpfs would not survive the container anyway.
#   PERSISTENCE is the host bind, not the image dir (see the ENV block below): the image can
#   hold a cache DIRECTORY but not cache CONTENT across containers.
#   DRIFT-PAIR note, stated because the ledger asked: this dev recipe is NOT a member of the
#   prod/twin A+B drift pair (those gates compare docker/Dockerfile vs docker/Dockerfile.omdebug);
#   the dev recipe's drift instrument is chain step 4 (image_recipe_check self mode, declared ⊆
#   installed) — a declared name missing from the image stops the chain before the build is paid
#   for, and the +1 declared name here moves the self-mode counts 39→40.
#   **arm64 is NOT verified for this name**, as for every name added since the arm64 image was cut.
RUN apt-get update && apt-get install --no-install-recommends --yes \
        can-utils \
        ccache \
        git \
        iproute2 \
        libboost-filesystem-dev \
        libboost-regex-dev \
        libboost-system-dev \
        libboost-thread-dev \
        libgeographiclib-dev \
        libopencv-dev \
        libpaho-mqtt-dev \
        libpaho-mqttpp-dev \
        libwebsocketpp-dev \
        nlohmann-json3-dev \
        python3-colcon-common-extensions \
        ros-${ROS2_DISTRO}-controller-manager \
        ros-${ROS2_DISTRO}-grid-map-core \
        ros-${ROS2_DISTRO}-grid-map-cv \
        ros-${ROS2_DISTRO}-grid-map-msgs \
        ros-${ROS2_DISTRO}-grid-map-ros \
        ros-${ROS2_DISTRO}-gz-msgs-vendor \
        ros-${ROS2_DISTRO}-gz-transport-vendor \
        ros-${ROS2_DISTRO}-joy \
        ros-${ROS2_DISTRO}-joy-teleop \
        ros-${ROS2_DISTRO}-nav2-core \
        ros-${ROS2_DISTRO}-nav2-costmap-2d \
        ros-${ROS2_DISTRO}-nav2-msgs \
        ros-${ROS2_DISTRO}-nav2-controller \
        ros-${ROS2_DISTRO}-nav2-planner \
        ros-${ROS2_DISTRO}-nav2-navfn-planner \
        ros-${ROS2_DISTRO}-nmea-msgs \
        ros-${ROS2_DISTRO}-robot-localization \
        ros-${ROS2_DISTRO}-robot-state-publisher \
        ros-${ROS2_DISTRO}-ros2-controllers \
        ros-${ROS2_DISTRO}-ros2controlcli \
        ros-${ROS2_DISTRO}-ros2doctor \
        ros-${ROS2_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS2_DISTRO}-rtcm-msgs \
        ros-${ROS2_DISTRO}-twist-mux \
        socat \
    && rm -rf /var/lib/apt/lists/*

# Same convention as the ROS 1-line dev image (the noetic-era docker/Dockerfile.omdebug over
# there — that file is not on this branch; on this branch the name carries the desktop twin of
# the PROD recipe, a different thing entirely).
RUN rosdep update --rosdistro ${ROS2_DISTRO}

# Dev-cache environment (board task-166, 2026-12-28) — ccache itself is installed in the apt
# step above, with its measurement provenance there; this block says where the cache lives and
# how big it may get, and pins the path convention honestly.
#
#   CCACHE_DIR=/opt/devcache — the in-image directory is a mount point, not persistence: a
#     fresh container per task means an image dir NEVER carries cache content across tasks.
#     The persistence is a host bind — the canonical dev-chain bind added to the standing
#     container form:
#         -v "$WS/scratch/devcache:/opt/devcache"
#     (rule 3: every `-v` source is under $WS — `scratch/` is the team-owned area, same
#     precedent as the per-task worktree bind. This bind is for DEV-BUILD containers only:
#     image-runtime QA containers keep the zero-writable-binds law — docker/AGENTS.md mount
#     rules, TEAM.md §4.3. Run WITHOUT the bind and the chain still passes: ccache reads and
#     writes an empty overlay dir and simply caches nothing — it degrades to today's behaviour,
#     not to a failure.)
#   CCACHE_MAXSIZE=2G — disk-aware: host free was ~15 G at commissioning and the owner's
#     guardline is ~5 G (TEAM.md §4.5); 2 G is ccache's own LRU budget — ccache prunes TO the
#     cap, it does not guarantee less.
#   CCACHE_BASEDIR=/ws — stated honestly because it is easy to over-claim what it buys: ccache
#     hits across tasks ride on the canonical container form's CONSTANT mount path
#     (`-v "$WS/wt-<id>":/ws`) — the host worktree name varies per task (wt-165, wt-166), the
#     command line ccache sees does not. BASEDIR=/ws relativises paths under the mount point
#     inside cache entries (stabilising __FILE__ and debug-info shape within the convention);
#     it does NOT make the cache insensitive to a different container mount path — a task
#     mounted anywhere other than /ws is a different world to ccache. Keep /ws in every brief.
#     If measured hit-rate ever contradicts this note, the fallback is to state plainly
#     "cache warms only across same-path runs" — which is exactly what the convention is.
#   Activation is the chain driver's job, not this block's: docker/branch-check.sh step 7
#     passes the CMAKE_<LANG>_COMPILER_LAUNCHER args when and only when the run declares
#     CHAIN_CACHED=1; COLD runs never consult ccache at all (CCACHE_DISABLE=1 in the spawn env
#     is the defense-in-depth named by TEAM.md §2.3 BUILD DISCIPLINE clause (6)).
ENV CCACHE_DIR=/opt/devcache \
    CCACHE_MAXSIZE=2G \
    CCACHE_BASEDIR=/ws
RUN mkdir -p /opt/devcache

# Nothing is built into this image and nothing is copied in: the checkout is
# bind-mounted at /opt/open_mower_ros at run time, exactly like `omdev`, so the
# ROS 1 and ROS 2 containers share one tree instead of duplicating it.
#
# Deliberately no ENTRYPOINT: the ROS 1 dev container is started with
# `--entrypoint sleep ... infinity` and driven with `docker exec`, because a
# fresh checkout has no build output to source. ROS 2 has the same problem
# (no install/ setup file until the first colcon build), so the run shape is
# identical - see README.md.
