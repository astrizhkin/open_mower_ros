# ROS 2 development container - NOT shipped, NOT part of the production image path.
#
# The production build is docker/Dockerfile.proxy (Gitea Actions, devops only).
# This file exists so ROS 2 work can start before the owner has chosen a distro:
# the distro is a build argument, never a code decision.
#
#   docker build --platform linux/arm64 --build-arg ROS2_DISTRO=jazzy   -t striga-ros2-dev:jazzy   docker/dev/ros2
#   docker build --platform linux/arm64 --build-arg ROS2_DISTRO=lyrical -t striga-ros2-dev:lyrical docker/dev/ros2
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
RUN apt-get update && apt-get install --no-install-recommends --yes \
        git \
        libboost-regex-dev \
        libboost-system-dev \
        libboost-thread-dev \
        libwebsocketpp-dev \
        python3-colcon-common-extensions \
        ros-${ROS2_DISTRO}-nav2-core \
        ros-${ROS2_DISTRO}-nav2-costmap-2d \
        ros-${ROS2_DISTRO}-nav2-msgs \
        ros-${ROS2_DISTRO}-nav2-controller \
        ros-${ROS2_DISTRO}-nav2-planner \
        ros-${ROS2_DISTRO}-nav2-navfn-planner \
        ros-${ROS2_DISTRO}-ros2doctor \
        ros-${ROS2_DISTRO}-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# Same convention as the ROS 1 dev image (docker/Dockerfile.omdebug).
RUN rosdep update --rosdistro ${ROS2_DISTRO}

# Nothing is built into this image and nothing is copied in: the checkout is
# bind-mounted at /opt/open_mower_ros at run time, exactly like `omdev`, so the
# ROS 1 and ROS 2 containers share one tree instead of duplicating it.
#
# Deliberately no ENTRYPOINT: the ROS 1 dev container is started with
# `--entrypoint sleep ... infinity` and driven with `docker exec`, because a
# fresh checkout has no build output to source. ROS 2 has the same problem
# (no install/ setup file until the first colcon build), so the run shape is
# identical - see README.md.
