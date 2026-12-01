# ROS 2 development container - NOT shipped, NOT part of the production image path.
#
# The production build is docker/Dockerfile.proxy (Gitea Actions, devops only).
# This file exists so ROS 2 work can start before the owner has chosen a distro:
# the distro is a build argument, never a code decision.
#
#   docker build --platform linux/arm64 --build-arg ROS2_DISTRO=jazzy   -t striga-ros2-dev:jazzy   docker/dev/ros2
#   docker build --platform linux/arm64 --build-arg ROS2_DISTRO=lyrical -t striga-ros2-dev:lyrical docker/dev/ros2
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
RUN apt-get update && apt-get install --no-install-recommends --yes \
        git \
        libboost-regex-dev \
        libboost-system-dev \
        libboost-thread-dev \
        libwebsocketpp-dev \
        python3-colcon-common-extensions \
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
