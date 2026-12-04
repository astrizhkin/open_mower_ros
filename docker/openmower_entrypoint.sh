#!/bin/bash
set -e

# setup ros environment
source "/opt/ros/$ROS_DISTRO/setup.bash"
# devel/ is a catkin artifact. colcon - the only build system either recipe uses - writes install/
# and never devel/, so sourcing devel/ makes every image built from docker/Dockerfile or
# docker/Dockerfile.proxy die on this line, under set -e, before CMD is ever reached.
# Measured 2026-12-04 (task-241): exit 1 here, no launch output, in the pinned dev image
# (sha256:14ec69b28c4e...) and in the product-form image already on this host
# (53671256254c, built 2026-12-02 from docker/Dockerfile, whose /opt/open_mower_ros has install/
# and no devel/). install/setup.bash exists in BOTH colcon layouts - isolated, which is what these
# recipes build (verified in that image), and merged, which is what docker/branch-check.sh builds.
# The test below is a loud failure, not a fallback: a conditional that carried on when neither
# file existed would be the same defect in a different coat - a container that appears to start.
if [ ! -f /opt/open_mower_ros/install/setup.bash ]; then
    echo "FATAL: /opt/open_mower_ros/install/setup.bash is missing - this image has no colcon install space. Refusing to start." >&2
    exit 1
fi
source /opt/open_mower_ros/install/setup.bash

# setup  environment
source /opt/open_mower_ros/version_info.env

export RECORDINGS_PATH=${RECORDINGS_PATH:-$HOME}
echo "RECORDINGS_PATH=$RECORDINGS_PATH"
export PARAMS_PATH=${PARAMS_PATH:-$HOME}
echo "PARAMS_PATH=$PARAMS_PATH"

# debugging get controlled via env var DEBUG
shopt -s nocasematch
case "${DEBUG:-0}" in
    1|true|yes|on|y)
        export ROSOUT_DISABLE_FILE_LOGGING=False
        unset ROSCONSOLE_CONFIG_FILE
    ;;
    *)
        export ROSCONSOLE_CONFIG_FILE=/config/rosconsole.config
        export ROSOUT_DISABLE_FILE_LOGGING=True
    ;;
esac
shopt -u nocasematch || true

# Ensure stdout and stderr are unbuffered to get logging in real time order
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
export PYTHONUNBUFFERED=1

exec -- "$@"
