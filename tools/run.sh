#!/usr/bin/env bash
# Start the ROS 2 dev container. Dev only - nothing here touches the production
# image path (docker/Dockerfile.proxy) or the owner's env files.
#
#   tools/run.sh [jazzy|lyrical]
#
# Why this file exists at all: the two discovery settings below are easy to drop
# when copy-pasting a `docker run` line, and dropping them is silent - a graph that
# shares a DDS domain with someone else's looks exactly like a graph that does not.
# So the settings live in one script that prints them, and docker/dev/AGENTS.md explains them.
#
# There is no equivalent script for the ROS 1 dev container in this repository: the
# `omdev` recipe lives in the team notes, and ROS 1 (Noetic) is not a DDS
# participant - it discovers through the rosmaster, so it has no domain id to set.
# If a ROS 2 sim graph is ever added, it takes 43; 42 is this dev graph. See
# docker/dev/AGENTS.md, "Discovery: domain, range, and what actually collides".
set -o pipefail

DISTRO=${1:-jazzy}
ROS2_DOMAIN_ID=${ROS2_DOMAIN_ID:-42}
WS=${WS:-/home/andy/Projects/dsh/dsh-workspace/striga}

docker rm -f omdev2 2>/dev/null >/dev/null
docker run -d --name omdev2 --platform linux/arm64 --entrypoint sleep \
  -e ROS_DOMAIN_ID="$ROS2_DOMAIN_ID" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v "$WS/src/open_mower_ros:/opt/open_mower_ros" \
  "striga-ros2-dev:$DISTRO" infinity

echo "omdev2 started: distro=$DISTRO ROS_DOMAIN_ID=$ROS2_DOMAIN_ID discovery=LOCALHOST"
docker exec omdev2 bash -c 'echo "  in-container: ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE arch=$(uname -m)"'
