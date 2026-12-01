#!/usr/bin/env bash
# Evidence run for M1.1, ROS 2 graph. Run INSIDE the M0.3 dev container.
#
#   docker exec omdev2 bash /opt/open_mower_ros/src/lib/xbot_remote/tools/ros2_evidence.sh
#
# What it proves: a BSON joystick frame on the websocket (the app's protocol,
# unchanged) becomes a Twist on /joy_vel, held above 0.2 m/s for at least 2 s.
# What it cannot prove from this graph: the twist-mux output /cmd_vel - the mux
# and the supervisor are ROS 1 nodes and are not on this graph. The script says so
# instead of substituting something easier to measure.
#
# Tunables via env: ROS2_WS (default /opt/ros2_ws), DISTRO (jazzy),
# RMW_IMPLEMENTATION (rmw_cyclonedds_cpp - see the note below), VX, DURATION.
# No `set -u`: the ROS setup scripts read variables they do not define, and a
# harness that dies while sourcing the environment proves nothing.
set -o pipefail

DISTRO=${DISTRO:-jazzy}
WS=${ROS2_WS:-/opt/ros2_ws}
VX=${VX:-0.3}
VZ=${VZ:-0.1}
DURATION=${DURATION:-4}
MEASURE=${MEASURE:-6}

# colcon's install/setup.bash does NOT put this package on AMENT_PREFIX_PATH (see
# the task notes: the generated package.dsv lists only the colcon hooks, not the
# ament local_setup entry, because ament reads package.xml - the catkin one - and
# not package_ament_cmake.xml). Sourcing the package-level setup is the workaround
# until the dual-manifest question is settled.
source /opt/ros/$DISTRO/setup.bash
source "$WS/install/xbot_remote/share/xbot_remote/local_setup.bash"

# Fast DDS discovery between two processes in one container under qemu-aarch64
# emulation did not work at all on this host: `ros2 topic pub` sat in
# "Waiting for at least 1 matching subscription(s)" with a live listener, with and
# without ROS_LOCALHOST_ONLY. Cyclone works once it is pinned to loopback with
# multicast off - that combination is what makes this run reproducible here.
#
# This is a statement about QEMU on an x86 host, NOT a verdict on the
# Cyclone-on-ARM hypothesis; that has to be measured on the Pi. The control
# experiment is rmw_discovery_probe.sh in this directory.
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
export CYCLONEDDS_URI=${CYCLONEDDS_URI:-'<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1"/></Interfaces><AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>'}

TOOLS=/opt/open_mower_ros/src/lib/xbot_remote/tools

echo "== environment"
echo "  RMW=$RMW_IMPLEMENTATION  ROS_DISTRO=$ROS_DISTRO  arch=$(uname -m)"
echo "  AMENT_PREFIX_PATH first entry: $(echo "$AMENT_PREFIX_PATH" | cut -d: -f1)"

echo "== starting node"
# A stale instance holding 9002 makes the next run fail with "Address already in
# use" while the websocket frames still get answered - by the old node, on the old
# RMW. Kill first, then start, so the run measures the node it started.
pkill -f "lib/xbot_remote/xbot_remote" 2>/dev/null
sleep 2
ros2 run xbot_remote xbot_remote --ros-args -r xbot_remote/cmd_vel:=/joy_vel \
    > /tmp/xbot_remote_node.log 2>&1 &
NODE_PID=$!
trap 'kill -INT $NODE_PID 2>/dev/null' EXIT
# Under qemu-aarch64 an rclcpp process takes tens of seconds to come up; a 20 s
# wait measured "no topics" on a node that was still starting. 60 s is what this
# host needs, and the script says how long it waited so nobody reads a timeout as
# a result.
sleep ${NODE_WAIT:-60}

echo "== topics"
ros2 topic list | sed 's/^/  /'

echo "== measuring /joy_vel for ${MEASURE}s while sending ${VX} m/s for ${DURATION}s"
python3 "$TOOLS/measure_twist.py" --duration "$MEASURE" --threshold 0.2 --min-window 2 /joy_vel &
MEASURE_PID=$!
# The listener is another rclcpp process: under emulation it needs the same tens of
# seconds to appear on the graph, so the frames have to keep coming after it lands.
sleep ${LISTENER_WAIT:-40}
python3 "$TOOLS/ws_send.py" --host 127.0.0.1 --port 9002 --duration "$DURATION" --hz 10 \
    --vx "$VX" --vz "$VZ"
wait $MEASURE_PID
MEASURE_RC=$?

echo "== node log (first 6 lines)"
head -6 /tmp/xbot_remote_node.log | sed 's/^/  /'

echo "/cmd_vel: NOT MEASURED - the twist mux and the mower_logic supervisor are ROS 1"
echo "nodes and are not on this graph. See the ROS 1 run for that number."
exit $MEASURE_RC
