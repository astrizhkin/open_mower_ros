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
HZ=${HZ:-10}
DURATION=${DURATION:-20}
# These two are the emulated host's startup costs, measured on this machine, not
# guesses: an rclcpp process needs tens of seconds before it is on the graph.
NODE_WAIT=${NODE_WAIT:-60}
LISTENER_WAIT=${LISTENER_WAIT:-75}
# MEASURE is derived further down from LISTENER_WAIT + DURATION + margin. Set it in
# the environment only if you know why; the script refuses a value that cannot
# cover the send.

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
# wait measured "no topics" on a node that was still starting. The waits are sized
# for this host and the script prints them, so nobody reads a timeout as a result.
echo "== waiting up to ${NODE_WAIT}s for the node to appear on the graph"
PUBLISHER_SEEN=0
for i in $(seq 1 "$NODE_WAIT"); do
    info=$(ros2 topic info -v /joy_vel 2>/dev/null)
    if echo "$info" | grep -qE 'Publisher count: [1-9]'; then
        echo "  publisher visible after ${i}s"
        echo "$info" | grep -E 'Node name|Node namespace|Topic type|Publisher count|QoS profile:|  Reliability|  History' | sed 's/^/    /'
        PUBLISHER_SEEN=1
        break
    fi
    sleep 1
done
if [ "$PUBLISHER_SEEN" -ne 1 ]; then
    echo "  NO PUBLISHER on /joy_vel after ${NODE_WAIT}s - the node never joined the graph."
    echo "  This is a harness/environment failure, not a measurement of the port."
    head -20 /tmp/xbot_remote_node.log | sed 's/^/    /'
    exit 1
fi

# The window has to outlast the listener's own startup, or the measurement closes
# before the first frame is sent and the only possible outcome is NO SAMPLES.
# MEASURE is derived from the other two so the ordering bug cannot come back, and
# the assertion below is what keeps it that way.
MEASURE=${MEASURE:-$((LISTENER_WAIT + DURATION + 20))}
if [ "$MEASURE" -le "$((LISTENER_WAIT + DURATION))" ]; then
    echo "MEASURE=$MEASURE cannot cover LISTENER_WAIT=$LISTENER_WAIT + DURATION=$DURATION"
    echo "The send would start after the measurement window closed. Refusing to run."
    exit 1
fi

echo "== measuring /joy_vel for ${MEASURE}s; frames sent after a ${LISTENER_WAIT}s listener start-up"
python3 "$TOOLS/measure_twist.py" --duration "$MEASURE" --threshold 0.2 --min-window 2 \
    --expect-peak "$VX" --expect-samples-file /tmp/ws_sent_frames.txt /joy_vel &
MEASURE_PID=$!
# The listener is another rclcpp process: under emulation it needs the same tens of
# seconds to appear on the graph, so the frames have to keep coming after it lands.
sleep "$LISTENER_WAIT"
python3 "$TOOLS/ws_send.py" --host 127.0.0.1 --port 9002 --duration "$DURATION" --hz "$HZ" \
    --vx "$VX" --vz "$VZ" > /tmp/ws_sent_frames.txt 2>&1
SEND_RC=$?
cat /tmp/ws_sent_frames.txt | sed 's/^/  /'
if [ "$SEND_RC" -ne 0 ]; then
    echo "ws_send.py exited $SEND_RC - the frames did not all go out; the run is invalid."
fi
wait $MEASURE_PID
MEASURE_RC=$?
if [ "$SEND_RC" -ne 0 ]; then
    MEASURE_RC=$SEND_RC
fi

echo "== node log (first 6 lines)"
head -6 /tmp/xbot_remote_node.log | sed 's/^/  /'

echo "/cmd_vel: NOT MEASURED - the twist mux and the mower_logic supervisor are ROS 1"
echo "nodes and are not on this graph. See the ROS 1 run for that number."
exit $MEASURE_RC
