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
# NODE_WAIT is a wall-clock budget in seconds; NODE_QUERIES is the count budget.
# Both are needed and the reason is measured, not stylistic: `ros2 topic info -v`
# costs 15-25 s per call under qemu-aarch64, so a loop bounded only on seconds gives
# up after 2-4 queries (measured: query cost 15 s -> publisher seen at 63 s; query
# cost 25 s -> never seen, gave up at 78 s). The earlier version of this loop ran up
# to 60 queries - several minutes of real elapsed time - while labelling itself
# "60s"; the recorded green run came from that longer, mislabelled wait, so the
# 60 s figure is NOT what reproduced it. 1200 s / 60 queries is what the old loop
# actually delivered, now with both numbers printed.
NODE_WAIT=${NODE_WAIT:-1200}
NODE_QUERIES=${NODE_QUERIES:-60}
LISTENER_WAIT=${LISTENER_WAIT:-75}
# MEASURE is derived further down from LISTENER_WAIT + DURATION + margin. Set it in
# the environment only if you know why; the script refuses a value that cannot
# cover the send.

# Why the workspace setup is now enough on its own.
#
# This script used to source the package-level install/xbot_remote/share/xbot_remote/
# local_setup.bash as a workaround, because package.xml had no <build_type> element:
# catkin_pkg reported the default `catkin`, colcon built the package through its
# plain-CMake path, and install/setup.bash put ZERO entries on AMENT_PREFIX_PATH even
# though the build and the ament index marker succeeded.
#
# package.xml now declares <build_type>ament_cmake</build_type> (format="3"), so
# colcon uses the ament hook and install/setup.bash is correct. The workaround line is
# deleted rather than kept "just in case" - a workaround that outlives its cause is a
# lie about the build. The script below asserts the entry is present instead of
# assuming it.
source /opt/ros/$DISTRO/setup.bash
source "$WS/install/setup.bash"
if ! echo "$AMENT_PREFIX_PATH" | tr ':' '\n' | grep -q "install/xbot_remote$"; then
    echo "SETUP BROKEN: install/setup.bash did not put xbot_remote on AMENT_PREFIX_PATH."
    echo "  AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH"
    echo "  This is a packaging failure, not a product result - do not read the rest."
    exit 4
fi
echo "  AMENT_PREFIX_PATH carries xbot_remote (ament_cmake manifest verified)"


# Fast DDS discovery between two processes in one container under qemu-aarch64
# emulation did not work at all on this host: `ros2 topic pub` sat in
# "Waiting for at least 1 matching subscription(s)" with a live listener, with and
# without ROS_LOCALHOST_ONLY. Cyclone works once it is pinned to loopback with
# multicast off - that combination is what makes this run reproducible here.
#
# This is a statement about QEMU on an x86 host, NOT a verdict on the
# Cyclone-on-ARM hypothesis; that has to be measured on the Pi. The control
# experiment is rmw_discovery_probe.sh in this directory.
#
# And: **a crash is not a floor firing.** This export is part of the test, not
# scaffolding around it. A harness that drives the negative cases (truncated sender,
# wrong peak) without CYCLONEDDS_URI gets the node killed - "Aborted (core dumped)",
# rclpy "RCLError: error creating node" - and then reports NEG_RC=1 for every case,
# which looks exactly like the assertions working. They are not; nothing was
# measured. Any negative test of these assertions must first show a positive run in
# the same environment, and must distinguish "the node died" from "the check failed"
# - the node log at the bottom of this script's output exists for that reason.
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
echo "== waiting for the node to appear on the graph (budget: ${NODE_QUERIES} queries / ${NODE_WAIT}s)"
# Bounded on SECONDS, not on loop iterations: an earlier version slept 1 s per
# attempt and printed "publisher visible after ${i}s", which was only true when the
# query itself took no time - under qemu it took several, so the label lied about the
# thing the number exists to report. Both numbers are printed from here on: query
# count and elapsed seconds are different quantities under emulation and a reader
# needs both to judge a wait.
PUBLISHER_SEEN=0
WAIT_START=$SECONDS
QUERIES=0
while [ "$QUERIES" -lt "$NODE_QUERIES" ] && [ $((SECONDS - WAIT_START)) -lt "$NODE_WAIT" ]; do
    QUERIES=$((QUERIES + 1))
    info=$(ros2 topic info -v /joy_vel 2>/dev/null)
    count=$(echo "$info" | grep -E 'Publisher count:' | grep -oE '[0-9]+')
    if [ "${count:-0}" -eq 1 ]; then
        echo "  publisher visible after $QUERIES queries / $((SECONDS - WAIT_START))s"
        echo "$info" | grep -E 'Node name|Node namespace|Topic type|Publisher count|QoS profile:|  Reliability|  History' | sed 's/^/    /'
        # Assert, do not print. The reading has to be attributable to the node this
        # script started; the ROS 1 script already does this and the ROS 2 one only
        # displayed it.
        if ! echo "$info" | grep -qE 'Node name: *xbot_remote$'; then
            echo "  the publisher on /joy_vel is NOT xbot_remote - not attributable."
            exit 1
        fi
        PUBLISHER_SEEN=1
        break
    elif [ "${count:-0}" -gt 1 ]; then
        # Two publishers means something else is on the topic; the measurement would
        # be a mixture and the peak/count assertions could still pass.
        echo "  $count publishers on /joy_vel - the graph is not clean, refusing to measure."
        echo "$info" | grep -E 'Node name' | sed 's/^/    /'
        exit 1
    fi
    sleep 1
done
if [ "$PUBLISHER_SEEN" -ne 1 ]; then
    echo "  NO PUBLISHER on /joy_vel after $QUERIES queries / $((SECONDS - WAIT_START))s"
    echo "  - the node never joined the graph."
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
# A floor the sender cannot lower. The count tie compares samples against whatever
# the sender says it sent, so a send that dies at frame 25 produces
# "samples 25 == frames sent 25" and the measurement line reads PASS on its own.
# The wrapper's SEND_RC catches that today, but task-4's harness will read the
# measurement line, not the wrapper - so the line itself has to refuse a run that
# delivered far fewer frames than the schedule promised.
#
# Four fifths, not one half: a truncation that lands AT OR ABOVE a half-schedule
# floor still reads PASS (measured: 100 samples, SENT_FRAMES=100, floor 100 -> PASS,
# with only 2.48 s of window). 4/5 of the scheduled count sits below the counts a
# healthy run actually produces (196 here, 100 on the ROS 1 side) without adding a
# false-red path that the exact tie does not already create.
MIN_SAMPLES=${MIN_SAMPLES:-$((DURATION * HZ * 4 / 5))}
python3 "$TOOLS/measure_twist.py" --duration "$MEASURE" --threshold 0.2 --min-window 2 \
    --expect-peak "$VX" --expect-samples-file /tmp/ws_sent_frames.txt \
    --min-samples "$MIN_SAMPLES" /joy_vel &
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
