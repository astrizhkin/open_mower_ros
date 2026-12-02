#!/usr/bin/env bash
# Evidence run for M1.1, ROS 2 graph. Run INSIDE the M0.3 dev container.
#
# How it is started on this host - the script is the container's MAIN PROCESS:
#
#   docker create --name omqa-m11 --platform linux/arm64 \
#     -e ROS_DOMAIN_ID=42 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
#     -v $WS/wt-m11b:/opt/open_mower_ros \
#     --entrypoint bash striga-ros2-dev:jazzy \
#     /opt/open_mower_ros/src/lib/xbot_remote/tools/ros2_evidence.sh
#   docker start omqa-m11
#   docker logs --tail 40 omqa-m11                                        # short, returns
#   docker inspect -f '{{.State.Status}} exit={{.State.ExitCode}}' omqa-m11   # short, returns
#
# Why that shape, stated as a fact about the host rather than a preference: a run of
# this length attached to a running container does not reach its end here - the
# attached stream is dropped part-way and the caller is left with an exit code for a
# run that was never carried to completion. That is recorded verbatim in
# team/acceptance/M1.1/evidence-via-docker-exec-RESET.log: one line of output,
# `read unix @->/run/guard/guard.sock: read: connection reset by peer`, POS_RC=1 with
# nothing measured. The measurement is not what fails; the channel carrying it is.
# So the rule this file follows is about the channel, not about the run: **nothing
# long-lived sits on an attached channel.** The work belongs to the container's own
# process; watching it is a set of short calls that each open and close on their own;
# and the container's exit code is this script's exit code, so no attached call is
# needed to learn the result.
#
# That changes nothing about teardown - it is the opposite. The script exits, the
# container exits with it, and `docker rm -f omqa-m11` is the entire cleanup. No
# process outlives the run, nothing is left attached, and no long-lived stream is
# held open against anything.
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
# EXPECT_PEAK is the value the measurement asserts the peak equals. It defaults to VX,
# which is the honest pairing for a normal run. It is a separate knob for one reason:
# while expect-peak is hard-wired to VX, the peak assertion cannot be observed to fail
# from this harness at all, and an assertion nobody has seen refuse is a claim rather
# than a test. Setting EXPECT_PEAK different from VX contradicts it deliberately, and
# only a negative leg does that.
EXPECT_PEAK=${EXPECT_PEAK:-$VX}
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

# --- the workspace assertion, as a function, so it can be tested without a robot ---
# Two install layouts are correct and both must be accepted:
#   colcon default         -> $WS/install/xbot_remote
#   colcon --merge-install -> $WS/install
# The match is an exact path component, not a suffix. The original form
# (`grep -q "install/xbot_remote$"`) failed in both directions: it refused a correct
# --merge-install workspace (false red), and because it was unanchored it also matched
# any path *ending* in install/xbot_remote - including another checkout's install tree
# already on the path - so the gate could certify a workspace that is not the one under
# test (false green).
#
# Two more axes the first fix left untested, both found by review:
#   * spelling. A path copied out of a `-v` spec often ends in `/`. Comparing raw
#     strings made `$WS` and `$WS/` different workspaces, so three correct cases
#     refused because of how the input was written rather than what it was. One
#     `${1%/}` is not enough - `ws//` still differs, and `ws/build/..` differs too -
#     so both sides go through realpath -m, which collapses repeated slashes and
#     resolves `.` and `..` lexically without requiring the path to exist.
#   * package identity. Accepting `$WS/install` on sight is not safe: a merged tree
#     that built some *other* package matches, and the gate certifies a workspace where
#     xbot_remote was never built - the exact packaging bug it exists to catch, coming
#     back as a pass. So a match must also find this package's ament index marker:
#       <entry>/share/ament_index/resource_index/packages/xbot_remote
#     which is the correct location in both layouts, because the entry already differs.
#     The test is `-f`, not `-e`: ament writes that marker as an empty file, and a
#     directory of the same name is not evidence the package is installed.
ament_normpath() { # lexical path normalisation; -m so a not-yet-built path is fine
    if command -v realpath >/dev/null 2>&1; then
        realpath -m -- "$1"
    else
        printf '%s\n' "${1%/}"   # degraded: say so rather than pretend
    fi
}

ament_prefix_has_this_ws() {
    local ws entry marker
    local -a entries
    AMENT_MATCHED_ENTRY=""
    ws=$(ament_normpath "${1:-}")
    IFS=':' read -r -a entries <<< "$AMENT_PREFIX_PATH"
    for entry in "${entries[@]}"; do
        entry=$(ament_normpath "$entry")
        if [ "$entry" = "$ws/install/xbot_remote" ] || [ "$entry" = "$ws/install" ]; then
            marker="$entry/share/ament_index/resource_index/packages/xbot_remote"
            if [ -f "$marker" ]; then
                AMENT_MATCHED_ENTRY="$entry"
                return 0
            fi
        fi
    done
    return 1
}

# `bash ros2_evidence.sh --selftest` exercises that gate on its own - no ROS, no node,
# a couple of seconds. A gate that has never been observed to refuse is a claim, not a
# gate, so both the accepting cases and the refusing cases are asserted. The fixtures
# are built in a temp tree because the gate now reads the filesystem: a string-only
# selftest could not tell "the path matched" from "this package is actually installed
# there", which is the distinction the gate exists for.
if [ "${1:-}" = "--selftest" ]; then
    ST_ROOT=$(mktemp -d)
    trap 'rm -rf "$ST_ROOT"' EXIT
    ST_WS=${SELFTEST_WS:-$ST_ROOT/ws}
    ST_OTHER=$ST_ROOT/other-checkout
    mk_marker() { mkdir -p "$(dirname "$1")" && : > "$1"; }
    # isolated layout, this package present
    mk_marker "$ST_WS/install/xbot_remote/share/ament_index/resource_index/packages/xbot_remote"
    # merged layout, this package present
    mk_marker "$ST_WS/install/share/ament_index/resource_index/packages/xbot_remote"
    # merged layout containing only some other package - no xbot_remote marker
    mk_marker "$ST_ROOT/merged-other/install/share/ament_index/resource_index/packages/otherpkg"
    # a directory that looks like an isolated install but has no ament marker
    mkdir -p "$ST_ROOT/no-marker/install/xbot_remote/lib/xbot_remote"
    # suffix look-alike, fully populated
    mk_marker "$ST_WS/install/xbot_remote_extra/share/ament_index/resource_index/packages/xbot_remote_extra"
    # another checkout, fully populated - must never satisfy the gate
    mk_marker "$ST_OTHER/install/xbot_remote/share/ament_index/resource_index/packages/xbot_remote"
    # a DIRECTORY where the empty marker file should be - a name is not an install
    mkdir -p "$ST_ROOT/dir-marker/install/xbot_remote/share/ament_index/resource_index/packages/xbot_remote"
    # a build directory under the workspace, for the `..` spelling case
    mkdir -p "$ST_WS/build"

    FAILS=0
    st_check() { # <description> <want 0=accept 1=refuse> <AMENT_PREFIX_PATH> <ws spelling>
        local desc="$1" want="$2" val="$3" ws="$4" got
        AMENT_PREFIX_PATH="$val"
        if ament_prefix_has_this_ws "$ws"; then got=0; else got=1; fi
        if [ "$got" -eq "$want" ]; then
            echo "  ok    $desc (accept=$got)"
        else
            echo "  FAIL  $desc (accept=$got want=$want)"
            FAILS=$((FAILS + 1))
        fi
    }
    echo "== selftest: ament_prefix_has_this_ws (fixtures under $ST_ROOT)"
    st_check "colcon default install dir"              0 "/opt/ros/jazzy:$ST_WS/install/xbot_remote" "$ST_WS"
    st_check "--merge-install layout"                  0 "/opt/ros/jazzy:$ST_WS/install" "$ST_WS"
    st_check "real entry behind a decoy entry"         0 "$ST_OTHER/install/xbot_remote:$ST_WS/install/xbot_remote" "$ST_WS"
    st_check "ws spelled with a trailing slash"        0 "$ST_WS/install/xbot_remote" "$ST_WS/"
    st_check "ws spelled with two trailing slashes"    0 "$ST_WS/install/xbot_remote" "$ST_WS//"
    st_check "ws spelled through build/.."             0 "$ST_WS/install/xbot_remote" "$ST_WS/build/.."
    st_check "entry spelled with a trailing slash"     0 "$ST_WS/install/xbot_remote/" "$ST_WS"
    st_check "nothing built (the packaging bug)"       1 "/opt/ros/jazzy" "$ST_WS"
    st_check "another checkout's install tree"         1 "/opt/ros/jazzy:$ST_OTHER/install/xbot_remote" "$ST_WS"
    st_check "suffix look-alike"                       1 "/opt/ros/jazzy:$ST_WS/install/xbot_remote_extra" "$ST_WS"
    st_check "marker is a directory, not a file"       1 "$ST_ROOT/dir-marker/install/xbot_remote" "$ST_ROOT/dir-marker"
    st_check "empty AMENT_PREFIX_PATH"                 1 "" "$ST_WS"
    st_check "merged tree without this package"        1 "/opt/ros/jazzy:$ST_ROOT/merged-other/install" "$ST_ROOT/merged-other"
    st_check "isolated dir with no ament marker"       1 "/opt/ros/jazzy:$ST_ROOT/no-marker/install/xbot_remote" "$ST_ROOT/no-marker"
    echo "SELFTEST_WS=$ST_WS fails=$FAILS"
    if [ "$FAILS" -eq 0 ]; then exit 0; else exit 1; fi
fi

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
if ! ament_prefix_has_this_ws "$WS"; then
    echo "SETUP BROKEN: neither $WS/install/xbot_remote nor $WS/install is on AMENT_PREFIX_PATH."
    echo "  AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH"
    echo "  This is a packaging failure, not a product result - do not read the rest."
    exit 4
fi
echo "  AMENT_PREFIX_PATH carries $AMENT_MATCHED_ENTRY (ament_cmake manifest verified)"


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
    --expect-peak "$EXPECT_PEAK" --expect-samples-file /tmp/ws_sent_frames.txt \
    --min-samples "$MIN_SAMPLES" /joy_vel &
MEASURE_PID=$!
if [ "$EXPECT_PEAK" != "$VX" ]; then
    # Printed so a reader of the transcript can never mistake this for a product
    # result: the sender is sending VX and the measurement is asserting a different
    # peak on purpose, to show the peak assertion can refuse.
    echo "  NOTE: expect-peak $EXPECT_PEAK != sent vx $VX - deliberate contradiction of the peak assertion (negative leg)"
fi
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
