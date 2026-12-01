#!/usr/bin/env bash
# Evidence run for M1.1, ROS 1 graph. Run INSIDE the ROS 1 dev container (omdev).
#
#   docker exec omdev bash /opt/open_mower_ros/src/lib/xbot_remote/tools/ros1_evidence.sh
#
# Purpose: the same probe, the same protocol and the same measurement on the ROS 1
# node, so the ported node is compared against the node it replaced rather than
# against an expectation. It also proves the ROS 1 build of the package still runs
# after the dual-build change.
#
# What it does NOT do: measure the twist-mux output /cmd_vel. /joy_vel only reaches
# /cmd_vel through mower_logic's supervisor, and only when the current behaviour
# returns redirect_joystick() == true - ManualBehavior or AreaRecordingBehavior.
# That needs the whole sim stack up and in manual mode, which is the smoke.sh path,
# not this one. The script says so rather than measuring something easier.
set -o pipefail
source /opt/ros/noetic/setup.bash
source /opt/open_mower_ros/devel/setup.bash

VX=${VX:-0.3}
VZ=${VZ:-0.1}
HZ=${HZ:-10}
DURATION=${DURATION:-10}
SEND_DELAY=${SEND_DELAY:-3}
MEASURE=${MEASURE:-30}
TOOLS=/opt/open_mower_ros/src/lib/xbot_remote/tools

pkill -f "lib/xbot_remote/xbot_remote" 2>/dev/null
pkill -x roscore 2>/dev/null
sleep 2

echo "== starting roscore"
roscore > /tmp/roscore.log 2>&1 &
sleep 8

# The remap is the one open_mower.launch applies. Note the spelling: the `_name:=`
# form is a *private* remap, resolved under the node's own namespace, so
# `_xbot_remote/cmd_vel:=/joy_vel` silently matches nothing and the node keeps
# publishing /xbot_remote/cmd_vel. The bare form matches the resolved name.
echo "== starting xbot_remote (ROS 1 build), remapped as open_mower.launch does"
rosrun xbot_remote xbot_remote xbot_remote/cmd_vel:=/joy_vel > /tmp/xbot_remote_ros1.log 2>&1 &
NODE_PID=$!
trap 'kill $NODE_PID 2>/dev/null; pkill -x roscore 2>/dev/null' EXIT
sleep 5

echo "== topics"
rostopic list | sed 's/^/  /'

# Attribution: rostopic info names the publishing node, so the reading is tied to
# the node this script started rather than to whatever else is on the topic name.
echo "== who publishes /joy_vel"
rostopic info /joy_vel | sed 's/^/  /'
if ! rostopic info /joy_vel 2>/dev/null | grep -q "xbot_remote"; then
    echo "  /joy_vel has no xbot_remote publisher - the node never joined the graph."
    echo "  This is a harness failure, not a measurement of the node."
    exit 1
fi

# The window must outlast the listener's own start-up; the assertion keeps the
# ordering from being reintroduced by someone editing one number.
if [ "$MEASURE" -le "$((SEND_DELAY + DURATION))" ]; then
    echo "MEASURE=$MEASURE cannot cover SEND_DELAY=$SEND_DELAY + DURATION=$DURATION. Refusing to run."
    exit 1
fi

echo "== measuring /joy_vel for ${MEASURE}s while sending ${VX} m/s for ${DURATION}s"
# Same floor as the ROS 2 script: the count tie is self-referential if the sender
# truncates, so the measurement line needs a bound the sender cannot move.
MIN_SAMPLES=${MIN_SAMPLES:-$((DURATION * HZ * 4 / 5))}
python3 "$TOOLS/measure_twist.py" --duration "$MEASURE" --threshold 0.2 --min-window 2 \
    --expect-peak "$VX" --expect-samples-file /tmp/ws_sent_frames.txt \
    --min-samples "$MIN_SAMPLES" /joy_vel &
MEASURE_PID=$!
sleep "$SEND_DELAY"
python3 "$TOOLS/ws_send.py" --host 127.0.0.1 --port 9002 --duration "$DURATION" --hz "$HZ" \
    --vx "$VX" --vz "$VZ" > /tmp/ws_sent_frames.txt 2>&1
SEND_RC=$?
cat /tmp/ws_sent_frames.txt | sed 's/^/  /'
wait $MEASURE_PID
MEASURE_RC=$?
if [ "$SEND_RC" -ne 0 ]; then
    echo "ws_send.py exited $SEND_RC - the frames did not all go out; the run is invalid."
    MEASURE_RC=$SEND_RC
fi

echo "== node log (first 4 lines)"
head -4 /tmp/xbot_remote_ros1.log | sed 's/^/  /'
echo "/cmd_vel: NOT MEASURED here - see the header for why."
exit $MEASURE_RC
