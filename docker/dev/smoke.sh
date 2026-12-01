#!/usr/bin/env bash
# smoke.sh - the standing regression baseline: bring-up, readiness, one mowing
# command, and proof that something moved. Exit 0 = green.
#
#   bash docker/dev/smoke.sh
#
# Safe to run on its own: if the container is not up it calls sim-up.sh.
#
# Timing, stated honestly: the task brief targets "under two minutes". That is not
# achievable under QEMU emulation, and pretending otherwise would make the first
# red run look like a product failure. The wait is bounded by READY_WAIT, default
# 300 s - the value the README advertises, and the two must agree: a bounded wait
# twice what the page promises turned the smoke phase into 666 s on this host, over
# the 10-minute cap in TEAM.md §4.5. Raise it deliberately on a slow machine
# (READY_WAIT=1200) and accept that the phase then exceeds the cap; the script
# prints its own elapsed time at every step so the cost is visible, not hidden.
# No `set -u`: the ROS setup scripts read variables they do not define.
set -o pipefail

DEV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=${WS:-"$(cd "$DEV_DIR/../../../.." && pwd)"}
# docker cp sources go through the $WS-derived path, not the script's own location:
# the daemon validates paths against its own filesystem view (see sim-up.sh).
REPO="$WS/src/open_mower_ros"
DEV="$REPO/docker/dev"
NAME=${SIM_NAME:-omqa-dev}
READY_WAIT=${READY_WAIT:-300}
MOTION_SECONDS=${MOTION_SECONDS:-60}
SRC='source /opt/ros/noetic/setup.bash && source /opt/prebuilt/slic3r/setup.bash && source /opt/open_mower_ros/devel/setup.bash'

START=$SECONDS
elapsed() { echo "    [+ $((SECONDS - START))s]"; }

# `docker exec` through the guard occasionally resets; a smoke test that dies on a
# transient socket error is not a smoke test. Four attempts, and each failure is
# printed rather than swallowed (TEAM.md: every detached exec needs a retry loop).
dx() {
    for i in 1 2 3 4; do
        out=$(docker exec "$NAME" bash -c "$1" 2>&1) && { echo "$out"; return 0; }
        echo "    exec attempt $i failed: $(echo "$out" | head -1)"
        sleep 3
    done
    return 1
}

if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
    echo "== sim not running; calling sim-up.sh"
    bash "$DEV_DIR/sim-up.sh" || exit 1
fi

echo "== readiness gate (up to ${READY_WAIT}s): assert facts, do not sleep"
# The guard in this workspace drops long-lived detached execs: roslaunch starts all
# of its nodes and is then killed, which looks like a crash in its log. Restart it
# from here rather than timing out - the stack does come up when the process
# survives, and a baseline that dies because of the harness is worthless. Bounded,
# so a genuine crash still goes red.
RESTARTS=0
start_stack() {
    docker exec -d "$NAME" bash -c \
        "source /opt/ros/noetic/setup.bash && source /opt/prebuilt/slic3r/setup.bash && \
         source /opt/open_mower_ros/devel/setup.bash && cd /opt/open_mower_ros && \
         roslaunch open_mower open_mower.launch >> /tmp/roslaunch.log 2>&1" >/dev/null 2>&1
}
READY=0
while [ $((SECONDS - START)) -lt "$READY_WAIT" ]; do
    if ! docker exec "$NAME" pgrep -f roslaunch >/dev/null 2>&1; then
        if [ "$RESTARTS" -lt 3 ]; then
            RESTARTS=$((RESTARTS + 1))
            echo "    roslaunch is not running - restart $RESTARTS/3"
            start_stack
            sleep 15
            continue
        fi
    fi
    nodes=$(dx "$SRC && rosnode list 2>/dev/null" | grep -cE '/mower_logic|/mower_comms$|/xbot_monitoring')
    if [ "${nodes:-0}" -ge 3 ]; then
        status=$(dx "$SRC && timeout 10 rostopic echo -n1 /mower/status 2>/dev/null" | head -3)
        if [ -n "$status" ]; then
            echo "    3 nodes up and /mower/status is live"
            READY=1
            break
        fi
    fi
    sleep 10
done
elapsed
if [ "$READY" -ne 1 ]; then
    echo "NOT READY after ${READY_WAIT}s."
    # Distinguish "still starting" from "already exited" - they need different fixes,
    # and the tail of the log alone does not say which happened.
    if docker exec "$NAME" pgrep -f roslaunch >/dev/null 2>&1; then
        echo "  roslaunch is still running - this is a slow start, not a crash."
        echo "  Re-run with a bigger budget: READY_WAIT=1200 bash docker/dev/smoke.sh"
        NOT_READY_RC=1
    else
        if [ "$RESTARTS" -ge 3 ]; then
            echo "  BLOCKED BY EXEC TEARDOWN: roslaunch was started $((RESTARTS + 1)) times"
            echo "  and every detached start was torn down before the stack came up. This is"
            echo "  the environment, not the simulation - report it, do not repair the harness"
            echo "  around it."
            # Same rule as everywhere else in this script: 4 means the test could not
            # be asked, 1 means it was asked and the answer was no. The banner above
            # says "environment", so the exit code has to agree with it - a cold
            # reader told one thing by the text and another by the code learns to
            # distrust both.
            NOT_READY_RC=4
        else
            echo "  roslaunch is NOT running - it exited. Its tail:"
            NOT_READY_RC=1
        fi
    fi
    docker exec "$NAME" tail -20 /tmp/roslaunch.log 2>&1 | sed 's/^/    /'
    exit "$NOT_READY_RC"
fi

echo "== botctrl status --once"
# Retried, because a guard socket reset on this one check would otherwise report
# "botctrl is missing" for a file that is sitting right there - a false diagnosis
# that sends the next person to the wrong repo.
BOTCTRL_OK=0
CHECK_ERRORS=0
for i in 1 2 3 4; do
    if docker exec "$NAME" test -f /tmp/botctrl.py; then BOTCTRL_OK=1; break; fi
    CHECK_ERRORS=$((CHECK_ERRORS + 1))
    echo "    check attempt $i failed"; sleep 3
done
if [ "$BOTCTRL_OK" -ne 1 ]; then
    if [ "$CHECK_ERRORS" -ge 4 ]; then
        # Four failures means we could not ask the question, which is not the same
        # as the answer being "no". Say which one it is - a red that blames a file
        # that is sitting right there sends the next person to the wrong repo.
        echo "NOT A CLEAN RUN: could not reach the container to check for botctrl"
        echo "    ($CHECK_ERRORS exec attempts failed). This is the environment, not the"
        echo "    harness, and it is not a statement that the file is missing."
        exit 4
    fi
    echo "    /tmp/botctrl.py is missing in the container."
    echo "    botctrl lives in striga_cli/ros/botctrl.py (NOT in this repo); sim-up.sh copies it in."
    exit 1
fi
dx "python3 /tmp/botctrl.py status --once" | sed 's/^/    /'
elapsed

# The command only works from IDLE - mower_logic dispatches handle_action to the
# CURRENT behaviour - so a stack left MOWING by a previous run cannot exercise the
# command path at all. Say so and stop, instead of waiting for a state that will
# never arrive and reporting a red that is really "you ran this twice".
STATE=$(dx "python3 /tmp/botctrl.py status --once" | sed -n 's/.*robot_state  \([A-Z]*\).*/\1/p' | head -1)
echo "    state before the command: ${STATE:-unknown}"
if [ "${STATE:-}" != "IDLE" ]; then
    echo "NOT A CLEAN RUN: the stack is in ${STATE:-unknown}, not IDLE."
    echo "    The mowing command is dispatched to the current behaviour, so it cannot be"
    echo "    exercised from here. Teardown and re-run:"
    echo "      bash docker/dev/sim-down.sh && bash docker/dev/sim-up.sh && bash docker/dev/smoke.sh"
    exit 3
fi

echo "== one mowing command (botctrl waits for IDLE itself; do not add a sleep)"
# Bounded by `timeout` so a stack that never reaches IDLE cannot hang the harness -
# a baseline that has to be killed by hand is not a baseline.
dx "timeout 120 python3 /tmp/botctrl.py start-mowing" | sed 's/^/    /'
elapsed

echo "== motion check: ${MOTION_SECONDS}s on /cmd_vel (judged) and /joy_vel (reported)"
# Per-topic floors, deliberately different:
#   /cmd_vel  - the twist mux output. This is the one that proves the command
#               reached the behaviour and something is driving the wheels.
#   /joy_vel  - the joystick bridge. With OM_TELEOP_ENABLED=False nothing publishes
#               it, so judging it would fail a perfectly good run. It is reported so
#               a reader sees the difference between "silent" and "absent".
# Real measurement vs sim constant (task-85): samples and peaks below are measured
# on the wire. The pose the sim reports is dead reckoning (no GPS in sim) and
# OM_ENABLE_MOWER=False means the blade is not modelled - those are harness
# properties, not product behaviour.
docker cp "$DEV/motion_check.py" "$NAME:/tmp/motion_check.py" || { echo "BLOCKED BY EXEC TEARDOWN: could not copy the measurement tool into the container - no measurement was taken"; exit 4; }
# Run it DETACHED and poll, rather than holding one 60s foreground exec open.
# A long-lived exec through the guard is exactly what its socket resets kill, and
# the failure looks like "the measurement produced nothing" (observed: the check
# printed no line at all and the run went red while the mower was demonstrably
# MOWING). Short retried execs against a log file survive that.
start_motion() {
    docker exec -d "$NAME" bash -c "rm -f /tmp/motion.log; \
        source /opt/ros/noetic/setup.bash && source /opt/prebuilt/slic3r/setup.bash && \
         source /opt/open_mower_ros/devel/setup.bash && \
         python3 /tmp/motion_check.py --duration $MOTION_SECONDS \
         --topic \"/cmd_vel=10\" --topic \"/joy_vel=0\" > /tmp/motion.log 2>&1; \
         echo RC=\$? >> /tmp/motion.log" >/dev/null 2>&1
}
MOTION_RC=1
for attempt in 1 2 3; do
    start_motion
    sleep 8
    if docker exec "$NAME" test -s /tmp/motion.log; then MOTION_START_OK=1; break; fi
    echo "    motion check start attempt $attempt did not take; retrying"
done
if [ "${MOTION_START_OK:-0}" -ne 1 ]; then
    # The measurement was never taken, so it has no verdict. Reporting that as a
    # failed measurement would be the same lie in a different costume.
    echo "BLOCKED BY EXEC TEARDOWN: the motion check could not be started - every"
    echo "    detached exec was torn down before it ran. No measurement was taken,"
    echo "    so there is no result to report about the product."
    exit 4
fi
for i in $(seq 1 $(( MOTION_SECONDS / 5 + 24 ))); do
    out=$(docker exec "$NAME" bash -c 'cat /tmp/motion.log 2>/dev/null' 2>/dev/null)
    if echo "$out" | grep -q '^RC='; then
        echo "$out" | grep -v '^RC=' | sed 's/^/    /'
        MOTION_RC=$(echo "$out" | sed -n 's/^RC=//p')
        break
    fi
    sleep 5
done
if [ -z "${MOTION_RC:-}" ]; then
    echo "    motion check never reported - the container may have died"
    MOTION_RC=1
fi
elapsed

echo "== state after the run"
dx "python3 /tmp/botctrl.py status --once" | sed 's/^/    /'

if [ "$MOTION_RC" -ne 0 ]; then
    echo "SMOKE NOT OK after $((SECONDS - START))s"
    exit "$MOTION_RC"
fi
echo "SMOKE OK in $((SECONDS - START))s   (teardown: bash docker/dev/sim-down.sh)"
