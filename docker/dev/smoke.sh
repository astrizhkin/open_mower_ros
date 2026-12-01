#!/usr/bin/env bash
# smoke.sh - the standing regression baseline: bring-up, readiness, one mowing
# command, and proof that something moved. Exit 0 = green.
#
#   bash docker/dev/smoke.sh
#
# Safe to run on its own: if the container is not up it calls sim-up.sh and passes
# its exit code through unchanged.
#
# Exit codes - the contract the next harness reads programmatically:
#   0  green: every judged reading met its own expectation
#   1  the answer is no: something was measured and failed, or the stack crashed
#      with an error it named itself
#   2  bad usage (a bash syntax error can also surface as 2 - see the README)
#   3  not a clean run: a precondition of the test itself failed (wrong state)
#   4  environment: the question could not be asked - the container was unreachable,
#      the measurement could not be started, the master was unreachable. No
#      measurement, no verdict about the product.
#
# Timing, stated honestly: the task brief targets "under two minutes". That is not
# achievable under QEMU emulation, and pretending otherwise would make the first
# red run look like a product failure. Measured on this host: a cold stack is NOT at
# readiness at 300 s and IS at readiness about 5 minutes after start (run12: NOT
# READY at 308 s; 15 nodes and a publisher on /mower/status five minutes in). So
# READY_WAIT defaults to 600 - and the README says so, because the two must agree:
# when the script said 600 and the page said 300, QA's phase ran 666 s over the
# 10-minute cap in TEAM.md 4.5 with nobody having chosen the number. On this host the
# cap is exceeded by the cold start itself; that is a host fact to report, not a
# number to shrink until the test fits.
# No `set -u`: the ROS setup scripts read variables they do not define.
set -o pipefail

DEV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=${WS:-"$(cd "$DEV_DIR/../../../.." && pwd)"}
# docker run bind sources go through the $WS-derived path, not the script's own
# location: the daemon validates paths against its own filesystem view (sim-up.sh).
REPO="$WS/src/open_mower_ros"
DEV="$REPO/docker/dev"
PREFIX=${OMQA_PREFIX:-omqa}
NAME=${SIM_NAME:-$PREFIX-dev}
PROBE=${PREFIX}-probe
NET=${PREFIX}-net
IMAGE=${SIM_IMAGE:-striga-omdebug}
READY_WAIT=${READY_WAIT:-600}
MOTION_SECONDS=${MOTION_SECONDS:-60}
# /cmd_vel is judged on BOTH a count floor and a minimum peak: ten zero Twists meet
# a count and prove nothing (T1.3 review finding 1). 0.05 m/s is deliberately low -
# it is "the wheels were asked to turn", not a speed specification.
CMD_VEL_FLOOR=${CMD_VEL_FLOOR:-10}
CMD_VEL_PEAK=${CMD_VEL_PEAK:-0.05}
SRC='source /opt/ros/noetic/setup.bash && source /opt/prebuilt/slic3r/setup.bash && source /opt/open_mower_ros/devel/setup.bash'

START=$SECONDS
elapsed() { echo "    [+ $((SECONDS - START))s]"; }

# `docker exec` through the guard occasionally resets; a smoke test that dies on a
# transient socket error is not a smoke test. Four attempts, and each failure is
# printed rather than swallowed (TEAM.md: every detached exec needs a retry loop).
# Callers MUST check the status before parsing the output - an empty answer and an
# unanswered question are different facts (T1.3 review finding 5).
dx_ok=0
dx() {
    for i in 1 2 3 4; do
        out=$(docker exec "$NAME" bash -c "$1" 2>&1) && { dx_out="$out"; dx_ok=1; return 0; }
        echo "    exec attempt $i failed: $(echo "$out" | head -1)"
        sleep 3
    done
    dx_out="$out"; dx_ok=0
    return 1
}
# Print what dx got, or stop with 4 if the question was never answered.
dx_or_die() {
    local label="$1"; shift
    if dx "$*"; then
        echo "$dx_out" | sed 's/^/    /'
    else
        echo "NOT MEASURED: could not reach the container for: $label"
        echo "    (4 exec attempts failed). This is the environment; it is not a"
        echo "    statement about the product or about the thing being looked for."
        exit 4
    fi
}

if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
    echo "== sim not running; calling sim-up.sh"
    # Propagate, do not flatten: sim-up.sh distinguishes 1 (the answer is no) from 4
    # (the environment refused). Collapsing both to 1 is how a cold run's most common
    # failure came to report "the answer is no" (T1.3 review finding 3).
    bash "$DEV_DIR/sim-up.sh" || exit $?
fi

echo "== readiness gate (up to ${READY_WAIT}s): assert facts, do not sleep"
# The stack is the container's main process (sim-up.sh), so nothing here restarts it:
# docker owns its lifetime. If the container is gone, that is a fact to report, not a
# condition to work around.
READY=0
while [ $((SECONDS - START)) -lt "$READY_WAIT" ]; do
    if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
        echo "    $NAME is no longer running"
        break
    fi
    # `timeout` inside the container, not just around the docker call: an exec whose
    # remote command hangs holds the harness open with no output at all (run13: the
    # gate sat silent for ten minutes on a stack that answered instantly by hand).
    #
    # And the ANSWER is checked, not just the exit status: the guard can reset the
    # stream and still hand back rc 0 with nothing in it, which reads as "zero nodes"
    # on a stack that answers instantly by hand (run14). An empty answer is retried;
    # a zero count from a real answer is a real zero.
    gate_out=""
    for i in 1 2 3 4; do
        if dx "$SRC && timeout 20 rosnode list 2>/dev/null" && [ -n "$dx_out" ]; then
            gate_out="$dx_out"
            break
        fi
        echo "    rosnode list answered empty (attempt $i) - retrying"
        sleep 3
    done
    nodes=$(echo "$gate_out" | grep -cE '/mower_logic|/mower_comms$|/xbot_monitoring')
    echo "    nodes=${nodes:-0} of $(echo "$gate_out" | grep -c .) reported (need 3)"
    if [ "${nodes:-0}" -ge 3 ]; then
        # "Is there a publisher on /mower/status" rather than "wait for a message":
        # rostopic info answers in under a second, while `rostopic echo -n1` blocks
        # until a message arrives and is the call the guard most often kills - which
        # turned a healthy stack into NOT READY in run11. Live data is proven by the
        # motion check, which subscribes and counts; the gate only asks whether the
        # graph is up.
        pub_out=""
        for i in 1 2 3; do
            if dx "$SRC && timeout 15 rostopic info /mower/status 2>/dev/null" && [ -n "$dx_out" ]; then
                pub_out="$dx_out"
                break
            fi
            sleep 3
        done
        pub=$(echo "$pub_out" | grep -cE '^ \* /')
        if [ "${pub:-0}" -ge 1 ]; then
            echo "    3 nodes up and /mower/status has a publisher"
            READY=1
            break
        fi
    fi
    sleep 10
done
elapsed
if [ "$READY" -ne 1 ]; then
    echo "NOT READY after ${READY_WAIT}s."
    if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
        echo "  the container is still running and roslaunch has not reached readiness."
        echo "  This is a slow start, not a crash. Re-run with a bigger budget:"
        echo "      READY_WAIT=1200 bash docker/dev/smoke.sh"
        docker logs --tail 20 "$NAME" 2>&1 | sed 's/^/    /'
        exit 1
    fi
    # The container exited. A crash and an environment kill can look alike from here,
    # so the log decides and, when it does not, the script says so instead of naming
    # a cause (T1.3 review finding 6).
    state=$(docker inspect -f '{{.State.Status}} exit={{.State.ExitCode}} oom={{.State.OOMKilled}}' "$NAME" 2>/dev/null)
    echo "  $NAME exited on its own ($state). Last lines of its log:"
    docker logs --tail 20 "$NAME" 2>&1 | sed 's/^/    /'
    if docker logs "$NAME" 2>&1 | grep -qE 'RLException|process has died|ERROR: cannot launch node'; then
        echo "  roslaunch named its own failure above - that is a bring-up failure."
        exit 1
    fi
    echo "  Cannot tell why it exited. Not attributing it to the simulation, and not"
    echo "  blaming the environment without evidence either - report the blockage."
    exit 4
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
        echo "NOT MEASURED: could not reach the container to check for botctrl"
        echo "    ($CHECK_ERRORS exec attempts failed). This is the environment, not the"
        echo "    harness, and it is not a statement that the file is missing."
        exit 4
    fi
    echo "    /tmp/botctrl.py is missing in the container."
    echo "    botctrl lives in striga_cli/ros/botctrl.py (NOT in this repo); sim-up.sh copies it in."
    exit 1
fi
dx_or_die "botctrl status --once" "timeout 60 python3 /tmp/botctrl.py status --once"
elapsed

# The command only works from IDLE - mower_logic dispatches handle_action to the
# CURRENT behaviour - so a stack left MOWING by a previous run cannot exercise the
# command path at all. Say so and stop, instead of waiting for a state that will
# never arrive and reporting a red that is really "you ran this twice".
#
# The state is read from a successful call only. If botctrl answered without a
# robot_state line, that is "no state reported" (4), not "the stack is in unknown"
# (3) - an unobserved state must not be reported as a state (T1.3 review finding 5).
STATE=""
STATE_RC=1
for i in 1 2 3 4; do
    if dx "timeout 60 python3 /tmp/botctrl.py status --once"; then
        STATE_RC=0
        STATE=$(echo "$dx_out" | sed -n 's/.*robot_state  \([A-Z]*\).*/\1/p' | head -1)
        break
    fi
    echo "    state check attempt $i failed"; sleep 3
done
if [ "$STATE_RC" -ne 0 ]; then
    echo "NOT MEASURED: could not reach the container to read the state."
    exit 4
fi
if [ -z "$STATE" ]; then
    echo "NOT MEASURED: botctrl answered, but with no robot_state line - no state was observed."
    echo "    Not reporting a state that was never seen."
    exit 4
fi
echo "    state before the command: $STATE"
if [ "$STATE" != "IDLE" ]; then
    echo "NOT A CLEAN RUN: the stack is in $STATE, not IDLE."
    echo "    The mowing command is dispatched to the current behaviour, so it cannot be"
    echo "    exercised from here. Teardown and re-run:"
    echo "      bash docker/dev/sim-down.sh && bash docker/dev/sim-up.sh && bash docker/dev/smoke.sh"
    exit 3
fi

echo "== one mowing command (botctrl waits for IDLE itself; do not add a sleep)"
# Bounded by `timeout` so a stack that never reaches IDLE cannot hang the harness -
# a baseline that has to be killed by hand is not a baseline.
#
# The send's status is part of the verdict. Discarding it (as this script used to)
# means the green path does not depend on the command having been sent at all.
SEND_RC=1
for i in 1 2 3 4; do
    if dx "timeout 120 python3 /tmp/botctrl.py start-mowing"; then
        SEND_RC=0
        echo "$dx_out" | sed 's/^/    /'
        break
    fi
    echo "    command attempt $i failed"; sleep 3
done
if [ "$SEND_RC" -ne 0 ]; then
    echo "NOT MEASURED: the mowing command could not be delivered to the container."
    exit 4
fi
elapsed

echo "== motion check: ${MOTION_SECONDS}s on /cmd_vel (judged) and /joy_vel (reported)"
# Per-topic expectations, deliberately different:
#   /cmd_vel  - the twist mux output. Judged on a count floor AND a minimum peak:
#               the peak is what proves the command reached the behaviour, because a
#               bare count is met by ten zero Twists from a stationary mower.
#   /joy_vel  - the joystick bridge. With OM_TELEOP_ENABLED=False nothing publishes
#               it, so judging it would fail a perfectly good run. It is reported so
#               a reader sees the difference between "silent" and "absent".
# Real measurement vs sim constant (task-85): samples and peaks below are measured
# on the wire. The pose the sim reports is dead reckoning (no GPS in sim) and
# OM_ENABLE_MOWER=False means the blade is not modelled - those are harness
# properties, not product behaviour.
#
# The measurement runs in its OWN container sharing the stack's network namespace,
# started by `docker run -d` and polled with short calls. It used to be a detached
# `docker exec` inside the stack, which put the measurement at the mercy of exec
# teardown; `docker run` owns its lifetime the same way it owns the stack's.
docker rm -f "$PROBE" >/dev/null 2>&1
# --entrypoint bash: the image's default entrypoint is the mower's own startup
# script, which fails on a missing version_info.env and exits 1. Passing the command
# without overriding the entrypoint hands it to that script, and the container's exit
# code then looks like a failed measurement from a tool that never ran (run15).
PROBE_ID=$(docker run -d --name "$PROBE" --network "container:$NAME" \
    -v "$REPO:/opt/open_mower_ros:ro" \
    -e ROS_MASTER_URI=http://127.0.0.1:11311/ -e ROS_IP=127.0.0.1 \
    --entrypoint bash "$IMAGE" -c "$SRC && python3 /opt/open_mower_ros/docker/dev/motion_check.py \
        --duration $MOTION_SECONDS \
        --topic '/cmd_vel=$CMD_VEL_FLOOR:$CMD_VEL_PEAK' --topic '/joy_vel=0'" 2>&1)
if [ $? -ne 0 ] || [ -z "$PROBE_ID" ]; then
    echo "BLOCKED: could not start the measurement container - no measurement was taken."
    echo "    $(echo "$PROBE_ID" | head -1)"
    echo "    No measurement, so no result to report about the product."
    exit 4
fi
MOTION_RC=''
for i in $(seq 1 $(( MOTION_SECONDS / 5 + 24 ))); do
    pstate=$(docker inspect -f '{{.State.Status}}' "$PROBE" 2>/dev/null)
    if [ "$pstate" = "exited" ]; then
        probe_log=$(docker logs "$PROBE" 2>&1)
        echo "$probe_log" | sed 's/^/    /'
        # The exit code is only a measurement verdict if the tool actually printed
        # one. An entrypoint failure, a missing file, or a crash before the first
        # sample has an exit code too - and taking it as the verdict is the same
        # mistake as a count of zero from a subscriber that never connected.
        if echo "$probe_log" | grep -q '^motion: '; then
            MOTION_RC=$(docker inspect -f '{{.State.ExitCode}}' "$PROBE" 2>/dev/null)
        else
            echo "    the measurement tool never printed a verdict - its exit code is not one"
        fi
        break
    fi
    if [ "$pstate" != "running" ] && [ -n "$pstate" ]; then
        echo "    measurement container ended in state '$pstate' without reporting"
        docker logs "$PROBE" 2>&1 | sed 's/^/    /'
        break
    fi
    sleep 5
done
docker rm -f "$PROBE" >/dev/null 2>&1
if [ -z "$MOTION_RC" ]; then
    # The measurement never reported. That is not a "no" - it is the absence of an
    # answer, and it must not be reported as one (T1.3 review finding 4).
    echo "BLOCKED: the measurement container never reported a result."
    echo "    No measurement was taken, so there is no verdict about the product."
    exit 4
fi
elapsed

echo "== state after the run"
dx_or_die "botctrl status --once (after)" "timeout 60 python3 /tmp/botctrl.py status --once"

if [ "$MOTION_RC" -ne 0 ] || [ "$SEND_RC" -ne 0 ]; then
    echo "SMOKE NOT OK after $((SECONDS - START))s (motion rc=$MOTION_RC, command rc=$SEND_RC)"
    exit "$MOTION_RC"
fi
echo "SMOKE OK in $((SECONDS - START))s   (teardown: bash docker/dev/sim-down.sh)"
