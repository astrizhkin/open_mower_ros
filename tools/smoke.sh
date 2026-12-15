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
# READY at 308 s; 15 nodes and a publisher were present when checked by hand about
# five minutes later - which is an inference from one run, not a measured cold-start
# figure, and QA's cold run neither confirmed nor contradicted it). So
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
#
# The sentinel is the point. `docker exec` propagates the REMOTE command's exit code,
# so a container that was reached and answered "no" (rc 1) is indistinguishable from a
# transport failure if you look at the status alone - and every call site then resolves
# that ambiguity toward 4, which is the original bug wearing the fix's clothes
# (T1.3 review finding 11). So the remote command prints its own return code, and the
# PRESENCE of that line is proof the transport worked. Absence is the only transport
# failure. dx_rc is then a real answer, not an inference.
dx_ok=0
dx_rc=-1
dx_out=""
# The payload runs in a SUBSHELL. Without it, a payload that calls `exit` (botctrl does,
# and so does any command the product refuses) ends the wrapper shell before the
# sentinel is printed, and a refusal is then indistinguishable from a transport
# failure - which is the exact bug the sentinel exists to close.
dx() {
    for i in 1 2 3 4; do
        out=$(docker exec "$NAME" bash -c "( $1 ); echo __DX_RC=\$?" 2>&1)
        marked=$(printf '%s\n' "$out" | sed -n 's/^__DX_RC=\([0-9]*\)$/\1/p' | tail -1)
        if [ -n "$marked" ]; then
            dx_out=$(printf '%s\n' "$out" | sed '/^__DX_RC=[0-9]*$/d')
            dx_rc=$marked
            dx_ok=1
            return 0
        fi
        echo "    exec attempt $i failed: $(echo "$out" | head -1)"
        sleep 3
    done
    dx_out="$out"; dx_rc=-1; dx_ok=0
    return 1
}
# A read that could not be asked is 4; a read that was answered and failed is 1.
dx_or_die() {
    local label="$1"; shift
    if ! dx "$*"; then
        echo "NOT MEASURED: could not reach the container for: $label"
        echo "    (4 exec attempts returned no sentinel, so the question was never"
        echo "    answered). This is the environment; it is not a statement about the"
        echo "    product or about the thing being looked for."
        exit 4
    fi
    echo "$dx_out" | sed 's/^/    /'
    if [ "$dx_rc" -ne 0 ]; then
        echo "NOT OK: $label ran inside the container and returned $dx_rc."
        echo "    The question was asked and the answer was no - that is exit 1, not 4."
        exit 1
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
        # Parse the Publishers: section only. `rostopic info` prints both a
        # Publishers: and a Subscribers: block in the same ' * /name' format, so a
        # grep of that pattern passes the gate for a topic with only a subscriber -
        # and the line printed below would claim something it had not measured
        # (T1.3 review finding 14).
        pub=$(echo "$pub_out" | awk '/^Publishers:/{f=1;next} /^Subscribers:/{f=0} f' | grep -cE '^ \* /')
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
    echo "    Nothing was measured - this is a precondition failure, exit 3."
    exit 3
fi
dx_or_die "botctrl status --once" "timeout 60 python3 /tmp/botctrl.py status --once"
elapsed

# The command only works from IDLE - mower_logic dispatches handle_action to the
# CURRENT behaviour - so a stack left MOWING by a previous run cannot exercise the
# command path at all. Say so and stop, instead of waiting for a state that will
# never arrive and reporting a red that is really "you ran this twice".
#
# The state is read from an ANSWERED call only. Three different facts, three codes:
# no sentinel (4, the question was never asked); botctrl ran and failed (1, the answer
# was no); botctrl ran fine but printed no robot_state line (4, nothing was observed).
# Reporting "the stack is in unknown" for the third case would state a state that was
# never seen (T1.3 review findings 5 and 11).
STATE=""
if ! dx "timeout 60 python3 /tmp/botctrl.py status --once"; then
    echo "NOT MEASURED: could not reach the container to read the state (no sentinel)."
    exit 4
fi
if [ "$dx_rc" -ne 0 ]; then
    echo "NOT OK: the state read ran inside the container and returned $dx_rc."
    exit 1
fi
STATE=$(echo "$dx_out" | sed -n 's/.*robot_state  \([A-Z]*\).*/\1/p' | head -1)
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
# The send's status is part of the verdict: discarding it (as this script used to)
# means the green path does not depend on the command having been sent at all.
#
# SENT ONCE. Retrying a read is safe; retrying a write is a decision, and before the
# sentinel existed a product refusal looked like a transport failure - so a command the
# product refused would have been sent four times. If that ever runs against something
# that is not a simulator, it is a hazard, not a robustness feature.
if dx "timeout 120 python3 /tmp/botctrl.py start-mowing"; then
    echo "$dx_out" | sed 's/^/    /'
    SEND_RC=$dx_rc
    if [ "$SEND_RC" -ne 0 ]; then
        echo "NOT OK: the mowing command WAS delivered and the product refused it (rc $SEND_RC)."
        echo "    That is exit 1 - the question was asked and the answer was no. It is not"
        echo "    retried: a write gets sent once."
    fi
else
    echo "NOT MEASURED: the mowing command could not be delivered - no sentinel came back,"
    echo "    so it is unknown whether the product ever saw it. Exit 4, and NOT retried:"
    echo "    retrying a write whose delivery is unknown can duplicate an action that ran."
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
    --label "omqa.prefix=$PREFIX" \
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
# Report-only. The measurement has already happened and been judged; a guard reset on
# this final print must not turn a finished green into exit 4 (T1.3 review finding
# 16). If it fails, say so and let the verdict stand on what was actually measured.
if dx "timeout 60 python3 /tmp/botctrl.py status --once"; then
    echo "$dx_out" | sed 's/^/    /'
    if [ "$dx_rc" -ne 0 ]; then
        echo "    (after-state read returned $dx_rc - reported, not judged)"
    fi
else
    echo "    after-state read could not be completed (no sentinel) - reported, not judged."
    echo "    The verdict above does not depend on it."
fi

if [ "$MOTION_RC" -ne 0 ] || [ "$SEND_RC" -ne 0 ]; then
    echo "SMOKE NOT OK after $((SECONDS - START))s (motion rc=$MOTION_RC, command rc=$SEND_RC)"
    exit "$MOTION_RC"
fi
echo "SMOKE OK in $((SECONDS - START))s   (teardown: bash docker/dev/sim-down.sh)"
