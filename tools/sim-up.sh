#!/usr/bin/env bash
# sim-up.sh - broker + simulation container for the dev harness (TEAM.md §4.3, §4.4).
#
#   bash tools/sim-up.sh            # headless (the only mode that works here)
#   bash tools/sim-up.sh --gui      # refuses, and says why
#
# Exit codes - the same contract smoke.sh documents, because a reader scripts against
# both:
#   0  brought up
#   1  the answer is no: a prerequisite is missing, or the stack started and crashed
#      with an error roslaunch named itself
#   2  bad usage (--gui, unknown argument)
#   4  environment: the question could not be asked (the daemon will not bind this
#      workspace, docker refused to create/start the container, the guard dropped it)
#
# The stack is the container's MAIN PROCESS. roslaunch is PID 1, so `docker run`
# owns its lifetime and `docker rm -f` is the shutdown. It used to be started with
# `docker exec -d`, which put the harness in the position of depending on a detached
# exec surviving - and on this host it does not. Nothing here defeats a teardown:
# the stack simply is not started through the exec channel any more.
#
# Everything this starts is named omqa-* (or $OMQA_PREFIX-*) so cleanup is
# unambiguous, and every path the run can write to is INSIDE the container:
# ROS_HOME, RECORDINGS_PATH and ROS_LOG_DIR are not bind-mounted, because a test run
# that writes into the owner's ros_home/ is a harness defect (TEAM.md §4.3: a task-2
# run overwrote the owner's autoload.bag / autoload.geojson / checkpoint.bag that way).
# The one owner-owned directory that IS bind-mounted, mower_params/, is mounted :ro:
# every consumer of PARAMS_PATH in the launch tree is a reader (rosparam
# command="load" / --params-file) and nothing in the stack writes there. The
# deployed-params freshness gate (task-244, runner step 12) exists to detect those
# files changing under us; a harness that could write to them would be both suspect
# and witness (task-247).
#
# No `set -u`: the ROS setup scripts read variables they do not define.
set -o pipefail

HEADLESS=1
for a in "$@"; do
    case "$a" in
        --headless) HEADLESS=1 ;;
        --gui)
            echo "sim-up: --gui needs an X11 bind and host networking."
            echo "        Both are denied by the Docker guard in this workspace (TEAM.md §1.2),"
            echo "        so there is no GUI path here at all. The upstream devenv/ compose is the"
            echo "        owner-machine GUI route and is left alone on purpose."
            exit 2 ;;
        *) echo "sim-up: unknown argument '$a' (only --headless and --gui exist)"; exit 2 ;;
    esac
done

# Workspace root: $WS if set, otherwise derived from where this script lives
# (tools -> open_mower_ros -> src -> workspace). Never a hardcoded /home/...
DEV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=${WS:-"$(cd "$DEV_DIR/../../.." && pwd)"}
REPO="$WS/src/open_mower_ros"
# Every bind source below goes through $REPO, not through $DEV_DIR. The script may
# be reached through a path the Docker daemon cannot see (an agent or nested
# container mounts the same tree elsewhere); the daemon validates bind sources
# against its own filesystem, so mixing the two views produces "outside allowed
# roots" on some mounts and not others. One path, derived once, is the fix.
# DEV is the CONF directory: mosquitto.dev.conf stayed in docker/dev when the
# scripts moved to tools/ (owner ruling 2026-12-15) — DEV deliberately names the
# old directory, because that is where the config file is.
DEV="$REPO/docker/dev"

IMAGE=${SIM_IMAGE:-striga-omdebug}
# One prefix for all three objects. Overriding only the container name used to leave
# the broker and network shared between two concurrent runs, so each run tore down
# the other's broker.
PREFIX=${OMQA_PREFIX:-omqa}
NAME=${SIM_NAME:-$PREFIX-dev}
BROKER=${PREFIX}-broker
NET=${PREFIX}-net

for f in "$WS/striga-container/striga.env" "$REPO/devel/setup.bash"; do
    if [ ! -e "$f" ]; then
        echo "sim-up: missing $f"
        echo "        striga.env is the owner's env file (never edited by a test);"
        echo "        devel/setup.bash comes from building the workspace (TEAM.md §2.2)."
        # Nothing was measured here: a required input is absent. That is the contract's
        # 3 (a precondition of the test failed), not 1 (a measurement answered no).
        exit 3
    fi
done

echo "== workspace: $WS"
echo "== image:     $IMAGE"
echo "== objects:   $NAME $BROKER $NET"

# The bind sources below must be paths the DOCKER DAEMON can see, not merely paths
# this shell can see. They are usually the same, but not always: an agent or a
# nested container reaches the same tree through a different mount, and the daemon
# then rejects every bind with "outside allowed roots". Fail here with the fix,
# rather than half-starting a stack and reporting success.
PROBE_ERR=$(docker run --rm -v "$REPO:/_probe:ro" "$IMAGE" true 2>&1 >/dev/null)
if [ -n "$PROBE_ERR" ]; then
    echo "sim-up: the Docker daemon cannot bind $REPO."
    # The denial is the only instrument that names the root the daemon accepts
    # (docker inspect is denied by the guard here), so print it instead of
    # discarding it - the README tells the reader to read the path out of it.
    echo "    the daemon said: $(echo "$PROBE_ERR" | head -2 | tr '\n' ' ')"
    echo "        Set WS to the path the DAEMON sees and re-run, e.g.:"
    echo "          WS=/path/the/daemon/sees bash tools/sim-up.sh"
    exit 4
fi

# A stale container holding the name (and the MQTT client id) is the single most
# common cause of a confusing run, so remove it before starting.
# Remove by name AND by label: a run started with SIM_NAME=... would otherwise leave
# its container behind for the next run to collide with (T1.3 review finding 15).
docker ps -aq --filter "label=omqa.prefix=$PREFIX" 2>/dev/null | xargs -r docker rm -f >/dev/null 2>&1
docker rm -f "$NAME" "$BROKER" >/dev/null 2>&1
docker network create "$NET" >/dev/null 2>&1

echo "== broker"
docker run -d --name "$BROKER" --network "$NET" \
    --label "omqa.prefix=$PREFIX" \
    -v "$DEV/mosquitto.dev.conf:/mosquitto/config/mosquitto.conf:ro" \
    eclipse-mosquitto:2 >/dev/null \
    || { echo "sim-up: broker failed to start (environment)"; exit 4; }

echo "== sim container ($NAME): created, seeded, then started"
# Created, not started: the fixture has to be inside before roslaunch becomes PID 1,
# and docker cp works on a created container. The entrypoint moves the seeded files
# into ROS_HOME and then exec's roslaunch, so roslaunch IS the container.
docker create --name "$NAME" --network "$NET" \
    --label "omqa.prefix=$PREFIX" \
    --env-file "$WS/striga-container/striga.env" \
    -e ROS_MASTER_URI=http://127.0.0.1:11311/ -e ROS_IP=127.0.0.1 \
    -e PARAMS_PATH=/data/mower_params -e ROS_HOME=/tmp/ros \
    -e RECORDINGS_PATH=/tmp/recordings -e ROS_LOG_DIR=/tmp/roslog \
    -e OM_HW_SIMULATION=True -e OM_TELEOP_ENABLED=False \
    -e OM_BODY=STRIGA -e OM_GAMEPAD=xbox_bt \
    -e OM_HEATMAP_SENSOR_IDS=om_surface_angle,om_height,om_rssi=1 \
    -e OM_ENABLE_MOWER=False \
    -e OM_ENABLE_RECORDING=False -e OM_ENABLE_RECORDING_ALL=False \
    -e OM_MQTT_PUBLISH_JSON=True \
    -e OM_MQTT_HOSTNAME="$BROKER" -e OM_MQTT_PORT=1883 \
    -v "$REPO:/opt/open_mower_ros" \
    -v "$WS/striga-container/mower_params:/data/mower_params:ro" \
    --entrypoint bash "$IMAGE" -c '
        mkdir -p /tmp/ros
        [ -f /tmp/seed_map.geojson ]      && cp /tmp/seed_map.geojson      /tmp/ros/map.geojson
        [ -f /tmp/seed_autoload.geojson ] && cp /tmp/seed_autoload.geojson /tmp/ros/autoload.geojson
        cd /opt/open_mower_ros
        source /opt/ros/noetic/setup.bash
        source /opt/prebuilt/slic3r/setup.bash
        source /opt/open_mower_ros/devel/setup.bash
        exec roslaunch open_mower open_mower.launch' \
    || { echo "sim-up: could not create $NAME (environment)"; exit 4; }

# mower_map_service resolves map_filename against the node cwd, which is ROS_HOME.
# With ROS_HOME=/tmp/ros there is no map there, so the run fails as a mowing-path
# failure when it is really a harness gap. Copy the owner's fixture IN; never mount
# ros_home read-write, and never write back.
for pair in "map.geojson:seed_map.geojson" "autoload.geojson:seed_autoload.geojson"; do
    src="${pair%%:*}"; dst="${pair##*:}"
    if [ ! -f "$WS/striga-container/ros_home/$src" ]; then
        echo "sim-up: missing fixture $WS/striga-container/ros_home/$src (precondition, exit 3)"
        exit 3
    fi
    docker cp "$WS/striga-container/ros_home/$src" "$NAME:/tmp/$dst" \
        || { echo "sim-up: could not seed $src into $NAME (environment)"; exit 4; }
done

# botctrl is not in this repo - it lives in striga_cli/ros/botctrl.py and the sim
# container does not mount that repo. Copy it in (stdlib only, no build step) and
# say so, rather than pointing at a path that does not exist.
if [ -f "$WS/src/striga_cli/ros/botctrl.py" ]; then
    docker cp "$WS/src/striga_cli/ros/botctrl.py" "$NAME:/tmp/botctrl.py" \
        || { echo "sim-up: could not copy botctrl.py into $NAME (environment)"; exit 4; }
    echo "    copied striga_cli/ros/botctrl.py -> $NAME:/tmp/botctrl.py"
else
    echo "    striga_cli/ros/botctrl.py not found under $WS/src - smoke.sh will report it"
fi

echo "== starting (roslaunch is the container's main process; log: docker logs $NAME)"
docker start "$NAME" || { echo "sim-up: could not start $NAME (environment)"; exit 4; }
sleep 12
if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
    # The container exited on its own. Do not name a cause the log does not name:
    # a config/product crash and an environment kill can look alike from here.
    state=$(docker inspect -f '{{.State.Status}} exit={{.State.ExitCode}} oom={{.State.OOMKilled}}' "$NAME" 2>/dev/null)
    echo "sim-up: $NAME exited immediately ($state). Last lines of its log:"
    docker logs --tail 20 "$NAME" 2>&1 | sed 's/^/    /'
    if docker logs "$NAME" 2>&1 | grep -qE 'RLException|process has died|ERROR: cannot launch node'; then
        echo "  roslaunch named its own failure above - that is a bring-up failure, not an environment block."
        exit 1
    fi
    echo "  Cannot tell why it exited; do not attribute it to the simulation without evidence."
    exit 4
fi
# Wait briefly for the first log output, but do not fail on its absence. In a
# non-tty container roslaunch's stdout is block-buffered and its first lines can
# appear well after the process is healthy (run11: empty at 12 s, every node up
# minutes later). PID 1 is roslaunch, so a running container IS a started roslaunch;
# if it had failed to launch, it would have exited and the branch above would have
# said so. Readiness is smoke.sh's to judge, with a measured budget.
for i in 1 2 3 4 5; do
    if docker logs "$NAME" 2>&1 | grep -q .; then
        echo "    roslaunch is PID 1 in $NAME and is producing output"
        break
    fi
    sleep 12
done
if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
    echo "sim-up: $NAME exited during the log wait."
    docker logs --tail 20 "$NAME" 2>&1 | sed 's/^/    /'
    exit 4
fi
echo "    (no log line yet is not a failure - see the comment above)"
echo "    roslaunch is PID 1 in $NAME - docker owns its lifetime, docker rm is the shutdown"

echo "== up. Next: bash tools/smoke.sh   (it waits for readiness; do not add a sleep)"
echo "   Teardown: bash tools/sim-down.sh"
