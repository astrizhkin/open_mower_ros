#!/usr/bin/env bash
# sim-up.sh - broker + simulation container for the dev harness (TEAM.md §4.3, §4.4).
#
#   bash docker/dev/sim-up.sh            # headless (the only mode that works here)
#   bash docker/dev/sim-up.sh --gui      # refuses, and says why
#
# Everything this starts is named omqa-* so cleanup is unambiguous, and every path
# the run can write to is INSIDE the container: ROS_HOME, RECORDINGS_PATH and
# ROS_LOG_DIR are not bind-mounted, because a test run that writes into the owner's
# ros_home/ is a harness defect (TEAM.md §4.3: a task-2 run overwrote the owner's
# autoload.bag / autoload.geojson / checkpoint.bag that way).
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
# (docker/dev -> open_mower_ros -> src -> workspace). Never a hardcoded /home/...
DEV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=${WS:-"$(cd "$DEV_DIR/../../../.." && pwd)"}
REPO="$WS/src/open_mower_ros"
# Every bind source below goes through $REPO, not through $DEV_DIR. The script may
# be reached through a path the Docker daemon cannot see (an agent or nested
# container mounts the same tree elsewhere); the daemon validates bind sources
# against its own filesystem, so mixing the two views produces "outside allowed
# roots" on some mounts and not others. One path, derived once, is the fix.
DEV="$REPO/docker/dev"

for f in "$WS/striga-container/striga.env" "$REPO/devel/setup.bash"; do
    if [ ! -e "$f" ]; then
        echo "sim-up: missing $f"
        echo "        striga.env is the owner's env file (never edited by a test);"
        echo "        devel/setup.bash comes from building the workspace (TEAM.md §2.2)."
        exit 1
    fi
done

IMAGE=${SIM_IMAGE:-striga-omdebug}
NAME=${SIM_NAME:-omqa-dev}
BROKER=omqa-broker

echo "== workspace: $WS"
echo "== image:     $IMAGE"

# The bind sources below must be paths the DOCKER DAEMON can see, not merely paths
# this shell can see. They are usually the same, but not always: an agent or a
# nested container reaches the same tree through a different mount, and the daemon
# then rejects every bind with "outside allowed roots". Fail here with the fix,
# rather than half-starting a stack and reporting success.
if ! docker run --rm -v "$REPO:/_probe:ro" "$IMAGE" true >/dev/null 2>&1; then
    echo "sim-up: the Docker daemon cannot bind $REPO."
    echo "        This shell sees the workspace at $WS, but the daemon has its own view of the"
    echo "        filesystem. Set WS to the path the DAEMON sees and re-run, e.g.:"
    echo "          WS=/path/the/daemon/sees bash docker/dev/sim-up.sh"
    exit 1
fi

# A stale container holding the name (and port 9002, and the MQTT client id) is the
# single most common cause of a confusing run, so remove it before starting.
docker rm -f "$NAME" "$BROKER" >/dev/null 2>&1
docker network create omqa-net >/dev/null 2>&1

echo "== broker"
docker run -d --name "$BROKER" --network omqa-net \
    -v "$DEV/mosquitto.dev.conf:/mosquitto/config/mosquitto.conf:ro" \
    eclipse-mosquitto:2 >/dev/null || { echo "sim-up: broker failed to start"; exit 1; }

echo "== sim container ($NAME)"
docker run -d --name "$NAME" --entrypoint sleep --network omqa-net \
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
    -v "$WS/striga-container/mower_params:/data/mower_params" \
    "$IMAGE" infinity >/dev/null || { echo "sim-up: sim container failed to start"; exit 1; }
docker ps --format '{{.Names}}' | grep -qx "$NAME" || { echo "sim-up: $NAME is not running"; exit 1; }

# --env-file does not strip quotes (TEAM.md §4.3), which is why OM_BODY,
# OM_GAMEPAD and OM_HEATMAP_SENSOR_IDS are re-declared clean above. Do not "tidy"
# them into the env file: the file is the owner's and is never edited by a test.

echo "== map fixture"
# The guard occasionally resets the exec socket; a fixture step that dies on that
# is a harness bug, so every exec here retries and prints the failure (TEAM.md:
# every detached exec needs a retry loop).
try() {
    for i in 1 2 3 4; do
        "$@" && return 0
        echo "    attempt $i failed: $*"
        sleep 3
    done
    return 1
}
try docker exec "$NAME" mkdir -p /tmp/ros || { echo "sim-up: could not create /tmp/ros"; exit 1; }
# mower_map_service resolves map_filename against the node cwd, which is ROS_HOME.
# With ROS_HOME=/tmp/ros there is no map there, so the run fails as a mowing-path
# failure when it is really a harness gap. Copy the owner's fixture IN; never mount
# ros_home read-write, and never write back.
docker exec "$NAME" mkdir -p /tmp/ros
for f in map.geojson autoload.geojson; do
    if [ ! -f "$WS/striga-container/ros_home/$f" ]; then
        echo "sim-up: missing fixture $WS/striga-container/ros_home/$f"
        exit 1
    fi
    try docker cp "$WS/striga-container/ros_home/$f" "$NAME:/tmp/ros/$f" || exit 1
done
docker exec "$NAME" ls /tmp/ros | sed 's/^/    /'

echo "== botctrl"
# botctrl is not in this repo - it lives in striga_cli/ros/botctrl.py and the sim
# container does not mount that repo. Copy it in (stdlib only, no build step) and
# say so, rather than pointing at a path that does not exist.
if [ -f "$WS/src/striga_cli/ros/botctrl.py" ]; then
    try docker cp "$WS/src/striga_cli/ros/botctrl.py" "$NAME:/tmp/botctrl.py" \
        && echo "    copied striga_cli/ros/botctrl.py -> $NAME:/tmp/botctrl.py" \
        || { echo "    sim-up: could not copy botctrl.py into $NAME"; exit 1; }
else
    echo "    striga_cli/ros/botctrl.py not found under $WS/src - smoke.sh will report it"
fi

echo "== starting roslaunch (log: /tmp/roslaunch.log inside $NAME)"
# Confirm it actually started before saying "up". A detached exec that died on a
# guard reset looks identical to a successful one otherwise, and the next person
# spends their readiness timeout wondering why nothing was ever launched. The
# retry is around the whole start-and-check, not just the start: `docker exec -d`
# reports success even when the guard drops the process a moment later.
ROSLAUNCH_UP=0
for attempt in 1 2 3; do
    docker exec -d "$NAME" bash -c \
        "setsid bash -c 'source /opt/ros/noetic/setup.bash && source /opt/prebuilt/slic3r/setup.bash && \
         source /opt/open_mower_ros/devel/setup.bash && cd /opt/open_mower_ros && \
         roslaunch open_mower open_mower.launch > /tmp/roslaunch.log 2>&1' \
         </dev/null >/dev/null 2>&1" >/dev/null 2>&1
    sleep 12
    if docker exec "$NAME" test -s /tmp/roslaunch.log; then
        ROSLAUNCH_UP=1
        echo "    roslaunch is running (start attempt $attempt)"
        break
    fi
    echo "    start attempt $attempt did not take; retrying"
    docker exec "$NAME" bash -c 'pkill -f roslaunch; rm -f /tmp/roslaunch.log' >/dev/null 2>&1
done
if [ "$ROSLAUNCH_UP" -ne 1 ]; then
    echo "sim-up: roslaunch never started - /tmp/roslaunch.log stayed missing."
    echo "        The guard is dropping the detached exec. Re-run sim-up.sh; if it repeats,"
    echo "        start it by hand inside the container and report the guard errors."
    exit 1
fi

echo "== up. Next: bash docker/dev/smoke.sh   (it waits for readiness; do not add a sleep)"
echo "   Teardown: bash docker/dev/sim-down.sh"
