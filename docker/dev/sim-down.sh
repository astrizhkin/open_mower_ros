#!/usr/bin/env bash
# sim-down.sh - rule 15 as a command: remove what this harness started, and prove
# nothing else was left behind.
#
#   bash docker/dev/sim-down.sh
#
# Everything the run could write (ROS_HOME, RECORDINGS_PATH, ROS_LOG_DIR, the bags
# the sim produces) lives INSIDE the containers, so removing them is the whole
# cleanup. That is deliberate: it is why no ros_home or recordings bind exists in
# sim-up.sh.
#
# This script does NOT delete .bag files it finds on the host. The task brief says
# "every bag goes", but the owner's ros_home/ legitimately contains autoload.bag,
# autoload.geojson and checkpoint.bag - deleting those would be the exact defect
# §4.3 warns about. A harness that deletes files it did not create is not a
# harness. Instead it REPORTS any host bag it did not create, so a human decides.
set -o pipefail

DEV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=${WS:-"$(cd "$DEV_DIR/../../../.." && pwd)"}
NAME=${SIM_NAME:-omqa-dev}
BROKER=omqa-broker

docker rm -f "$NAME" "$BROKER" >/dev/null 2>&1 && echo "removed containers: $NAME $BROKER"
docker network rm omqa-net >/dev/null 2>&1 && echo "removed network: omqa-net"

echo "== what is left (all of these must be empty / unchanged)"
echo "-- containers:"
left=$(docker ps -a --format '{{.Names}}' | grep -E '^om' || true)
[ -z "$left" ] && echo "    none" || echo "$left" | sed 's/^/    /'
echo "-- networks:"
left=$(docker network ls --format '{{.Name}}' | grep -E '^omqa-net$' || true)
[ -z "$left" ] && echo "    none" || echo "$left" | sed 's/^/    /'
echo "-- host dirs the run must not have touched:"
for d in "$WS/striga-container/recordings" "$WS/striga-container/ros_home/log"; do
    [ -e "$d" ] && du -sh "$d" | sed 's/^/    /'
done
echo "-- bags under striga-container/ (the owner's autoload/checkpoint bags are expected here):"
find "$WS/striga-container" -name '*.bag' 2>/dev/null | sed 's/^/    /' || echo "    none"
