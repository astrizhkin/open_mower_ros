#!/usr/bin/env bash
# sim-down.sh - rule 15 as a command: remove what this harness started, and PROVE
# nothing of ours was left behind.
#
#   bash tools/sim-down.sh
#
# Exit codes:
#   0  nothing harness-owned remains, and the host directories it must not touch are
#      reported unchanged
#   1  a harness object ($PREFIX-*) is still present - rule 15 is not satisfied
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
#
# The leftovers check is scoped to this harness's own prefix. It used to grep '^om',
# which on this host matches the long-standing `omdebug` container that belongs to
# nobody here - a permanently violated "must be empty" line trains a reader to
# ignore the line.
set -o pipefail

DEV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=${WS:-"$(cd "$DEV_DIR/../../.." && pwd)"}   # tools -> open_mower_ros -> src -> workspace
PREFIX=${OMQA_PREFIX:-omqa}
NAME=${SIM_NAME:-$PREFIX-dev}
BROKER=${PREFIX}-broker
PROBE=${PREFIX}-probe
NET=${PREFIX}-net

# Removal and the leftovers check are scoped by LABEL, not by name: SIM_NAME (and
# OMQA_PREFIX) can be overridden, and a run whose container was renamed would otherwise
# be neither removed nor reported as ours - the rule 15 gate would silently not cover it
# (T1.3 review finding 15). sim-up.sh stamps --label omqa.prefix=$PREFIX on everything
# it starts; the probe gets it from smoke.sh.
docker ps -aq --filter "label=omqa.prefix=$PREFIX" 2>/dev/null | xargs -r docker rm -f >/dev/null 2>&1
docker rm -f "$NAME" "$BROKER" "$PROBE" >/dev/null 2>&1
echo "removed: containers labelled omqa.prefix=$PREFIX (plus $NAME $BROKER $PROBE by name)"
docker network rm "$NET" >/dev/null 2>&1 && echo "removed network: $NET"

FAIL=0
echo "== what is left"
echo "-- harness-owned containers (must be none):"
left=$(docker ps -a --filter "label=omqa.prefix=$PREFIX" --format '{{.Names}}' || true)
# Names are reported too, in case something was started without the label.
left_names=$(docker ps -a --format '{{.Names}}\t{{.Label "omqa.prefix"}}' | grep -E "^${PREFIX}-" || true)
left=$(printf '%s\n%s' "$left" "$left_names" | grep -v '^$' | sort -u)
if [ -z "$left" ]; then
    echo "    none"
else
    echo "$left" | sed 's/^/    /'
    FAIL=1
fi
echo "-- other containers on this host (not ours, not touched):"
docker ps -a --format '{{.Names}}' | grep -vE "^${PREFIX}-" | grep -vxF "$(docker ps -a --filter "label=omqa.prefix=$PREFIX" --format '{{.Names}}')" | sed 's/^/    /' || echo "    none"
echo "-- harness-owned networks (must be none):"
left=$(docker network ls --format '{{.Name}}' | grep -E "^${NET}$" || true)
if [ -z "$left" ]; then
    echo "    none"
else
    echo "$left" | sed 's/^/    /'
    FAIL=1
fi
echo "-- host dirs the run must not have touched:"
for d in "$WS/striga-container/recordings" "$WS/striga-container/ros_home/log"; do
    [ -e "$d" ] && du -sh "$d" | sed 's/^/    /'
done
echo "-- .bag files anywhere under the workspace (the owner's autoload/checkpoint bags"
echo "   under striga-container/ros_home/ are expected; anything else is for a human"
echo "   to decide about, not for this script to delete):"
bags=$(find "$WS" -name '*.bag' -not -path '*/.git/*' 2>/dev/null)
[ -z "$bags" ] && echo "    none" || echo "$bags" | sed 's/^/    /'

if [ "$FAIL" -ne 0 ]; then
    echo "SIM-DOWN NOT CLEAN: harness objects remain (above). Rule 15 is not satisfied."
    exit 1
fi
echo "clean: nothing harness-owned remains."
