#!/usr/bin/env bash
# task-37 / M4.1 — run the FTC controller plugin inside nav2's released controller_server.
#
# WHAT IT PROVES, per scenario, and what it does NOT:
#   follow        the plugin is selected by the yaml, drives a costmap, and the tracked error curve is
#                 reported against FTC's own thresholds.
#   obstacle      the harness REFUSES: a wall on the path must make the controller refuse, and the
#                 harness FAILS if the robot drove through it.
#   deviation     the harness REFUSES: shoving the plant past max_follow_distance must trip FTC's own
#                 deviation stop.
#   stock_checker nav2's stock pose checker ends the same goal while FTC is still rotating — the
#                 custom goal checker is load-bearing.
#   short_path    reports what a 2-pose path does. Asserts nothing (see the task report).
#
# NOT PROVEN HERE: a mowing pass. mower_logic and the coverage planner are not ported on this branch, so
# there is no behaviour tree and no ExePath client. This is the controller half.
#
# Usage (inside the ROS 2 dev container, workspace already built):
#   src/lib/ftc_local_planner/test/run_harness.sh <scenario>
# No `set -u`: sourcing /opt/ros/jazzy/setup.bash reads AMENT_TRACE_SETUP_FILES before it is set,
# and the ROS setup files are not ours to fix.
set -o pipefail

SCENARIO="${1:?scenario: follow|obstacle|deviation|stock_checker|short_path}"
WS="${WS:-/ws}"
INSTALL="${INSTALL:-/tmp/wsinstall}"
PKG_SHARE="$WS/src/lib/ftc_local_planner/test/config"

source /opt/ros/jazzy/setup.bash
source "$INSTALL/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-37}"
export ROS_LOG_DIR=/tmp/roslog

# FTC's thresholds as set in the yaml, passed to the harness so the report names the numbers it judged.
FTC_ARGS=(
  -p ftc_max_follow_distance:=1.0
  -p ftc_max_goal_distance_error:=1.0
  -p ftc_max_goal_angle_error:=10.0
  -p ftc_goal_timeout:=5.0
)

EXTRA=()
GOAL_CHECKER="ftc_goal_checker"
case "$SCENARIO" in
  stock_checker) GOAL_CHECKER="stock_checker"; EXTRA+=(-p start_at_goal:=true) ;;
  deviation)     EXTRA+=(-p shove_y:=1.5 -p shove_at:=3.0) ;;
  obstacle)      EXTRA+=(-p obstacle_x:=2.0) ;;
esac

pkill -x controller_server >/dev/null 2>&1
sleep 1

# The binaries are invoked directly, not through `ros2 run`: the ros2 CLI is a Python wrapper and its
# block-buffered stdout hides the report until the process exits, which makes a hung run indistinguishable
# from a slow one.
/opt/ros/jazzy/lib/nav2_controller/controller_server --ros-args \
  --params-file "$PKG_SHARE/ftc_controller_server.yaml" > "/tmp/cs_${SCENARIO}.log" 2>&1 &
CS_PID=$!

# Give the costmap one update before the goal exists.
sleep 6

stdbuf -oL -eL "$INSTALL/lib/ftc_local_planner/ftc_controller_harness" --ros-args \
  -p "scenario:=$SCENARIO" \
  -p "goal_checker_id:=$GOAL_CHECKER" \
  -p max_time:=90.0 \
  "${FTC_ARGS[@]}" "${EXTRA[@]}" 2>&1 | tee "/tmp/harness_${SCENARIO}.log"
RC=${PIPESTATUS[0]}

echo "-- controller_server log: /tmp/cs_${SCENARIO}.log"
grep -E "Using this controller|goal checkers available|Controller frequency|Reached the goal|FollowPath" \
  "/tmp/cs_${SCENARIO}.log" | head -8

kill "$CS_PID" >/dev/null 2>&1
wait "$CS_PID" 2>/dev/null
exit $RC
