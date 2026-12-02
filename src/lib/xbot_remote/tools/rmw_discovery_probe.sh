#!/usr/bin/env bash
# Control experiment: does ROS 2 discovery work at all in this container, with no
# xbot_remote involved? If `ros2 topic pub` and `ros2 topic echo` cannot see each
# other, the graph is broken and no measurement made here means anything.
#
#   docker exec omdev2 bash /opt/open_mower_ros/src/lib/xbot_remote/tools/rmw_discovery_probe.sh
#
# Run it per RMW:  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ...  and cyclone.
set -o pipefail
source /opt/ros/${DISTRO:-jazzy}/setup.bash
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
echo "RMW=$RMW_IMPLEMENTATION  ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY  arch=$(uname -m)"

timeout 25 ros2 topic echo --no-daemon /probe_probe geometry_msgs/msg/Twist > /tmp/probe_echo.txt 2>&1 &
sleep 3
timeout 12 ros2 topic pub --no-daemon --once /probe_probe geometry_msgs/msg/Twist \
    "{linear: {x: 0.5}}" > /tmp/probe_pub.txt 2>&1
sleep 2
echo "--- echo output:"; cat /tmp/probe_echo.txt | head -8
echo "--- pub output:";   cat /tmp/probe_pub.txt | head -4
if grep -q "linear" /tmp/probe_echo.txt; then
    echo "RESULT: discovery OK for $RMW_IMPLEMENTATION"
else
    echo "RESULT: discovery FAILED for $RMW_IMPLEMENTATION - the listener saw nothing"
fi
