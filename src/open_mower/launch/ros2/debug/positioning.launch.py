"""`launch/debug/positioning.launch` in ROS 2 Python launch.

The replay leg translates arguments, not words (LAUNCH-PARITY F5/F6). ROS 1
`debug/positioning.launch:12` ran `rosbag play --clock $(arg bagfile) -s$(arg s) -r$(arg r)
<five positional remaps>`; every one of those tokens was checked against the pinned dev
image's own `ros2 bag play --help` (raw/02), not against upstream prose:

| ROS 1 token              | Jazzy `ros2 bag play`      | note |
|--------------------------|----------------------------|------|
| `--clock`                | `--clock`                  | publishes `/clock`. |
| `-s$(arg s)`             | `--start-offset <s>`       | `-s` on play is the DEPRECATED `--storage` (sqlite3/mcap) — `-s 0` asks for a storage plugin named 0. |
| `-r$(arg r)`             | `--rate <r>`               | unchanged. |
| bag (positional)         | `-i <bagfile>`             | explicit input; the positional form also exists. |
| positional `a:=b` remaps | `--remap a:=b …`           | the ROS 2 CLI needs the flag; the pairs themselves carry verbatim. |
| `--use-sim-time`         | *(not a play flag)*        | the draft passed it; the pin answers `unrecognized arguments: --use-sim-time` (raw/06). |

The player is an `ExecuteProcess` of the `ros2 bag` CLI, not a launch `Node` in package
`rosbag2_cli` with executable `rosbag2`: there is no `rosbag2_cli` package in the pin (measured, `ros2 pkg
prefix rosbag2_cli` → not found), and `include/_record.launch.py` already records that an
invented executable name failed once on this branch.

`use_sim_time` (F5): the XML set it at global scope (`debug/positioning.launch:6`), which in
ROS 1 the parameter server pushed to every node in the graph — including the nodes of the
`_localization` include. ROS 2 has no global parameter, so the value is handed to the include
as a launch argument and set on each node there. The include defaults it to `false`, so the
product graph, which never set it in the XML, is unaffected.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

import os

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
from om_env import LAUNCH_DIR


def generate_launch_description():
    C = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("bagfile"),
        DeclareLaunchArgument("s", default_value="0"),
        DeclareLaunchArgument("r", default_value="1"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(LAUNCH_DIR, "include", "_localization.launch.py")),
            launch_arguments=(("use_sim_time", "true"),)),
        ExecuteProcess(
            name="player", output="log",
            cmd=["ros2", "bag", "play", "--clock",
                 "--start-offset", C("s"), "--rate", C("r"), "-i", C("bagfile"),
                 "--remap",
                 "/xbot_positioning/odom_3d_out:=/bag/xbot_positioning/odom_3d_out",
                 "/xbot_positioning/odom_2d_out:=/bag/xbot_positioning/odom_2d_out",
                 "/xbot_positioning/xb_pose:=/bag/xbot_positioning/xb_pose",
                 "/xbot_positioning/debug_expected_motion_vector:="
                 "/bag/xbot_positioning/debug_expected_motion_vector",
                 "/xbot_positioning/kalman_state:=/bag/xbot_positioning/kalman_state"]),
    ])
