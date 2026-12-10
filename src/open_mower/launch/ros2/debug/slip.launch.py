"""`launch/debug/slip.launch.py` — `launch/debug/slip.launch` in ROS 2 Python launch.

The replay leg is where the port has to stop translating words and start translating
arguments (LAUNCH-PARITY F5/F6). ROS 1: `rosbag play --clock -s <start> -r <rate>`.
Jazzy `ros2 bag play`, measured against the pinned dev image's own help (raw/02):

| ROS 1 token            | Jazzy `ros2 bag play`         | note |
|------------------------|-------------------------------|------|
| `--clock`              | `--clock`                     | publishes `/clock` (the clock group is `--clock` / `--clock-topics` / `--clock-topics-all`). |
| `-s <start>`           | `--start-offset <start>`      | `-s` on play is the DEPRECATED `--storage` (choices sqlite3/mcap) — so the previous draft's `-s 0` asked for a storage plugin named 0. |
| `-r <rate>`            | `--rate <rate>`               | unchanged. |
| bag (positional)       | `-i <bagfile>`                | positional `bag_path` also works; `-i` is explicit and survives a leading `-`. |
| `--use-sim-time`       | *(does not exist on play)*    | measured: the pin answers `ros2: error: unrecognized arguments: --use-sim-time` (raw/06). The draft's flag was not a flag. |

`use_sim_time` is the OTHER half of `--clock` and it belongs to the nodes, not the player
(F5): the XML set it at global scope (`debug/slip.launch:6`) and in ROS 1 the parameter
server made that global. There is no global parameter in ROS 2, so it is set on every node
this graph starts — here that is `antislip`, the only node the file declares. Without it the
nodes run on wall time while the bag's stamps are from the recording date, exactly the failure
`uss_slowdown_sim.launch:64-70` spells out for the sibling graph.

The player is an `ExecuteProcess` of the `ros2 bag` CLI, not a `Node`: there is no
`rosbag2_cli` package in the pin (measured: `ros2 pkg prefix rosbag2_cli` → not found), and
`include/_record.launch.py`'s docstring already records that a made-up executable name failed
once on this branch.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    C = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("bagfile"),
        DeclareLaunchArgument("s", default_value="0"),
        DeclareLaunchArgument("r", default_value="1"),
        Node(package="mower_comms", executable="antislip", name="antislip", output="screen",
             remappings=[("imu_in", "/imu/data_raw"), ("twist_in", "/mower/measured_vel"),
                         ("odom3d_in", "/xbot_positioning/odom_3d_out")],
             # ROS 1 global <param name="use_sim_time" value="true"/> (debug/slip.launch:6).
             parameters=[{"use_sim_time": True}]),
        ExecuteProcess(
            name="player", output="log",
            cmd=["ros2", "bag", "play", "--clock",
                 "--start-offset", C("s"), "--rate", C("r"), "-i", C("bagfile")]),
    ])
