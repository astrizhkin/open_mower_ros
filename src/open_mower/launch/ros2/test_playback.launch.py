"""`launch/test_playback.launch` in ROS 2 Python launch.

Two things this file had wrong, both in the replay leg (LAUNCH-PARITY F6/F10):

* the player was a launch `Node` in package `rosbag2_cli`, executable `rosbag2` — **there is no
  `rosbag2_cli` package in the pinned dev image** (measured: `ros2 pkg prefix rosbag2_cli` →
  not found), and the flags it passed (`--use-sim-time`, `-s`) are not play flags in Jazzy
  either (`--use-sim-time` → `unrecognized arguments`; `-s` is the deprecated `--storage`).
  It is now an `ExecuteProcess` of the `ros2 bag` CLI, the form `include/_record.launch.py`
  already uses, with the flags the pin's own `ros2 bag play --help` documents (raw/02):
  `--clock` for the ROS 1 `--clock`, `--start-offset` for `-s`, `--rate` for `-r`, `-i` for the
  bag. The per-topic remaps the ROS 1 file passes positionally (`/tf:=/tf_null …`) carry
  verbatim under `--remap`, which is what the Jazzy CLI needs — the pairs are not re-invented.
* `rqt_reconfigure` was started unconditionally while its launch argument, which the XML
  guards with `if="$(arg rqt_reconfigure)"` (test_playback.launch:38), stayed declared and
  dead — and the entry carried an invented `{"_node_name": …}` parameter that exists in no
  ROS 2 API. Restored as a condition on that argument; the invented parameter is gone. The
  default and the accepted spellings match the XML's: measured in the pin (raw/04),
  `IfCondition` accepts `true/True/1` and `false/False/0`, which is exactly roslaunch's
  `convert_value` set.

`use_sim_time` is deliberately NOT set here: this XML is not one of the four that set it
globally (F5 lists `debug/mbf`, `debug/positioning`, `debug/slip`, `uss_slowdown_sim`), and
the old docstring's promise of "`use_sim_time` on the graph" described a line that was never
written. The docstring now says what the file does.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
from om_env import RVIZ_DIR


def generate_launch_description():
    C = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("bagfile"),
        DeclareLaunchArgument("s", default_value="0"),
        DeclareLaunchArgument("r", default_value="1"),
        DeclareLaunchArgument("rqt_reconfigure", default_value="False"),
        ExecuteProcess(
            name="player", output="log",
            cmd=["ros2", "bag", "play", "--clock", "-i", C("bagfile"),
                 "--start-offset", C("s"), "--rate", C("r"),
                 "--remap", "/tf:=/tf_null",
                 "/xbot_positioning/odom_3d_out:=/null/xbot_positioning/odom_3d_out",
                 "/xbot_positioning/odom_2d_out:=/null/xbot_positioning/odom_2d_out"]),
        Node(package="rviz2", executable="rviz2", name="rviz",
             arguments=["-d", os.path.join(RVIZ_DIR, "playback.rviz")]),
        Node(package="mower_utils", executable="xbot_pose_converter", name="converter1",
             parameters=[{"topic": "/xbot_driver_gps/xb_pose", "frame": "map"}]),
        Node(package="mower_utils", executable="xbot_pose_converter", name="converter2",
             parameters=[{"topic": "/xbot_positioning/xb_pose", "frame": "map"}]),
        Node(package="xbot_monitoring", executable="xbot_monitoring", name="xbot_monitoring",
             output="screen"),
        Node(package="mower_map", executable="mower_map_service", name="map_service",
             output="screen", parameters=[{"map_filename": "map.geojson"}]),
        Node(package="mower_logic", executable="monitoring", name="monitoring",
             output="screen"),
        Node(
            package="xbot_positioning", executable="xbot_positioning",
            name="xbot_positioning_playback", output="screen",
            remappings=[("imu_in", "/imu/data_raw"), ("twist_in", "/mower/measured_vel"),
                        ("xb_pose_in", "xbot_driver_gps/xb_pose"),
                        ("xb_pose_out", "playback_pose")],
            parameters=[{"max_gps_accuracy": 0.2, "skip_gyro_calibration": True,
                         "gyro_offset": 0.01}],
        ),
        # test_playback.launch:38 `if="$(arg rqt_reconfigure)"`.
        Node(package="rqt_reconfigure", executable="rqt_reconfigure",
             name="rqt_reconfigure",
             condition=IfCondition(C("rqt_reconfigure"))),
    ])
