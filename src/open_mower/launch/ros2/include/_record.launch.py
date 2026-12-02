"""`launch/include/_record.launch` in ROS 2 Python launch.

`rosbag record` is `ros2 bag record` in ROS 2. The topic-exclusion regex is carried verbatim
because it is the thing that keeps the heavy heatmap point clouds out of the bag; the flag
spelling is the mechanism change. `RECORDINGS_PATH` stays a hard-required environment name.

An earlier draft named `rosbag2_transport/rosbag2_recorder` as a node executable; that name
does not exist in the Jazzy base image and the launch said so. `ros2 bag record` is the CLI
that does exist, so the recorder is an ExecuteProcess, and whether rosbag2 is installed in a
given image is an image question, not something this file should paper over.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env

EXCLUDE = r"^(?!/heatmap/|/rosout_agg$|/move_base_flex/global_costmap/costmap_updates$|/move_base_flex/GlobalPlanner/potential$).*"


def generate_launch_description():
    prefix = LaunchConfiguration("prefix")
    out = om_env.required("RECORDINGS_PATH")
    ld = LaunchDescription([DeclareLaunchArgument("prefix", default_value="record")])

    if om_env.flag("OM_ENABLE_RECORDING"):
        ld.add_action(ExecuteProcess(
            cmd=["ros2", "bag", "record", "--regex", "-e", EXCLUDE,
                     "--max-bag-size", "3600", "--max-bag-files", "6",
                     "-o", [out, "/", prefix]],
            name="rosbag_record_diag", output="screen"))
    if om_env.flag("OM_ENABLE_RECORDING_ALL"):
        ld.add_action(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-a",
                     "--max-bag-size", "3600", "--max-bag-files", "6",
                     "-o", [out, "/all_", prefix]],
            name="rosbag_record_diag_alle", output="screen"))
    return ld
