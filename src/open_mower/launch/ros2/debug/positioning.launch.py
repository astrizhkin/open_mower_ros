"""`launch/debug/positioning.launch` — transcribed."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os
from om_env import LAUNCH_DIR


def generate_launch_description():
    C = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("bagfile"),
        DeclareLaunchArgument("s", default_value="0"),
        DeclareLaunchArgument("r", default_value="1"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(LAUNCH_DIR, "include", "_localization.launch.py"))),
        Node(package="rosbag2_cli", executable="rosbag2", name="player", output="log",
             arguments=["play", "--use-sim-time", C("bagfile"), "-s", C("s"), "-r", C("r"),
                        "--remap",
                        "/xbot_positioning/odom_3d_out:=/bag/xbot_positioning/odom_3d_out",
                        "/xbot_positioning/odom_2d_out:=/bag/xbot_positioning/odom_2d_out",
                        "/xbot_positioning/xb_pose:=/bag/xbot_positioning/xb_pose",
                        "/xbot_positioning/debug_expected_motion_vector:="
                        "/bag/xbot_positioning/debug_expected_motion_vector",
                        "/xbot_positioning/kalman_state:=/bag/xbot_positioning/kalman_state"]),
    ])
