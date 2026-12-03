"""`launch/sim_navigation.launch` — transcribed unchanged."""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from om_env import LAUNCH_DIR, PARAMS_DIR, RVIZ_DIR


def _include(name):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(LAUNCH_DIR, "include", name)))


def generate_launch_description():
    return LaunchDescription([
        _include("_move_base.launch.py"),
        _include("_teleop.launch.py"),
        Node(package="rviz2", executable="rviz2", name="rviz",
             arguments=["-d", os.path.join(RVIZ_DIR, "sim_navigation_test.rviz")]),
        Node(package="mower_map", executable="mower_map_service", name="mower_map",
             parameters=[{"map_filename": "map.geojson"}]),
        Node(package="twist_mux", executable="twist_mux", name="twist_mux", output="screen",
             remappings=[("cmd_vel_out", "/cmd_vel")],
             parameters=[os.path.join(PARAMS_DIR, "twist_mux_topics.yaml")]),
    ])
