"""`launch/sim_navigation.launch` — transcribed unchanged."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
from om_env import LAUNCH_DIR, PARAMS_DIR, RVIZ_DIR


def _include(name):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(LAUNCH_DIR, "include", name)))


def _include_package(package, name):
    """An include that lives in ANOTHER package's share directory.

    The ROS 1 form was `$(find <package>)/launch/<name>`; the ROS 2 equivalent of `$(find)` is
    the ament index lookup, not a path relative to this file.
    """
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory(package), "launch", name)))


def generate_launch_description():
    return LaunchDescription([
        # F4 (LAUNCH-PARITY): the XML's first include (`sim_navigation.launch:5`) is the
        # simulated board — `$(find mower_simulation)/launch/_mower_simulation.launch`. The
        # port dropped it; the name of this entry promised navigation on a simulated mower and
        # delivered navigation with nothing to navigate.
        _include_package("mower_simulation", "_mower_simulation.launch.py"),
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
