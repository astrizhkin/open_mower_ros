"""`launch/move_around.launch` — transcribed unchanged, including the commented-out
`_record` include (kept as a comment so the name surface does not move)."""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
from om_env import LAUNCH_DIR, PARAMS_DIR


def _include(name):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(LAUNCH_DIR, "include", name)))


def generate_launch_description():
    return LaunchDescription([
        _include("_comms.launch.py"),
        _include("_move_base.launch.py"),
        _include("_localization.launch.py"),
        # <include file=".../_record.launch"><arg name="prefix" value="move_around"/></include>
        Node(package="mower_map", executable="mower_map_service", name="map_service",
             output="screen", parameters=[{"map_filename": "map.geojson"}]),
        Node(package="twist_mux", executable="twist_mux", name="twist_mux", output="screen",
             remappings=[("cmd_vel_out", "/cmd_vel")],
             parameters=[os.path.join(PARAMS_DIR, "twist_mux_topics.yaml")]),
    ])
