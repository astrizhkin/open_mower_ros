"""`launch/gamepad_remote_control.launch` — transcribed unchanged."""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
from om_env import LAUNCH_DIR


def _include(name):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(LAUNCH_DIR, "include", name)))


def generate_launch_description():
    return LaunchDescription([
        _include("_comms.launch.py"),
        _include("_localization.launch.py"),
        _include("_teleop.launch.py"),
        Node(package="mower_map", executable="mower_map_service", name="map_service",
             output="screen", parameters=[{"map_filename": "map.geojson"}]),
    ])
