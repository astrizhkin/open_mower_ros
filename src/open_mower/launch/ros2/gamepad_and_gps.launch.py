"""`launch/gamepad_and_gps.launch` — transcribed unchanged."""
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


def _include(name, args=None):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(LAUNCH_DIR, "include", name)), launch_arguments=args or {})


def generate_launch_description():
    return LaunchDescription([
        _include("_comms.launch.py"),
        _include("_localization.launch.py"),
        _include("_record.launch.py", {"prefix": "gamepad_gps"}),
        Node(package="joy", executable="joy_node", name="joy",
             parameters=[{"autorepeat_rate": 10.0, "coalesce_interval": 0.06}]),
        Node(package="teleop_twist_joy", executable="teleop_node", name="joy_teleop",
             parameters=[{"scale_linear": 0.5, "scale_angular": 1.5,
                          "scale_linear_turbo": 1.0, "scale_angular_turbo": 3.0,
                          "enable_turbo_button": 4}]),
    ])
