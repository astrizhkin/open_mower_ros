"""`launch/remote_rviz.launch` — transcribed. `rqt_reconfigure` is the dynamic_reconfigure
GUI; it has no ROS 2 twin in this tree (plan §4b), so the entry is kept as the graph names
it and the port of that tool is a separate decision, not something this file invents."""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
from om_env import RVIZ_DIR


def generate_launch_description():
    return LaunchDescription([
        Node(package="rviz2", executable="rviz2", name="rviz",
             arguments=["-d", os.path.join(RVIZ_DIR, "record_map.rviz")]),
        Node(package="rqt_reconfigure", executable="rqt_reconfigure", name="rqt_reconfigure"),
    ])
