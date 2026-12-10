"""`launch/debug/mbf.launch` — transcribed."""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env
from om_env import LAUNCH_DIR


def generate_launch_description():
    # A switch read as text, as roslaunch's if=/unless= tested it — see the table in om_env.py.
    relative = om_env.truthy(om_env.required("OM_USE_RELATIVE_POSITION"))
    params = [{"use_sim_time": True,
               "mode": "relative" if relative else "absolute",
               "map_filename": "my-apr2025-edit1.geojson"}]
    if not relative:
        # Same consumer and same declared types as the product entry: the map service reads these
        # three through `readParamNumber`, so a text value warns and defaults, and the node then
        # refuses to start in absolute mode. Converted with the tree's typed readers here too —
        # leaving this entry as text would be the same defect on the second path into the node.
        params[0]["datum_lat"] = om_env.floating("datum_lat", om_env.required("OM_DATUM_LAT"))
        params[0]["datum_long"] = om_env.floating("datum_long", om_env.required("OM_DATUM_LONG"))
        params[0]["datum_height"] = om_env.floating("datum_height", om_env.required("OM_DATUM_HEIGHT"))
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(LAUNCH_DIR, "include", "_move_base.launch.py")),
            # `use_sim_time` (LAUNCH-PARITY F5): debug/mbf.launch:2 sets it at global scope, and
            # in ROS 1 the parameter server pushed that into the included navigation nodes too.
            # ROS 2 has no global parameter, so it crosses the include as an argument the include
            # declares (default `false`, which is what the product graph gets).
            launch_arguments=(("use_sim_time", "true"),)),
        Node(package="mower_map", executable="mower_map_service", name="map_service",
             output="screen", parameters=params),
    ])
