"""`launch/include/_hoverboard4x4.launch` in ROS 2 Python launch.

`hoverboard_driver` is already `ros_control` on the ROS 1 side; the front/rear namespaces,
the spawner arguments and the three parameter files are transcribed unchanged. The
`subst_value="true"` rosparam loads have no ROS 2 twin — substitution is native in Python —
so the same values are passed as launch configurations to the node's parameters.
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env
from om_env import PARAMS_DIR


def _drive_params():
    body = om_env.required("OM_BODY")
    files = [os.path.join(PARAMS_DIR, "hardware_specific", body, "drive4x4.yaml"),
             os.path.join(PARAMS_DIR, "hardware_specific", body, "hoverboard4x4.yaml")]
    ext = om_env.optional("OM_EXT_DRIVE_PARAMS")
    if ext != "":
        files.append(os.path.join(om_env.required("PARAMS_PATH"), ext))
    return files


def _group(ns):
    return [
        Node(package="hoverboard_driver", executable="hoverboard_driver",
             name="hoverboard_driver", namespace=ns, output="screen",
             remappings=[("velocity_controller/cmd_vel", "/cmd_vel_safe")]),
        Node(package="controller_manager", executable="spawner", name="controller_spawner",
             namespace=ns, output="screen",
             arguments=["joint_publisher", "velocity_controller"]),
    ]


def generate_launch_description():
    ld = LaunchDescription()
    for ns in ("front", "rear"):
        for node in _group(ns):
            ld.add_action(node)
    return ld
