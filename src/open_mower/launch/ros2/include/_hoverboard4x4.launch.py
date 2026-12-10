"""`launch/include/_hoverboard4x4.launch` in ROS 2 Python launch.

`hoverboard_driver` is already `ros_control` on the ROS 1 side; the front/rear namespaces,
the spawner arguments and the three parameter files are transcribed unchanged.

Mechanism change, not a translation: the ROS 1 file loads those three YAMLs at the TOP level
(outside any `<group ns>`), i.e. into the global parameter namespace, and the controllers find
them by walking up the namespace tree. ROS 2 has no global parameter server, so the same files
are handed to each node. Same values, different route.

Correction kept visible: an earlier version of this file built the parameter list in
`_drive_params()` and never passed it, while this docstring claimed the values were passed. The
code and the docstring were wrong in opposite directions — the docstring described the intent
and the code described nothing. Both are fixed here together.

Consequence, named rather than papered over: those two YAMLs are still ROS 1-shaped (no
`ros__parameters` wrapper). When `hoverboard_driver` is ported, rclcpp will refuse them at
startup — the same parser error the sim comms node hit. They are NOT converted here, because a
parameter file is only proven by the node that reads it and that node is not built on this
branch.

Not fixed here, cross-referenced instead (LAUNCH-PARITY F2, and it is not a launch-side fix): the
XML loads these files with `command="load" subst_value="true"` (`_hoverboard4x4.launch:2-3`), and
`params/hardware_specific/STRIGA/drive4x4.yaml` contains `wheel_separation : $(env
OM_WHEEL_SEPARATION_M)` / `wheel_radius : $(env OM_WHEEL_RADIUS_M)` — roslaunch substituted those
inside the parameter file. ROS 2 launch does not substitute inside a `--params-file` argument, so
the substitution has no counterpart here and the literals arrive as text. That half belongs with
the parameter-file work (the same pile that owns the wrapper question), not with this file; the
entry is inert today because `odrive_ros_control`/`hoverboard_driver` are not built on this branch.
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


def _group(ns, params):
    return [
        Node(package="hoverboard_driver", executable="hoverboard_driver",
             name="hoverboard_driver", namespace=ns, output="screen",
             parameters=params,
             remappings=[("velocity_controller/cmd_vel", "/cmd_vel_safe")]),
        Node(package="controller_manager", executable="spawner", name="controller_spawner",
             namespace=ns, output="screen",
             arguments=["joint_publisher", "velocity_controller"]),
    ]


def generate_launch_description():
    ld = LaunchDescription()
    # Built once, passed to both groups. This call is the fix: the function used to be
    # defined and never invoked, so the driver started with no parameters at all and the
    # launch still exited 0.
    params = _drive_params()
    for ns in ("front", "rear"):
        for node in _group(ns, params):
            ld.add_action(node)
    return ld
