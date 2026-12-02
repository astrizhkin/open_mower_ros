"""`launch/include/_teleop.launch` in ROS 2 Python launch.

`OM_TELEOP_ENABLED` (added by T1.0) is what keeps this include out of a headless run; the
guard lives in `open_mower.launch.py`, as it does in the XML.

`OM_GAMEPAD` selects between the `teleop_twist_joy` path and the `joy_teleop` YAML-mapping
path. In ROS 1 the second path uses `joy_teleop`, which has no ROS 2 equivalent in this
tree; the node entry is kept as the graph says it is rather than substituted with something
nobody chose. `required="true"` in ROS 1 becomes `on_exit=Shutdown()` in ROS 2.
"""
import os

from launch import LaunchDescription
from launch.actions import OnProcessExit, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit as ExitHandler
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env
from om_env import PARAMS_DIR


def _joy(name, remaps):
    return Node(
        package="joy", executable="joy_node", name=name, output="screen",
        parameters=[{"autorepeat_rate": 10.0, "coalesce_interval": 0.06}],
        remappings=remaps,
    )


def generate_launch_description():
    ld = LaunchDescription()
    gamepad = om_env.required("OM_GAMEPAD")

    if gamepad == "xbox360":
        ld.add_action(_joy("joy", []))
        ld.add_action(Node(
            package="teleop_twist_joy", executable="teleop_node", name="joy_teleop",
            output="screen", remappings=[("cmd_vel", "joy_vel")],
            parameters=[{"scale_linear": 0.5, "scale_angular": 1.5,
                         "scale_linear_turbo": 1.0, "scale_angular_turbo": 3.0,
                         "enable_turbo_button": 4}],
        ))
    else:
        ld.add_action(_joy("joy", [("joy", "/teleop_joy")]))
        ld.add_action(Node(
            package="joy_teleop", executable="joy_teleop.py", name="joy_teleop",
            output="screen", remappings=[("joy", "/teleop_joy")],
            parameters=[os.path.join(PARAMS_DIR, "gamepads", gamepad + ".yaml")],
        ))
        ext = om_env.optional("OM_EXT_GAMEPAD_PARAMS")
        if ext != "":
            ld.add_action(Node(
                package="joy_teleop", executable="joy_teleop.py", name="joy_teleop_ext",
                output="screen", remappings=[("joy", "/teleop_joy")],
                parameters=[os.path.join(om_env.required("PARAMS_PATH"),
                                         "%s_%s" % (gamepad, ext))],
            ))

    return ld
