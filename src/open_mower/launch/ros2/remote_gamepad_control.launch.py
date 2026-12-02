"""`launch/remote_gamepad_control.launch` — the `OM_GAMEPAD` guard, transcribed."""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env
from om_env import PARAMS_DIR


def generate_launch_description():
    ld = LaunchDescription()
    gamepad = om_env.required("OM_GAMEPAD")
    if gamepad == "xbox360":
        ld.add_action(Node(package="joy", executable="joy_node", name="remote_joy",
                           parameters=[{"autorepeat_rate": 10.0, "coalesce_interval": 0.06}]))
    else:
        ld.add_action(Node(package="joy", executable="joy_node", name="remote_joy",
                           remappings=[("joy", "/teleop_joy")],
                           parameters=[{"coalesce_interval": 0.06}]))
        params = [os.path.join(PARAMS_DIR, "gamepads", gamepad + ".yaml")]
        ext = om_env.optional("OM_EXT_GAMEPAD_PARAMS")
        if ext != "":
            params.append(os.path.join(om_env.required("PARAMS_PATH"),
                                       "%s_%s" % (gamepad, ext)))
        ld.add_action(Node(package="joy_teleop", executable="joy_teleop.py",
                           name="joy_teleop", remappings=[("joy", "/teleop_joy")],
                           parameters=params))
    om_env.dump_audit()
    return ld
