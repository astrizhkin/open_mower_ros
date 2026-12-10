"""`launch/include/_teleop.launch` in ROS 2 Python launch.

`OM_TELEOP_ENABLED` (added by T1.0) is what keeps this include out of a headless run; the
guard lives in `open_mower.launch.py`, as it does in the XML.

`OM_GAMEPAD` selects between the `teleop_twist_joy` path and the `joy_teleop` YAML-mapping
path. `required="true"` in ROS 1 becomes `on_exit=Shutdown()` in ROS 2.

**F8 — the second node is gone.** The ROS 1 non-xbox360 group has ONE `joy_teleop` node
(`_teleop.launch:29-31`) and loads TWO parameter files next to it: the gamepad YAML (`:26`)
and, guarded by `if="$(eval optenv('OM_EXT_GAMEPAD_PARAMS') != '')"`, the deployment overlay
(`:27`). The port turned the second file into a second node, `joy_teleop_ext` — a node the XML
never started, with its own `remappings` and no `on_exit`, so an overlay intended to *add
mappings to the teleop node* instead started a second teleop node on the same `/teleop_joy`
input. One node, both files, is what the XML does and what the sibling
`remote_gamepad_control.launch.py` already did correctly (the audit's row #16 says so).

Executable name, measured rather than copied: the XML's `type="joy_teleop.py"` is the ROS 1
script name. In the pinned Jazzy image `ros2 pkg executables joy_teleop` prints
`incrementer_server` and **`joy_teleop`** — there is no `joy_teleop.py` executable — so the
entry names the one that exists. That is a mechanism change (the script-vs-entry-point form),
not a redesign.

What is still true and still not fixed here: the gamepad YAMLs (`params/gamepads/*.yaml`) have
no `ros__parameters` wrapper and their root key is `teleop`, so as `--params-file` arguments
rclcpp refuses them before anything else is asked. That is LAUNCH-PARITY F13, and
`launch/README.md` is where the wrapped-vs-raw truth is kept; making those files wrapped is
parameter-side work, not a launch edit.
"""
import os

from launch import LaunchDescription
# `OnProcessExit` is not in launch.actions in Jazzy and neither handler was ever
# used; importing a name that does not exist made this file unimportable, which means
# `ros2 launch` of any graph with teleop enabled failed before starting a node. Only
# Shutdown is needed, for the required="true" semantics below.
from launch.actions import Shutdown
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
        # ROS 1 marks this node required="true": if the gamepad node dies, the graph comes
        # down. That is what on_exit=Shutdown() is for. The docstring already said this was
        # the port's plan; the code had imported the pieces and never used them.
        on_exit=Shutdown(),
    )


def generate_launch_description():
    ld = LaunchDescription()
    gamepad = om_env.required("OM_GAMEPAD")

    if gamepad == "xbox360":
        ld.add_action(_joy("joy", []))
        ld.add_action(Node(
            package="teleop_twist_joy", executable="teleop_node", name="joy_teleop",
            output="screen", remappings=[("cmd_vel", "joy_vel")], on_exit=Shutdown(),
            parameters=[{"scale_linear": 0.5, "scale_angular": 1.5,
                         "scale_linear_turbo": 1.0, "scale_angular_turbo": 3.0,
                         "enable_turbo_button": 4}],
        ))
    else:
        ld.add_action(_joy("joy", [("joy", "/teleop_joy")]))
        # One node (the XML's :29), two parameter files (the XML's :26 and the guarded :27),
        # in the XML's order: base gamepad YAML first, deployment overlay second, so an
        # overlay overrules the base file the way a second `rosparam load` did in ROS 1.
        params = [os.path.join(PARAMS_DIR, "gamepads", gamepad + ".yaml")]
        ext = om_env.optional("OM_EXT_GAMEPAD_PARAMS")
        if ext != "":
            params.append(os.path.join(om_env.required("PARAMS_PATH"),
                                       "%s_%s" % (gamepad, ext)))
        ld.add_action(Node(
            package="joy_teleop", executable="joy_teleop", name="joy_teleop",
            output="screen", remappings=[("joy", "/teleop_joy")], on_exit=Shutdown(),
            parameters=params,
        ))

    return ld
