"""`launch/remote_gamepad_control.launch` — the `OM_GAMEPAD` guard, transcribed.

**F7 — the extra node is gone.** The XML has exactly two nodes in this file, both named
`remote_joy`, one per `OM_GAMEPAD` guard (`remote_gamepad_control.launch:3`, `:11`), and two
`rosparam` loads (`:16`, `:17`). The port added a third entry, `Node(package="joy_teleop",
…)` — a node this file never started in ROS 1 either. It is removed, and what the two loads
meant is written down instead of quietly re-decided:

* In ROS 1 a top-level `rosparam file=… command="load"` writes into the **global parameter
  server**, so those two gamepad YAMLs were readable by a `joy_teleop` node started by a
  *different* launch run against the same master (the teleop graph). That is an oddity of the
  ROS 1 file, and the XML is the evidence that it was an oddity — the audit's row #16 calls the
  python's invented node a silent re-decision of exactly that.
* ROS 2 has no global parameter server: a parameter file reaches a node only through that
  node's `parameters`. So the load has no translation here, and the graph that actually starts
  a `joy_teleop` node — `include/_teleop.launch.py` — is where the YAMLs belong. That is what
  the F8 fix does: one `joy_teleop` node carrying the base gamepad YAML and, when
  `OM_EXT_GAMEPAD_PARAMS` is set, the deployment overlay.

If the remote-control use case really needs a teleop node on this side of the wire, that is a
behaviour decision for the architect (it would be a node the XML never had, in a graph the XML
never started), not something a parity fix adds.
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env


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
        # <rosparam file="$(find open_mower)/params/gamepads/$(env OM_GAMEPAD).yaml"
        #         command="load"/>
        # <rosparam if="$(eval optenv('OM_EXT_GAMEPAD_PARAMS') != '')"
        #           file="$(env PARAMS_PATH)/$(env OM_GAMEPAD)_$(env OM_EXT_GAMEPAD_PARAMS)"
        #           command="load"/>
        # Kept as comments because they are part of this file's statement (see the docstring):
        # both loads targeted the ROS 1 global parameter server and have no ROS 2 counterpart
        # at this site. The names they read (OM_GAMEPAD, OM_EXT_GAMEPAD_PARAMS, PARAMS_PATH)
        # are read by `_teleop.launch.py`, which is where those YAMLs are attached to the node
        # that consumes them.
    om_env.dump_audit()
    return ld
