"""`launch/include/_move_base.launch` in ROS 2 Python launch.

**Transcribed, not redesigned.** The navigation stack here still names `mbf_costmap_nav`,
`costmap_2d` and `controller_manager` — packages that do not exist on ROS 2 in this tree.
`ftc_local_planner` → `nav2_core::Controller` is `task-37`, and inventing nav2 node names
now would put wiring in the launch tree that nobody has decided. Those entries are kept as
the ROS 1 graph says they are, so the port of each package has a target to match, and so a
`ros2 launch` of this file reports the missing executables instead of quietly launching a
different robot.

The URDF is read at launch-build time and passed as the `robot_description` string
parameter, which is how `robot_state_publisher` takes it in ROS 2; the ROS 1
`textfile=` + `robot_description`→`robot_model` remap has no ROS 2 twin.
"""
import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env
from om_env import PARAMS_DIR


def _urdf_path():
    ext = om_env.optional("OM_EXT_URDF")
    if ext != "":
        return os.path.join(om_env.required("PARAMS_PATH"), ext)
    return os.path.join(PARAMS_DIR, "hardware_specific", om_env.required("OM_BODY"),
                        "urdf.xml")


def generate_launch_description():
    urdf = _urdf_path()
    if not os.path.exists(urdf):
        # A typo in these four file-naming variables is not a wrong value, it is a missing
        # file (launch/README.md). Say which path was asked for.
        sys.stderr.write("[open_mower launch] ERROR URDF not found: %s\n" % urdf)
        raise SystemExit(2)
    with open(urdf, "r", encoding="utf-8") as handle:
        robot_description = handle.read()

    return LaunchDescription([
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            name="rob_st_pub", output="screen",
            parameters=[{"robot_description": robot_description, "publish_frequency": 5.0}],
            remappings=[("joint_states", "different_joint_states")],
        ),
        Node(
            package="mbf_costmap_nav", executable="mbf_costmap_nav", name="move_base_flex",
            output="screen", remappings=[("cmd_vel", "/nav_vel")],
            parameters=[
                os.path.join(PARAMS_DIR, "costmap_common_params.yaml"),
                os.path.join(PARAMS_DIR, "local_costmap_params.yaml"),
                os.path.join(PARAMS_DIR, "global_costmap_params.yaml"),
                os.path.join(PARAMS_DIR, "move_base_flex.yaml"),
                os.path.join(PARAMS_DIR, "mower_ftc_local_planner.yaml"),
                os.path.join(PARAMS_DIR, "docking_ftc_local_planner.yaml"),
                os.path.join(PARAMS_DIR, "global_planner_params.yaml"),
            ],
        ),
        Node(
            package="mbf_costmap_nav", executable="move_base_legacy_relay.py",
            name="move_base_legacy_relay", output="screen",
            parameters=[{"base_local_planner": "FTCPlanner",
                         "base_global_planner": "GlobalPlanner"}],
        ),
        # Standalone ultrasonic occupancy costmap: visualisation/diagnostics only.
        Node(
            package="costmap_2d", executable="costmap_2d_node", name="uss_costmap",
            output="screen", namespace="costmap",
            parameters=[os.path.join(PARAMS_DIR, "uss_costmap_params.yaml")],
        ),
    ])
