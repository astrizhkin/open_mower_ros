"""`launch/include/_move_base.launch` in ROS 2 Python launch — the navigation stack.

WHAT THIS FILE IS NOW, AND WHAT IT WAS. Until this change it named `mbf_costmap_nav`,
`move_base_legacy_relay.py` and the ROS 1 `costmap_2d` node — three executables in two
packages that do not exist on Jazzy (plan §11.0: the ROS 1 navigation closure is absent from
the apt index). A `ros2 launch` of the product therefore died naming `mbf_costmap_nav`, and
that failure was the honest state of a graph whose navigation nodes had never been ported.
This file replaces those three entries with nav2's own released hosts — `controller_server`
and `planner_server` — plus the standalone ultrasonic costmap, per plan §12.2. The marker
the product start fails on moves from `mbf_costmap_nav` to the next unported package
(`mower_map`). **That is a marker moving, not navigation working**: `mower_logic` is
unported, so nothing in this graph is asked for a path or a follow (plan §12.1, §12.8).

WHAT IS DELIBERATELY NOT HERE. `bt_navigator`, `behavior_server`, the smoother,
`velocity_smoother`, `map_server`, `amcl` — nav2 ships all of them and the product uses none
of them: the mow path comes from `slic3r_coverage_planner` sliced by `mower_logic`, recovery
is `mower_logic`'s state machine, the map is `mower_map_service`'s, and localisation is
`xbot_positioning` (plan §12.2). Adding them because they exist would put unowned behaviour
in the control path.

LIFECYCLE. nav2's servers are lifecycle nodes: started and left `unconfigured [1]`, they do
nothing. They are configured and activated with launch_ros's own event handlers — no new apt
package (nav2's `lifecycle_manager` would be a second lifecycle manager beside launch_ros,
plan §12.2). The transition is emitted when the process starts, and activation is emitted
when the configure transition lands on `inactive`; a failed configure therefore never
activates. The verdict is read from the node's state and its log, never from the exit code of
`ros2 lifecycle set`, which prints `Transitioning failed` and exits 0.

THE `odom` QUESTION, answered by measurement rather than by invention. nav2 1.3.14's costmap
is configured with `global_frame: map` and `robot_base_frame: base_footprint` — the chain
`xbot_positioning` owns (plan §2c). No `odom` frame is declared anywhere in this file or in
the parameter files, and the bring-up run in the task record shows the servers reaching
`active` without one. If a later nav2 version demands `odom`, that is a finding to report,
not a frame to invent.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
import lifecycle_msgs.msg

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


def _params(*names):
    return [os.path.join(PARAMS_DIR, n) for n in names]


def _activate(ld, node):
    """configure on process start, activate when configure lands on inactive.

    The second handler is what makes a failed configure stay failed: it only fires on the
    `configuring -> inactive` transition, so a server whose plugin failed to load is never
    activated, and the log says which plugin.
    """
    ld.add_action(RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=node,
            on_start=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE))])))
    ld.add_action(RegisterEventHandler(
        event_handler=OnStateTransition(
            target_lifecycle_node=node,
            start_state="configuring", goal_state="inactive",
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE))])))


def generate_launch_description():
    urdf = _urdf_path()
    if not os.path.exists(urdf):
        # A typo in these four file-naming variables is not a wrong value, it is a missing
        # file (launch/README.md). Say which path was asked for.
        sys.stderr.write("[open_mower launch] ERROR URDF not found: %s\n" % urdf)
        raise SystemExit(2)
    with open(urdf, "r", encoding="utf-8") as handle:
        robot_description = handle.read()

    ld = LaunchDescription()

    ld.add_action(Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        name="rob_st_pub", output="screen",
        parameters=[{"robot_description": robot_description, "publish_frequency": 5.0}],
        remappings=[("joint_states", "different_joint_states")],
    ))

    # nav2's controller host. Two remaps, both deliberate:
    #   cmd_vel → /nav_vel — the product's, carried from _move_base.launch:13 because
    #     twist_mux owns /cmd_vel and nav2 publishes on `cmd_vel` by default.
    #   follow_path → /follow_path — nav2 builds its action server name relative to the node,
    #     so the default would be /controller_server/follow_path. plan §12.3 names the
    #     product's action names at the root (`/follow_path`, `/compute_path_to_pose`) and
    #     says the mower_logic port should default to them "so a namespace change is a launch
    #     edit, not a code edit". Pinning them here is what makes that default true.
    controller_server = LifecycleNode(
        package="nav2_controller", executable="controller_server",
        name="controller_server", namespace="", output="screen",
        remappings=[("cmd_vel", "/nav_vel"), ("follow_path", "/follow_path")],
        parameters=_params("nav2_controller_server.yaml", "nav2_local_costmap.yaml",
                           "mower_ftc_local_planner.yaml", "docking_ftc_local_planner.yaml"),
    )
    ld.add_action(controller_server)
    _activate(ld, controller_server)

    # nav2's global-planner host, registered for the two drive-to-pose uses only (§12.2),
    # with the same root-namespace action name for the same reason (§12.3).
    planner_server = LifecycleNode(
        package="nav2_planner", executable="planner_server",
        name="planner_server", namespace="", output="screen",
        remappings=[("compute_path_to_pose", "/compute_path_to_pose")],
        parameters=_params("nav2_planner_server.yaml", "nav2_global_costmap.yaml"),
    )
    ld.add_action(planner_server)
    _activate(ld, planner_server)

    # Standalone ultrasonic occupancy costmap: visualisation/diagnostics only, and still
    # NOT a plugin of the navigation costmaps — the separation the ROS 1 graph had
    # (_move_base.launch:29-35) is a design fact, not an accident of the old stack.
    # No `namespace="costmap"`: the ROS 1 node read its config from a `costmap`
    # sub-namespace because costmap_2d_node built Costmap2DROS("costmap") inside the node;
    # nav2's standalone node IS the costmap node, so a namespace here would only rename the
    # topics. Wrapping derived from the running node — see params/nav2_uss_costmap.yaml.
    uss_costmap = LifecycleNode(
        package="nav2_costmap_2d", executable="nav2_costmap_2d",
        name="uss_costmap", namespace="", output="screen",
        parameters=_params("nav2_uss_costmap.yaml"),
    )
    ld.add_action(uss_costmap)
    _activate(ld, uss_costmap)

    return ld
