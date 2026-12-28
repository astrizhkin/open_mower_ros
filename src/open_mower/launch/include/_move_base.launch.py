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
nothing. Each is started with launch_ros's own `autostart=True`, which runs CONFIGURE then
ACTIVATE through launch_ros's `LifecycleTransition` action — the built-in sequence, so no
new apt package (nav2's `lifecycle_manager` would be a second lifecycle manager beside
launch_ros, plan §12.2). The sequence is stated rather than hand-rolled, and that is a
measured correction, not a style choice: the first version of this file emitted CONFIGURE on
process start and ACTIVATE from an `OnStateTransition` handler, and the activate request
reached the server while its own configure transition was still in flight — rcl_lifecycle
answered "No transition matching 3 found for current state unconfigured" and the server was
left at `inactive [2]`, action servers created but not serving. `LifecycleTransition` waits
for each transition to land before sending the next and stops the sequence when one fails,
which is what the graph wants: a server whose plugin failed to load stays un-activated and
the log says which plugin. The verdict is read from the node's state and its log, never from
the exit code of `ros2 lifecycle set`, which prints `Transitioning failed` and exits 0.

THE `odom` QUESTION, answered by measurement rather than by invention. nav2 1.3.14's costmap
is configured with `global_frame: map` and `robot_base_frame: base_footprint` — the chain
`xbot_positioning` owns (plan §2c). No `odom` frame is declared anywhere in this file or in
the parameter files, and the bring-up run in the task record shows `planner_server` and its
`global_costmap` reaching `active [3]`, and a `ComputePathToPose` goal returning SUCCEEDED,
with only `map` and `base_footprint` on the TF tree. So nav2 does not demand `odom` here. If
a later version does, that is a finding to report, not a frame to invent.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (Command, IfElseSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression, TextSubstitution)
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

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


def generate_launch_description():
    urdf = _urdf_path()
    if not os.path.exists(urdf):
        # A typo in these four file-naming variables is not a wrong value, it is a missing
        # file (launch/README.md). Say which path was asked for.
        sys.stderr.write("[open_mower launch] ERROR URDF not found: %s\n" % urdf)
        raise SystemExit(2)
    with open(urdf, "r", encoding="utf-8") as handle:
        robot_description = handle.read()

    # SIM-URDF AUTO-SELECT (epic-3 M3a, board task-164; T161 qual (a): `gazebo:=true` must
    # not demand a manual OM_EXT_URDF export). The owner wording is honored exactly:
    # "gazebo-ON branch sets OM_EXT_URDF to installed urdf-sim.xml default UNLESS USER
    # PRE-SET (don't clobber explicit)". Three posture facts, kept separate:
    #   * OM_EXT_URDF pre-set (either posture): the operator's file wins, no branch here
    #     at all — `_urdf_path()` already returned it and nothing may override it.
    #   * gazebo-ON (`gazebo:=true`, only ever true under OM_HW_SIMULATION — the
    #     hardware-profile refusal lives in open_mower.launch.py, guard
    #     gazebo-on-hardware-profile): robot_description = the INSTALLED
    #     mower_gazebo urdf/urdf-sim.xml, read by the launch's own Command substitution
    #     when the node starts (lazy: on the hardware branch the FindPackageShare path
    #     is never performed, so the tree builds and runs with the substitution inert).
    #   * gazebo-OFF: byte-for-byte today's behavior — the file contents read above are
    #     inlined exactly as before; the IfElseSubstitution's else-branch is that same
    #     text. The five pinned node lists do NOT move: no node, no executable, no wire
    #     is added or removed here (this is substitution logic inside an entity the
    #     walker already counts), and the list-flip decision (gazebo-ON pinned lists)
    #     stays M3b per PLAN-v2 §5 O-5.
    ext_pre = om_env.optional("OM_EXT_URDF") != ""
    gazebo_true = PythonExpression([
        "'", LaunchConfiguration("gazebo", default="false"), "'.lower() == 'true'"])
    if ext_pre:
        rd_value = robot_description
        sys.stderr.write("[open_mower launch] OM_EXT_URDF pre-set: robot_description stays "
                         "the operator's file (auto-select does not clobber it, gazebo "
                         "posture or not)\n")
    else:
        rd_value = ParameterValue(
            IfElseSubstitution(
                condition=gazebo_true,
                if_value=Command(["cat ", PathJoinSubstitution(
                    [FindPackageShare("mower_gazebo"), "urdf", "urdf-sim.xml"])]),
                else_value=TextSubstitution(text=robot_description)),
            value_type=str)
        sys.stderr.write("[open_mower launch] robot_description: gazebo-ON selects the "
                         "installed mower_gazebo urdf/urdf-sim.xml (M3a auto-select); "
                         "gazebo-OFF keeps %s unchanged\n" % urdf)

    # The local-costmap SOURCE slot, gazebo posture-aware — COUNT-NEUTRAL by measurement
    # (acceptance/T164 raw/19: the pinned lists' last column is the LENGTH of the node's
    # parameters list (expected_nodes.py:189); ADDING a second costmap file moved both
    # pinned lists +1 even though no value changes gazebo-OFF — the O-5 law says those
    # lists do not move until M3b). So the base file's SINGLE slot is replaced by one
    # IfElseSubstitution: OFF = the same base path byte-for-byte, ON = the self-contained
    # gazebo file in mower_gazebo (derived copy — its header owns the re-sync duty). Same
    # count, different file, hardware yaml untouched, and the runtime param dump proves
    # the OFF posture identical by value as well as by count.
    gazebo_overlay = IfElseSubstitution(
        condition=gazebo_true,
        if_value=PathJoinSubstitution([FindPackageShare("mower_gazebo"), "config",
                                       "nav2_local_costmap_gazebo.yaml"]),
        else_value=TextSubstitution(text=str(os.path.join(PARAMS_DIR, "nav2_local_costmap.yaml"))))


    # `use_sim_time` (LAUNCH-PARITY F5). ROS 1's caller could set it once, globally —
    # `debug/mbf.launch:2` does exactly that and the parameter server pushed it into every
    # node below, this include's included. ROS 2 has no global parameter, so it crosses the
    # include boundary as a launch argument and is typed on the way in (a raw
    # LaunchConfiguration is the TEXT "true", which a typed node drops — see om_env.py's typed
    # readers). Default `false` is the product graph's behaviour: `open_mower.launch` never set
    # it. It is the FIRST parameter entry of every node here so a params file can still
    # overrule it deliberately.
    sim_time = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"),
                                               value_type=bool)}

    ld = LaunchDescription([DeclareLaunchArgument("use_sim_time", default_value="false")])

    ld.add_action(Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        name="rob_st_pub", output="screen",
        parameters=[sim_time,
                    {"robot_description": rd_value, "publish_frequency": 5.0}],
        remappings=[("joint_states", "different_joint_states")],
    ))

    # SIM-SCOPED kp_lat OVERRIDE — board task-125, owner sign-off 2026-12-12.
    #   WHAT: on the OM_HW_SIMULATION shape only, FTCPlanner.kp_lat (the MOWING plugin instance on
    #     this host) gets 1.0 from a SECOND parameter source placed AFTER the yaml sources; on the
    #     hardware shape nothing is added and params/mower_ftc_local_planner.yaml keeps its way —
    #     the real robot stays at kp_lat 4.0 (owner: "the real robot kp_lat = 4 is a current value").
    #   WHY 1.0: T124's measured sweeps (acceptance/T124/FINDINGS.md §3a/§6, 26 boots on the
    #     reproduced owner-bench flow): kp_lat 4.0 → 7.5 crash cycles/76 s, lat max 0.917 m, clamp
    #     13%; kp_lat 1.0 → 0 crash cycles in 3/3 boots, lat max 0.163 m, clamp 0%, cross-track
    #     0.297→0.162. The owner ratified the 1 Hz lateral limit cycle (T115/T122) as the bug and
    #     signed off 1.0 for simulation only; the field value is a deliberate, named deviation.
    #   SCOPE: the second source names ONLY the flat `FTCPlanner.kp_lat` — the exact name the yaml
    #     wrapper carries. DockingFTCPlanner gets no second source here: its kp_lat 6.15 is a
    #     different, separately tuned value (params/docking_ftc_local_planner.yaml) and T124
    #     live-readback proved it unchanged under every overlay; live dumps here re-prove it per boot.
    #   GUARD: `om_env.flag("OM_HW_SIMULATION")` — the same spelling open_mower.launch.py uses for
    #     the sim/hardware include pair (om_env's guard idiom: truthy() over the deployment string,
    #     default False, so an unset name is the hardware form and changes nothing here).
    #   MERGE ORDER, MEASURED (nav2/rclcpp semantics NOT taken on trust; acceptance/T126 raw/4x-*):
    #     an appended params-FILE source wins — `ros2 param get /controller_server
    #     FTCPlanner.kp_lat` read 1.0 with this block live, and 4.0 with the flag off — while a
    #     launch-side DICT source was ignored for the plugin's declared parameter in every form
    #     and position tried live (flat, nested, node-scoped; leading AND trailing; the node's
    #     argv proved the dict's temp params-file was passed at the expected slot). Hence the
    #     source is a file: params/ftc_kp_lat_sim.yaml.
    ftc_sim_params = []
    if om_env.flag("OM_HW_SIMULATION"):
        ftc_sim_params = _params("ftc_kp_lat_sim.yaml")
        sys.stderr.write("[open_mower launch] OM_HW_SIMULATION: appended param source "
                         "ftc_kp_lat_sim.yaml sets FTCPlanner.kp_lat=1.0 (mowing instance only; "
                         "T124 sweep, owner ruling 2026-12-12; hardware keeps yaml 4.0, "
                         "DockingFTCPlanner untouched)\n")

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
        name="controller_server", namespace="", output="screen", autostart=True,
        remappings=[("cmd_vel", "/nav_vel"), ("follow_path", "/follow_path")],
        # The nav2_local_costmap.yaml slot carries the posture-aware source (above):
        # one entry either way — the pinned lists' param-sources column must not move.
        parameters=[sim_time] + _params("nav2_controller_server.yaml") + [gazebo_overlay]
                              + _params("mower_ftc_local_planner.yaml", "docking_ftc_local_planner.yaml")
                              + ftc_sim_params,
    )
    ld.add_action(controller_server)

    # nav2's global-planner host, registered for the two drive-to-pose uses only (§12.2),
    # with the same root-namespace action name for the same reason (§12.3).
    planner_server = LifecycleNode(
        package="nav2_planner", executable="planner_server",
        name="planner_server", namespace="", output="screen", autostart=True,
        remappings=[("compute_path_to_pose", "/compute_path_to_pose")],
        parameters=[sim_time] + _params("nav2_planner_server.yaml", "nav2_global_costmap.yaml"),
    )
    ld.add_action(planner_server)

    # Standalone ultrasonic occupancy costmap: visualisation/diagnostics only, and still
    # NOT a plugin of the navigation costmaps — the separation the ROS 1 graph had
    # (_move_base.launch:29-35) is a design fact, not an accident of the old stack.
    # No `namespace="costmap"`: the ROS 1 node read its config from a `costmap`
    # sub-namespace because costmap_2d_node built Costmap2DROS("costmap") inside the node;
    # nav2's standalone node IS the costmap node, so a namespace here would only rename the
    # topics. Wrapping derived from the running node — see params/nav2_uss_costmap.yaml.
    uss_costmap = LifecycleNode(
        package="nav2_costmap_2d", executable="nav2_costmap_2d",
        name="uss_costmap", namespace="", output="screen", autostart=True,
        parameters=[sim_time] + _params("nav2_uss_costmap.yaml"),
    )
    ld.add_action(uss_costmap)

    return ld
