"""`launch/uss_slowdown_sim.launch` in ROS 2 Python launch.

The ROS 1 header comment explains the two out-of-repo fake publishers; that explanation is
still true and still needed, so it is referenced rather than rewritten. The argument surface
(`bagfile`, `start`, `rate`, `duration`, `out`, `record`, `params_file`, `topics`,
`footprint_topic`, the slowdown knobs, `rviz`, `rqt_reconfigure`, `plotjuggler`) is kept
name-for-name.

This file was the worst pair in the parity audit — four findings in one graph (F5, F6, F9,
F10). What is restored here, and what it was measured against:

* **F5 — `use_sim_time`.** The XML sets it globally (`uss_slowdown_sim.launch:71`) and spells
  out why in `:64-70`: without it the nodes run on wall time while the bag's stamps are from
  the recording date, the static US TF edges look ancient to the costmap's TF cache, and the
  costmap never starts. ROS 2 has no global parameter, so the same value is set on each node
  this graph starts.
* **F6 — the bag CLI.** Both bag entries were launch `Node`s in package `rosbag2_cli`
  with executable `rosbag2`; there is **no `rosbag2_cli` package in the pinned dev image**
  (`ros2 pkg prefix rosbag2_cli` → not found), and the flags were Noetic flags: `--use-sim-time`
  (`unrecognized arguments` in the pin), `-s` (on play that is the deprecated `--storage`),
  `--max-duration` and `--bag` (neither exists). Against the pin's own `ros2 bag play --help`
  (raw/02): `--clock`, `--start-offset`, `--rate`, `--playback-duration`, `-i`, `--topics`.
  ROS 1's `-u/--duration` is the XML's own note — "`-d` is delay-after-advertise, NOT
  duration" — and Jazzy's `--playback-duration` is the one that matches its meaning.
  Both legs are now `ExecuteProcess` of the `ros2 bag` CLI, the form
  `include/_record.launch.py` already uses for the same reason.
* **F9 — the costmap namespace.** `namespace="costmap"` moved the node to
  `/costmap/uss_costmap`, which makes this file's own replay and record topic lists
  (`/uss_costmap/costmap/costmap`, `/uss_costmap/costmap/footprint`) name topics that graph
  never has. The namespace is gone: the node runs at root under the name the lists assume.
  The reason is the one already written in `include/_move_base.launch.py` — the comment above its
  `uss_costmap` entry, anchored on its own words `No namespace="costmap"` rather than a line number
  that moves — for the same ROS 1 `ns="costmap"`: the sub-namespace came from `Costmap2DROS("costmap")`
  inside the node, it was not a launch namespace, so reproducing it as one only renamed the topics.
* **F10 — the dropped visualisation legs.** `rviz`, `rqt_reconfigure` and `plotjuggler` exist
  in the XML (`:103-109`), each behind `if="$(arg …)"`, and their three arguments were kept
  here while the nodes were not — declared, read by nothing. The nodes are back behind the same
  conditions; `rviz` keeps the XML's `required="true"` as `on_exit=Shutdown()`, the convention
  `_teleop.launch.py:53-56` establishes. `sim_record` was unconditional where the XML guards it
  with `if="$(arg record)"` (`:118`); that guard is back too. Condition spelling: measured in
  the pin (raw/04) that `IfCondition` accepts `true/True/1` and `false/False/0`, which is
  roslaunch's `convert_value` set, so the XML's defaults (`true`/`false`) need no translation.

Two mechanism changes, stated rather than hidden:

* `topics` is ONE space-separated string, and `ExecuteProcess` passes each list element as one
  argv entry — it does not flatten the way roslaunch's `args=` did. Measured: a single element
  `"/probe/chatter /probe/nope"` reaches rosbag2 as ONE topic name and the play dies with
  `ValueError: Invalid topic name` (raw/06). So the value is read at build time through
  `OpaqueFunction` and split on whitespace — the flattening the XML got for free.
* `plotjuggler` names the Jazzy release (`plotjuggler_ros`), the same kind of package-name
  change as `rviz` → `rviz2`. Neither `rviz2`, `rqt_reconfigure` nor `plotjuggler_ros` is in
  the dev pin (measured: all three `not found`), so these three entries are inert there: they
  name a package the run image does not carry, which is what `AGENTS.md`'s inert-name rule
  covers. The `-l <layout>` argument carries from the XML and is not executable-verified here.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                           Shutdown)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
from om_env import PARAMS_DIR, RVIZ_DIR

# The topics this graph records off the nodes under test — the XML's list
# (uss_slowdown_sim.launch:119), carried verbatim as separate argv entries.
RECORDED_TOPICS = [
    "/uss_vel", "/uss_costmap_ttc", "/uss_costmap_front_dist",
    "/uss_costmap/costmap/costmap", "/uss_costmap/costmap/footprint",
    "/uss_slowdown_costmap/local_footprint", "/cmd_vel", "/mower/measured_vel",
    "/mower/bumper", "/mower/uss", "/tf",
]


def _replay_process(context):
    """The play leg, with `topics` flattened the way roslaunch's `args=` did."""
    topics = context.launch_configurations["topics"].split()
    C = LaunchConfiguration
    # `--topics` is last and greedy (nargs="+"), exactly as the XML's own comment warns for
    # the Noetic player ("topics go in the topics flag, which is greedy and must stay last").
    return [ExecuteProcess(
        name="bag_play", output="screen",
        cmd=["ros2", "bag", "play", "--clock",
             "--start-offset", C("start"), "--rate", C("rate"),
             "--playback-duration", C("duration"), "-i", C("bagfile"),
             "--topics", *topics])]


def generate_launch_description():
    # robot_state_publisher with no robot_description publishes nothing: the base_link->uss_i
    # TF the costmap layer needs is simply absent, and nothing in this graph fails loudly.
    # The ROS 1 file supplied it via `textfile=` plus a robot_description->robot_model remap;
    # ROS 2 takes the URDF as a string parameter, read at launch-build time — the same idiom
    # `_move_base.launch.py` documents.
    #
    # The path is hardcoded to STRIGA here because the ROS 1 file hardcodes it
    # (`$(find open_mower)/params/hardware_specific/STRIGA/urdf.xml`). `_move_base.launch.py`
    # instead honours OM_BODY and OM_EXT_URDF. That inconsistency is flagged, not silently
    # unified: changing which body a sim graph follows is a behaviour change, not a port.
    urdf = os.path.join(PARAMS_DIR, "hardware_specific", "STRIGA", "urdf.xml")
    if not os.path.exists(urdf):
        sys.stderr.write("[open_mower launch] ERROR URDF not found: %s\n" % urdf)
        raise SystemExit(2)
    with open(urdf, "r", encoding="utf-8") as handle:
        robot_description = handle.read()

    C = LaunchConfiguration
    args = [
        DeclareLaunchArgument("bagfile"),
        DeclareLaunchArgument("start", default_value="0"),
        DeclareLaunchArgument("rate", default_value="1"),
        # play only this many seconds. The Noetic C++ player rejected 0 (the XML's comment at
        # :38-40); Jazzy's `--playback-duration` takes 0 to mean "no limit", but the large
        # default is kept because it is what the XML's callers were given.
        DeclareLaunchArgument("duration", default_value="100000"),
        DeclareLaunchArgument("out", default_value="uss_sim_out"),
        DeclareLaunchArgument("record", default_value="true"),
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(PARAMS_DIR, "uss_costmap_params.yaml")),
        # The bag's /mower_logic/current_state is NOT replayed by default so the fake state
        # publisher owns the topic (the XML's `fake_state` note in its header comment).
        DeclareLaunchArgument("topics", default_value=(
            "/move_base_flex/exe_path/goal /move_base_flex/FTCPlanner/global_plan "
            "/move_base_flex/GlobalPlanner/plan /tf /mower/uss /mower/measured_vel "
            "/cmd_vel /mower/bumper")),
        # point this at a non-existent topic to force the local-params footprint fallback in
        # uss_slowdown_costmap
        DeclareLaunchArgument("footprint_topic",
                              default_value="/uss_costmap/costmap/footprint"),
        # slowdown tuning knobs (defaults = production _comms.launch values)
        DeclareLaunchArgument("ttc_threshold", default_value="0.8"),
        DeclareLaunchArgument("stop_distance", default_value="0.15"),
        DeclareLaunchArgument("min_speed", default_value="0.03"),
        DeclareLaunchArgument("corridor_margin", default_value="0.05"),
        # visualization (see test_playback.launch for the pattern): rviz shows the uss_costmap
        # layer + both footprints; headless run_*.sh scripts pass rviz:=false.
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("rqt_reconfigure", default_value="false"),
        DeclareLaunchArgument("plotjuggler", default_value="false"),
    ]
    ld = LaunchDescription(args)
    ld.add_action(Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        name="rob_st_pub", output="screen",
        remappings=[("joint_states", "different_joint_states")],
        parameters=[{"use_sim_time": True,
                     "robot_description": robot_description, "publish_frequency": 5.0}],
    ))
    # No `namespace="costmap"` — see the F9 note in the docstring: the node runs at root, under
    # the name this file's own topic lists already use. The package/executable stay as the XML
    # names them (`costmap_2d` / `costmap_2d_node`), and that name is INERT in the dev pin —
    # measured: `ros2 pkg prefix costmap_2d` → not found, only `nav2_costmap_2d` is installed.
    # Switching this sim graph to nav2's node is a behaviour decision (lifecycle host, different
    # parameter names), not a port, so it is reported here and not taken.
    ld.add_action(Node(package="costmap_2d", executable="costmap_2d_node",
                       name="uss_costmap", output="screen",
                       parameters=[{"use_sim_time": True}, C("params_file")]))
    ld.add_action(Node(
        package="mower_comms", executable="uss_slowdown_costmap",
        name="uss_slowdown_costmap", output="screen",
        parameters=[{"use_sim_time": True},
                    {"ttc_threshold": C("ttc_threshold"), "stop_distance": C("stop_distance"),
                     "min_speed": C("min_speed"), "corridor_margin": C("corridor_margin"),
                     "nav_vel_topic": "/cmd_vel", "footprint_topic": C("footprint_topic")}]))
    ld.add_action(OpaqueFunction(function=_replay_process))
    ld.add_action(ExecuteProcess(
        name="sim_record", output="screen",
        condition=IfCondition(C("record")),
        cmd=["ros2", "bag", "record", "-o", C("out"), "--topics", *RECORDED_TOPICS]))
    # rviz + optional rqt_reconfigure, same pattern as test_playback.launch. The XML marks
    # rviz required="true"; in ROS 2 that is on_exit=Shutdown() (see _teleop.launch.py).
    ld.add_action(Node(package="rviz2", executable="rviz2", name="rviz",
                       arguments=["-d", os.path.join(RVIZ_DIR, "uss_slowdown_sim.rviz")],
                       condition=IfCondition(C("rviz")), on_exit=Shutdown()))
    ld.add_action(Node(package="rqt_reconfigure", executable="rqt_reconfigure",
                       name="rqt_reconfigure",
                       condition=IfCondition(C("rqt_reconfigure"))))
    ld.add_action(Node(package="plotjuggler_ros", executable="plotjuggler", name="plotjuggler",
                       arguments=["-l", os.path.join(RVIZ_DIR, "uss_slowdown_pj.xml")],
                       condition=IfCondition(C("plotjuggler"))))
    return ld
