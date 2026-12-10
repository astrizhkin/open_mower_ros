"""`launch/_mower_simulation.launch` in ROS 2 Python launch.

Restored by task-86 (LAUNCH-PARITY F4). The ROS 1 file of this name is included by
`open_mower/launch/sim_mower_logic.launch:6` and `sim_navigation.launch:5`; the ROS 2 twins of
those two graphs did not include anything of the kind, which is how "the sim graphs contain no
simulation at all" happened — the graph named a navigation stack and a gamepad and nothing
that pretends to be a mower. Including the twin here is what puts the simulated board back on
the same two entry points, at the same place in the include graph, with the same name.

**Both entries are inert on this branch, and that is stated rather than discovered later** —
`AGENTS.md`'s inert-name rule:

* `mobile_robot_simulator` is **not in the pinned dev image** (measured: `ros2 pkg prefix
  mobile_robot_simulator` → `Package not found`). Its four parameter names are carried
  verbatim from the XML because the package that would answer them is not installed here, so
  there is nothing to measure them against. When the package does arrive, its parameter names
  are the thing to re-derive first.
* `mower_simulation` — this package's own board-simulation node — is **not built on this
  branch**: `CMakeLists.txt:9-15` says so (the target is not declared, because the node runs a
  `dynamic_reconfigure` server and `dynamic_reconfigure` has no Jazzy release; plan §4b). The
  package *does* build, and builds `mower_comms_sim`, which is why the include resolves at all.

`required="true"` on both nodes becomes `on_exit=Shutdown()`, the convention
`open_mower/launch/ros2/include/_teleop.launch.py:53-56` establishes. The commented-out
`rqt_reconfigure` node stays a comment, as it is in the XML (`:12-13`).
"""
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Mobile robot simulator (XML :3-8). Parameter names verbatim from the XML; see the
        # docstring — the package is not in the pin, so they could not be checked against it.
        Node(
            package="mobile_robot_simulator", executable="mobile_robot_simulator_node",
            name="mobile_robot_simulator", output="screen", on_exit=Shutdown(),
            parameters=[{"publish_map_transform": True, "publish_rate": 10.0,
                         "velocity_topic": "/cmd_vel", "odometry_topic": "/mower/odom"}],
        ),
        # The simulated board (XML :10). Not built on this branch — CMakeLists.txt:9-15.
        # No `output=`: the XML omits it on THIS node (the simulator above carries it), and the
        # default on both sides is the log, not the screen (review R86 #2).
        Node(
            package="mower_simulation", executable="mower_simulation",
            name="mower_simulation", on_exit=Shutdown(),
        ),
        # <node pkg="rqt_reconfigure" type="rqt_reconfigure" name="rqt_reconfigure"/>
        # … commented out in the XML too; kept as a comment so the name surface does not move.
    ])
