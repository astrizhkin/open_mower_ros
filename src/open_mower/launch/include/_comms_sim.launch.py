"""`launch/include/_comms_sim.launch` in ROS 2 Python launch.

The simulator stands in for the low-level board. Same environment names as `_comms`; the
initial-pose parameters are the simulator's own and are environment-driven since board
task-165 (owner order 2026-12-28: "set initial imulation pose trough bench.env / default
z is 0.5") — see `OM_SIM_INITIAL_POSE_*` below.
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


def _initial_pose(param, env_name, default):
    """The simulator's start pose: a DOUBLE, read at launch run, converted here.

    Typed on purpose. roslaunch substituted text and the parameter server inferred the
    type; ROS 2 parameters are typed, and the node declares these as doubles
    (`mower_comms_sim.cpp` `declare_parameter("initial_pose_x", 0.0)`): rclcpp refuses an
    integer where a double was declared ("parameter {initial_pose_x} is of type {double},
    setting it to {integer} is not allowed"), and in Jazzy it refuses a STRING the same way
    and quietly drops the parameter (`launch/om_env.py` module docstring). So the value
    that reaches the parameter dict is a Python float obtained by parsing — never the env
    string, never an int literal. The parsing itself is `om_env.floating`: the node's
    whole-string strtod grammar (`1_000` refused, `nan`/`inf` refused), and the read is
    recorded in `om_env.AUDIT` like every other environment read.

    GUARDED FALLBACK, board task-165: these four names are an operator statement about
    where the SIMULATION starts, not a machine's geometry — the board order says an
    invalid or empty spelling falls back to the launch default WITH a warning naming the
    name, the value and the default, and the start survives. That is deliberately NOT the
    `om_env` typed-parameter contract (those refuse, "Fix the value, not the launch"):
    refusing a boot over a mistyped simulator start pose would be the wrong strictness, and
    widening `om_env.floating` itself would weaken every deployment-parameter refusal
    built on it. The guard therefore lives at this call site, around the strict parser —
    and a refusal that was turned into a warning is at least loud, which a silent default
    never is.
    """
    try:
        return om_env.floating(param, om_env.defaulted(env_name, repr(float(default))))
    except om_env.UnparsableValue as exc:
        sys.stderr.write(
            "[open_mower launch] WARNING %s=%r does not parse as DOUBLE: sim initial pose "
            "falls back to the launch default %s for parameter %s — the start continues. "
            "(Parser said: %s)\n"
            % (env_name, os.environ.get(env_name), float(default), param, exc))
        sys.stderr.flush()
        return float(default)


def generate_launch_description():
    ld = LaunchDescription()

    if not om_env.flag("OM_NO_COMMS"):
        ext = om_env.optional("OM_EXT_COMMS_PARAMS")
        params_file = (os.path.join(om_env.required("PARAMS_PATH"), ext) if ext
                       else os.path.join(PARAMS_DIR, "hardware_specific",
                                         om_env.required("OM_BODY"), "comms_params.yaml"))
        ld.add_action(Node(
            package="mower_simulation", executable="mower_comms_sim", name="mower_comms",
            output="screen",
            parameters=[params_file, {
                # Typed on purpose. roslaunch substituted text and the parameter server
                # inferred the type; ROS 2 parameters are typed, so an env string handed
                # straight to a double/bool parameter is rejected by the node at startup.
                # The conversion happens here so the failure names the parameter and the value.
                # `number` became `floating` and `truthy(...)` became `boolean(...)` at task-285:
                # same answers for every spelling the deployment supplies, and a spelling it does
                # not supply is now a refusal naming the value instead of a silent False.
                "wheel_radius_m": om_env.floating(
                    "wheel_radius_m", om_env.required("OM_WHEEL_RADIUS_M")),
                "wheel_separation_m": om_env.floating(
                    "wheel_separation_m", om_env.required("OM_WHEEL_SEPARATION_M")),
                "mower_esc_enabled": om_env.boolean(
                    "mower_esc_enabled", om_env.required("OM_ENABLE_MOWER")),
                # Simulator start pose, environment-driven (board task-165, owner order
                # 2026-12-28). Defaults: x=0.0 y=3.0 yaw=0.0 are the pre-2026-12-28 hard-coded
                # values UNCHANGED; the hard-coded z=30.0 DIES — the owner's default is +0.5.
                # Values arrive as Python floats via `_initial_pose` (type trap and guarded
                # fallback explained there); the dict key COUNT is unchanged (param-count law,
                # `expected_nodes.py` rows count parameter ENTRIES — R164/R165).
                # CONSISTENCY LAW with the gazebo mirror (owner refinement 2026-12-28, board
                # task-165): the DEFAULT posture is world floor == map floor — the mirror datum
                # `OM_GZ_T_WORLD_MAP_Z` (mower_gazebo `pose_mirror`) stays 0.0 and the mower is
                # ASSERTED at this z (+0.5), free-drops under the collision contacts and RESTS
                # flush (physics-owned z; flush rest plane +0.025 = z_rest_offset, T164 raw/17,
                # drop trajectory T165 leg1). Set the datum ONLY when the built world floor
                # differs from the map plane: `OM_GZ_T_WORLD_MAP_Z = (world floor height in
                # map frame) − sim start z` bounds the fall by asserting the mower flush on
                # that floor — the M6 world-generator note (geojson-built world: difference 0,
                # knob stays 0.0). Bench instance: site elevation rides in the map z, so bench
                # sets OM_SIM_INITIAL_POSE_Z=30.0 + OM_GZ_T_WORLD_MAP_Z=-30.0 and composed z
                # lands flush with no drop. See `src/mower_gazebo/README.md`.
                "initial_pose_x": _initial_pose("initial_pose_x", "OM_SIM_INITIAL_POSE_X", 0.0),
                "initial_pose_y": _initial_pose("initial_pose_y", "OM_SIM_INITIAL_POSE_Y", 3.0),
                "initial_pose_z": _initial_pose("initial_pose_z", "OM_SIM_INITIAL_POSE_Z", 0.5),
                "initial_pose_yaw": _initial_pose("initial_pose_yaw", "OM_SIM_INITIAL_POSE_YAW", 0.0),
            }],
        ))

    # _gps is commented out in the ROS 1 file too; the simulator feeds pose directly.
    return ld
