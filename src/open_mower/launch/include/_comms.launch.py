"""`launch/include/_comms.launch` in ROS 2 Python launch.

Same nodes, same parameters, same environment names, same guards. What changed is the
mechanism: `$(env X)` becomes `om_env.required(X)` (still aborts before a node starts),
`$(optenv X)` becomes `om_env.optional(X)` (still empty string, now logged), and the
`if=`/`unless=` guards become Python conditionals evaluated on the same variables.

`OM_BODY` is read **inside** the guard that selects the hardware parameter file, exactly as
the XML does: it is required only when `OM_EXT_COMMS_PARAMS` is empty. Reading it
unconditionally would turn a guarded variable into a hard requirement and break the
external-params path.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env
from om_env import LAUNCH_DIR, PARAMS_DIR


def generate_launch_description():
    ld = LaunchDescription()

    if not om_env.flag("OM_NO_COMMS"):
        ext = om_env.optional("OM_EXT_COMMS_PARAMS")
        params_file = (os.path.join(om_env.required("PARAMS_PATH"), ext) if ext
                       else os.path.join(PARAMS_DIR, "hardware_specific",
                                         om_env.required("OM_BODY"), "comms_params.yaml"))
        ld.add_action(Node(
            package="mower_comms", executable="mower_comms", name="mower_comms",
            output="screen",
            parameters=[params_file, {
                # The sim twin (`_comms_sim.launch.py`) has converted these since it was ported;
                # this side handed the text through, so the same `mower_comms` parameter was a
                # double on one variant and a string on the other. `mower_comms` is not an ament
                # package at this tip, so there is no ROS 2 declaration to read — the declared
                # type is its own ROS 1 read: `getParam("wheel_radius_m", double)`,
                # `getParam("wheel_separation_m", double)`, `getParam("mower_esc_enabled", bool)`.
                "wheel_radius_m": om_env.floating(
                    "wheel_radius_m", om_env.required("OM_WHEEL_RADIUS_M")),
                "wheel_separation_m": om_env.floating(
                    "wheel_separation_m", om_env.required("OM_WHEEL_SEPARATION_M")),
                "mower_esc_enabled": om_env.boolean(
                    "mower_esc_enabled", om_env.required("OM_ENABLE_MOWER")),
                "hwcomm_publish": om_env.boolean("hwcomm_publish", om_env.defaulted("OM_HWCOMMPUB", "False")),
            }],
        ))

    ld.add_action(Node(
        package="mower_comms", executable="antislip", name="antislip", output="screen",
        remappings=[("imu_in", "/imu/data_raw"), ("twist_in", "/mower/measured_vel")],
    ))

    # Choose-one US slowdown: both nodes publish /uss_vel (twist_mux prio 70).
    ld.add_action(Node(
        package="mower_comms", executable="uss_slowdown_costmap",
        name="uss_slowdown_costmap", output="screen",
        parameters=[{"ttc_threshold": 0.8, "stop_distance": 0.15, "min_speed": 0.05}],
    ))

    # The ESC driver is chosen by name: _hoverboard4x4.launch / _odrive_can4x4.launch.
    esc = om_env.required("OM_DRIVE_ESC_TYPE")
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, "include", "_%s.launch.py" % esc))
    ))

    if not om_env.flag("OM_NO_GPS"):
        ld.add_action(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, "include", "_gps.launch.py"))
        ))

    return ld
