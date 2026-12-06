"""`launch/include/_comms_sim.launch` in ROS 2 Python launch.

The simulator stands in for the low-level board. Same environment names as `_comms`; the
initial-pose parameters are the simulator's own and are unchanged.
"""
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
                # Written as floats, not integers. The ROS 1 file wrote 0 / 3 / 30 / 0 and the
                # parameter server inferred a double; rclcpp refuses an integer where a double
                # was declared ("parameter {initial_pose_x} is of type {double}, setting it to
                # {integer} is not allowed"). Same values, different mechanism.
                "initial_pose_x": 0.0,
                "initial_pose_y": 3.0,
                "initial_pose_z": 30.0,
                "initial_pose_yaw": 0.0,
            }],
        ))

    # _gps is commented out in the ROS 1 file too; the simulator feeds pose directly.
    return ld
