"""`launch/include/_localization.launch` in ROS 2 Python launch.

The three `OM_ACCEL_BIAS_*` names stay exactly where they are in the ROS 1 file — inside a
comment, read by nothing. They are kept as a comment here rather than deleted, because the
parity baseline counts them as names someone might uncomment, and a port that silently
removes a name is a rename by another route.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env
from om_env import PARAMS_DIR


def generate_launch_description():
    # `use_sim_time` is here because ROS 1 had a global parameter server and ROS 2 does not.
    # The XML set it at the CALLER's scope — `debug/positioning.launch:6` sets
    # `<param name="use_sim_time" value="true"/>` and that reached every node in the graph,
    # this one included (LAUNCH-PARITY F5: the python port dropped it entirely, so the EKF ran
    # on wall time against a bag stamped with the recording date). The only ROS 2 equivalent of
    # "global" is per-node, so the value crosses the include boundary as a launch argument and
    # is typed on the way in: a `LaunchConfiguration` handed over raw is the TEXT "true", which
    # a strictly typed node rejects and Jazzy then reports as undeclared (om_env.py, the typed
    # readers). Default `false` = the product graph's behaviour, which the XML never changed.
    params = [{"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"),
                                              value_type=bool)},
              {"max_gps_accuracy": 0.2, "debug": False}]
    ext = om_env.optional("OM_EXT_LOCALIZATION")
    if ext != "":
        params.append(os.path.join(om_env.required("PARAMS_PATH"), ext))

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="xbot_positioning", executable="xbot_positioning",
            name="xbot_positioning", output="screen",
            parameters=params,
            remappings=[
                ("imu_in", "/imu/data_raw"),
                ("twist_in", "/mower/measured_vel"),
                ("xb_pose_in", "xbot_driver_gps/xb_pose"),
                ("xb_pose_out", "xbot_positioning/xb_pose"),
                # task-12: ROS 1's `ros::NodeHandle nh("xbot_positioning")` put every relative
                # publisher under the xbot_positioning/ prefix; the port creates the node with no
                # namespace, so the wire name was lost. xb_pose_out was repaired by the line
                # above; odom_3d_out was not — and mower_logic subscribes the prefixed name
                # absolutely (mower_logic.cpp:1243), so its init waits for a pose feed that no
                # shipped graph produces. One name, the one a consumer in this tree subscribes
                # to: the other relative names of this node (odom_2d_out, gps_vel, debug topics)
                # have no consumer on this branch and are reported, not renamed, per task-12.
                ("odom_3d_out", "xbot_positioning/odom_3d_out"),
            ],
        ),
        # <param name="accel_bias_x" value="$(env OM_ACCEL_BIAS_X)"/>
        # <param name="accel_bias_y" value="$(env OM_ACCEL_BIAS_Y)"/>
        # <param name="accel_bias_z" value="$(env OM_ACCEL_BIAS_Z)"/>
    ])
