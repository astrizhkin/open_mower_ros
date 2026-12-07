"""`launch/include/_localization.launch` in ROS 2 Python launch.

The three `OM_ACCEL_BIAS_*` names stay exactly where they are in the ROS 1 file — inside a
comment, read by nothing. They are kept as a comment here rather than deleted, because the
parity baseline counts them as names someone might uncomment, and a port that silently
removes a name is a rename by another route.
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
    params = [{"max_gps_accuracy": 0.2, "debug": False}]
    ext = om_env.optional("OM_EXT_LOCALIZATION")
    if ext != "":
        params.append(os.path.join(om_env.required("PARAMS_PATH"), ext))

    return LaunchDescription([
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
