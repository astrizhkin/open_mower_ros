"""`launch/include/_odrive_can4x4.launch` in ROS 2 Python launch — transcribed unchanged.

The three parameter files are loaded exactly as the ROS 1 file does it (drive4x4 + the
hardware-specific odrive4x4, then the optional external override). An earlier draft of this
file computed those paths and never passed them to a node; the parity checker caught it as
`PARAMS_PATH` being hard-required in 9 ROS 1 launch files and only 8 ROS 2 ones.

Cross-referenced, not fixed (LAUNCH-PARITY F2, S1 when the ESC driver is ported): the XML loads
those files with `subst_value="true"` (`_odrive_can4x4.launch:2-3`) because
`params/hardware_specific/STRIGA/drive4x4.yaml` carries `wheel_separation : $(env
OM_WHEEL_SEPARATION_M)` and `wheel_radius : $(env OM_WHEEL_RADIUS_M)`. roslaunch expanded those
inside the parameter file; `--params-file` in ROS 2 does not substitute, and the file also has no
`ros__parameters` wrapper, so rclcpp refuses it before either literal matters. The fix is on the
parameter side (wrap it, and decide how the two numbers get in — inline parameters or a converted
file), which is the pile that owns the wrapper question. This entry is inert today —
`odrive_ros_control` is not built on this branch — which is the reason the finding is written down
now rather than discovered after the XML that documents it is gone.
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
    body = om_env.required("OM_BODY")
    params = [os.path.join(PARAMS_DIR, "hardware_specific", body, "drive4x4.yaml"),
              os.path.join(PARAMS_DIR, "hardware_specific", body, "odrive4x4.yaml")]
    ext = om_env.optional("OM_EXT_DRIVE_PARAMS")
    if ext != "":
        params.append(os.path.join(om_env.required("PARAMS_PATH"), ext))

    ld = LaunchDescription()
    ld.add_action(Node(
        package="odrive_ros_control", executable="odrive_ros_control_node",
        name="odrive_driver", respawn=True, parameters=params,
        remappings=[("front/velocity_controller/cmd_vel", "/cmd_vel_safe"),
                    ("rear/velocity_controller/cmd_vel", "/cmd_vel_safe")],
    ))
    ld.add_action(Node(
        package="controller_manager", executable="spawner", name="controller_spawner",
        output="screen", respawn=False,
        arguments=["/front/joint_publisher", "/front/velocity_controller",
                   "/rear/joint_publisher", "/rear/velocity_controller"],
    ))
    return ld
