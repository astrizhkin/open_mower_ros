"""`launch/include/_gps.launch` in ROS 2 Python launch.

The `OM_RADIO_MODE == 'split'` group and the `OM_USE_NTRIP` include are environment guards
in the original; they stay environment guards here, evaluated on the same names. The original
wrote them as `if="$(env OM_USE_NTRIP)"` / `unless="$(env OM_USE_RELATIVE_POSITION)"`, and
roslaunch tested the **substituted text** — so the guards here test the text as well, through
`om_env.truthy`. A bare Python truth test is not equivalent: the deployment sends the switches as
the non-empty strings `True` and `False`, and both are truthy in Python.

`ROBOT_ID` is not an `OM_*` name but it is part of the same environment contract (the OS
image writes it from `/etc/machine-id`), so it is read the same way and appears in the
parity baseline.
"""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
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

    if om_env.truthy(om_env.required("OM_USE_NTRIP", "guards the NTRIP client include")):
        ld.add_action(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(LAUNCH_DIR, "include", "_ntrip_client.launch.py"))))

    ext = om_env.optional("OM_EXT_GPS_PARAMS")
    gps_params = (os.path.join(om_env.required("PARAMS_PATH"), ext) if ext
                  else os.path.join(PARAMS_DIR, "hardware_specific",
                                    om_env.required("OM_BODY"),
                                    om_env.required("OM_RADIO_MODE") + "_gps_params.yaml"))

    # A switch, not a path: the deployment sends the text `False`, and roslaunch's
    # if=/unless= tested that text. `truthy(required(...))` is the tree's one way to read such
    # a name — see the table in om_env.py. Read once, used for both the mode and the datum.
    relative = om_env.truthy(om_env.required("OM_USE_RELATIVE_POSITION"))

    params = [gps_params, {
        "device_type": om_env.defaulted("OM_GPS_DEVICE_TYPE", "serial"),
        "mode": "relative" if relative else "absolute",
        "ubx_mode": om_env.defaulted("OM_GPS_PROTOCOL", "UBX") == "UBX",
        "radio_log_levels": "FATAL",
    }]
    baud = om_env.optional("OM_GPS_BAUDRATE")
    if baud != "":
        params[1]["baudrate"] = baud
    port = om_env.optional("OM_GPS_PORT")
    if port != "":
        params[1]["serial_port"] = port
    if om_env.defaulted("OM_GPS_DEVICE_TYPE", "serial") == "tcp":
        params[1]["tcp_host"] = om_env.defaulted("OM_GPS_TCP_HOSTNAME", "127.0.0.1")
        params[1]["tcp_port"] = om_env.defaulted("OM_GPS_TCP_PORT", "2102")
    if not relative:
        # Deliberately NOT converted, and the reason is the consumer, not the value: `xbot_driver_gps`
        # is `ament_cmake` on this branch but interfaces-only — its `CMakeLists.txt` generates
        # `srv/SetDatumSrv.srv` and declares no executable, so `driver_gps_node` is neither built nor
        # installed and its sources still read parameters with the ROS 1 `paramNh.param`/`getParam`
        # API. There is no ROS 2 declaration in the tree to name in a refusal or to convert towards,
        # which is exactly what the typed readers require. Convert these three when the node is
        # ported, against the type it then declares. The map service's copy of the same three names IS
        # converted — that node is built and reads them as numbers.
        params[1]["datum_lat"] = om_env.required("OM_DATUM_LAT")
        params[1]["datum_long"] = om_env.required("OM_DATUM_LONG")
        params[1]["datum_height"] = om_env.required("OM_DATUM_HEIGHT")

    ld.add_action(Node(
        package="xbot_driver_gps", executable="driver_gps_node", name="xbot_driver_gps",
        output="screen", respawn=True, respawn_delay=5.0,
        parameters=params,
        remappings=[("rtcm", "/xbot_radio/rtcm"), ("radio_log_in", "/rosout_agg")],
    ))

    if om_env.optional("OM_RADIO_MODE") == "split":
        robot_id = om_env.optional("ROBOT_ID")
        radio_ext = om_env.optional("OM_EXT_RADIO_PARAMS")
        radio_params = (os.path.join(om_env.required("PARAMS_PATH"), radio_ext) if radio_ext
                        else os.path.join(PARAMS_DIR, "hardware_specific",
                                          om_env.required("OM_BODY"), "radio_params.yaml"))
        rp = [radio_params, {"robot_id": robot_id, "radio_log_levels": "FATAL"}]
        rbaud = om_env.optional("OM_RADIO_BAUDRATE")
        if rbaud != "":
            rp[1]["baudrate"] = rbaud
        rport = om_env.optional("OM_RADIO_PORT")
        if rport != "":
            rp[1]["serial_port"] = rport
        ld.add_action(Node(
            package="xbot_driver_gps", executable="radio_node", name="xbot_radio",
            output="screen", respawn=True, respawn_delay=5.0, parameters=rp,
            remappings=[("radio_log_in", "/rosout_agg")],
        ))
        ld.add_action(Node(
            package="e3_lib", executable="radio_bridge_node", name="radio_bridge",
            output="screen", respawn=True, respawn_delay=5.0,
            remappings=[
                ("tx_e3_payload", "/xbot_radio/tx_e3_payload"),
                ("rx_e3_payload", "/xbot_radio/rx_e3_payload"),
                ("rx_e3kv", "/xbot_radio/rx_e3kv"),
            ],
        ))

    return ld
