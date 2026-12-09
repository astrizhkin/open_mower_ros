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
        # Converted now that the node is ported (H4): `driver_gps_node` declares these three
        # typed DOUBLE (declared by type, no value — their ABSENCE is the node's named rc-2
        # refusal, brief §3.5, so the launch keeps `required`: no deployment means no start,
        # not a hole in the node). The map service's copy of the same three names was already
        # converted; the two nodes now read the same type.
        params[1]["datum_lat"] = om_env.floating("datum_lat", om_env.required("OM_DATUM_LAT"))
        params[1]["datum_long"] = om_env.floating("datum_long", om_env.required("OM_DATUM_LONG"))
        params[1]["datum_height"] = om_env.floating("datum_height", om_env.required("OM_DATUM_HEIGHT"))

    # The record-mode bridge (design §0 item 2): ONE env name, both product nodes, converted
    # once here and passed as the typed param the nodes read ONCE at startup (cached bool —
    # never per byte). Default false: OFF unless the deployment sets OM_HWCOMMPUB.
    # `radio_log_levels` stays passed although H4 removed the relay that read it: deployed
    # params are frozen, and Jazzy ignores undeclared overrides (proven at the bring-up gate,
    # acceptance/H4).
    params[1]["hwcomm_publish"] = om_env.boolean("hwcomm_publish",
                                                 om_env.defaulted("OM_HWCOMMPUB", "False"))

    ld.add_action(Node(
        package="xbot_driver_gps", executable="driver_gps_node", name="xbot_driver_gps",
        output="screen", respawn=True, respawn_delay=5.0,
        parameters=params,
        # Wire names, one mechanism for the whole private-handle class (lead ruling
        # 2026-12-08): the ROS 1 `~`-handle pubs/service carried `/xbot_driver_gps/` as a
        # property of the node name — never a literal. Re-derived HERE by remap, literals in
        # the node stay relative. Targets matched to measured consumer literals:
        # _localization.launch.py:35 ("xbot_driver_gps/xb_pose"), mower_logic.cpp:1283
        # ("xbot_driver_gps/gnss_info"), mower_map_service.cpp:1606
        # ("xbot_driver_gps/set_datum", relative client — the server-side remap lands the
        # absolute public name per brief §3.3). pose/imu/wheel_tick_* have no consumer in
        # this tree; remapped anyway to keep the ROS 1 wire names (record-side and
        # off-branch consumers), reported in acceptance/H4/run.md.
        # The old ("radio_log_in","/rosout_agg") pair is REMOVED with the relay (Jazzy has
        # no rosout — see run.md feature-removal section), per ruling: dead remaps are
        # deleted, not left dangling.
        remappings=[
            ("rtcm", "/xbot_radio/rtcm"),
            ("pose", "/xbot_driver_gps/pose"),
            ("xb_pose", "/xbot_driver_gps/xb_pose"),
            ("imu", "/xbot_driver_gps/imu"),
            ("gnss_info", "/xbot_driver_gps/gnss_info"),
            ("set_datum", "/xbot_driver_gps/set_datum"),
            ("wheel_tick_stamp_esc", "/xbot_driver_gps/wheel_tick_stamp_esc"),
            ("wheel_tick_ublox_rx", "/xbot_driver_gps/wheel_tick_ublox_rx"),
            ("wheel_tick_round_trip_host", "/xbot_driver_gps/wheel_tick_round_trip_host"),
        ],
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
        rp[1]["hwcomm_publish"] = om_env.boolean("hwcomm_publish",
                                                 om_env.defaulted("OM_HWCOMMPUB", "False"))
        ld.add_action(Node(
            package="xbot_driver_gps", executable="radio_node", name="xbot_radio",
            output="screen", respawn=True, respawn_delay=5.0, parameters=rp,
            # Same private-handle re-derivation as the driver block (lead ruling
            # 2026-12-08): ROS 1 published/subscribed these on `pnh("~")`, the prefix was
            # the node name. Targets matched to measured consumers: this file's own
            # radio_bridge remaps (:105-107, /xbot_radio/{tx_e3_payload,rx_e3_payload}),
            # mower_logic monitoring.cpp:699 ("xbot_radio/rssi"), the driver's rtcm sub
            # remap above ("rtcm" -> /xbot_radio/rtcm). radio_write has no publisher in
            # this tree until H5 (mower_comms); remapped anyway to the ROS 1 name.
            # The ("radio_log_in","/rosout_agg") pair is REMOVED with the relay (no
            # rosout on Jazzy — run.md feature-removal section).
            remappings=[
                ("rtcm", "/xbot_radio/rtcm"),
                ("rx_e3_payload", "/xbot_radio/rx_e3_payload"),
                ("rssi", "/xbot_radio/rssi"),
                ("radio_write", "/xbot_radio/radio_write"),
                ("tx_e3_payload", "/xbot_radio/tx_e3_payload"),
            ],
        ))
        # REMOVED (task-72, H4 review fix round; review.md note 1 — BLOCKER): the
        # `e3_lib/radio_bridge_node` action named an executable no built package installs
        # (e3_lib is interfaces-only: tools/PACKAGE_STATE.txt:15, brief §0.2 forbids moving
        # it), and launch dies while building the description — with that action here, this
        # file as committed started **0 nodes** (measured twice: acceptance/H4/raw/20 stage
        # 1; the reviewer's own R4). The bridge is its own ladder step and returns at
        # **H6**, when e3_lib is ported; the e3-payload wire names stay remapped on the
        # radio node above, matched to their measured consumers.

    return ld
