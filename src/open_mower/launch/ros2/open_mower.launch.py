"""`launch/open_mower.launch` in ROS 2 Python launch — the product graph.

Every `OM_*` name in the ROS 1 file appears here with the same spelling and the same
required/defaulted/optional treatment. `team/tools/launch/env_parity.py` — in the harness area, outside
this repository — proves that against a generated baseline; it is not a claim in this comment.

Two things a reader should not mistake for a redesign:

* **Node entries name the ROS 1 packages.** `mower_comms`, `mower_logic`, `mower_map`,
  `xbot_monitoring`, `xbot_remote`, `slic3r_coverage_planner`, `twist_mux` are not built on
  this branch. `ros2 launch` will report the missing executables. That is the honest state
  of a launch tree written before its nodes are ported — the alternative is inventing a
  graph nobody has built.
* **The parameter block is transcribed, not re-typed.** `mower_logic`'s ~50 parameters are
  the app-facing configuration; a typo here is a mower running on a default. The parity
  checker covers the environment names; the parameter *names* are covered by the diff
  against the XML in the acceptance page.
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


def _include(name, **kw):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, "include", name)), **kw)


def generate_launch_description():
    om_env.dump_audit  # noqa: B018 - the audit is dumped by the entry point, not here
    ld = LaunchDescription()

    ld.add_action(_include("_record.launch.py"))

    if om_env.flag("OM_HW_SIMULATION"):
        ld.add_action(_include("_comms_sim.launch.py"))
    else:
        ld.add_action(_include("_comms.launch.py"))

    ld.add_action(_include("_move_base.launch.py"))
    ld.add_action(_include("_localization.launch.py"))

    if om_env.flag("OM_TELEOP_ENABLED", "True"):
        ld.add_action(_include("_teleop.launch.py"))

    # `OM_USE_RELATIVE_POSITION` is a switch the deployment sends as text (`False`), and the
    # XML tested that text with if=/unless=. `truthy(required(...))` is the tree's one way to
    # read such a name — see the table in om_env.py.
    relative = om_env.truthy(om_env.required("OM_USE_RELATIVE_POSITION"))
    map_params = [{"map_filename": om_env.required("OM_MAP_FILENAME"),
                   "mode": "relative" if relative else "absolute"}]
    if not relative:
        map_params[0]["datum_lat"] = om_env.required("OM_DATUM_LAT")
        map_params[0]["datum_long"] = om_env.required("OM_DATUM_LONG")
        map_params[0]["datum_height"] = om_env.required("OM_DATUM_HEIGHT")
    ld.add_action(Node(package="mower_map", executable="mower_map_service",
                       name="map_service", output="screen", parameters=map_params))

    sim = om_env.flag("OM_HW_SIMULATION")
    logic = {
        "automatic_mode": om_env.defaulted("OM_AUTOMATIC_MODE", "0"),
        "docking_distance": om_env.required("OM_DOCKING_DISTANCE"),
        "docking_approach_distance": om_env.defaulted("OM_DOCKING_APPROACH_DISTANCE", "1.5"),
        "docking_extra_time": om_env.defaulted("OM_DOCKING_EXTRA_TIME", "0"),
        "docking_retry_count": om_env.defaulted("OM_DOCKING_RETRY_COUNT", "4"),
        "docking_redock": om_env.defaulted("OM_DOCKING_REDOCK", "False"),
        "undock_distance": om_env.required("OM_UNDOCK_DISTANCE"),
        "perimeter_signal": om_env.optional("OM_PERIMETER_SIGNAL"),
        "tool_width": om_env.required("OM_TOOL_WIDTH"),
        "enable_mower": om_env.required("OM_ENABLE_MOWER"),
        "battery_empty_voltage": om_env.required("OM_BATTERY_EMPTY_VOLTAGE"),
        "battery_full_voltage": om_env.required("OM_BATTERY_FULL_VOLTAGE"),
        "battery_low_voltage": om_env.required("OM_BATTERY_LOW_VOLTAGE"),
        "battery_low_soc": om_env.required("OM_BATTERY_LOW_SOC"),
        "battery_shutdown_voltage": om_env.required("OM_BATTERY_SHUTDOWN_VOLTAGE"),
        "battery_shutdown_soc": om_env.required("OM_BATTERY_SHUTDOWN_SOC"),
        "charge_start_voltage": om_env.required("OM_CHARGE_START_VOLTAGE"),
        "charge_start_soc": om_env.required("OM_CHARGE_START_SOC"),
        "charge_max_current": om_env.required("OM_CHARGE_MAX_CURRENT"),
        "charge_stop_voltage": om_env.required("OM_CHARGE_STOP_VOLTAGE"),
        "charge_stop_soc": om_env.required("OM_CHARGE_STOP_SOC"),
        "charge_stop_current": om_env.required("OM_CHARGE_STOP_CURRENT"),
        "charger_min_voltage": om_env.required("OM_CHARGER_MIN_VOLTAGE"),
        "charger_max_voltage": om_env.required("OM_CHARGER_MAX_VOLTAGE"),
        "charge_min_battery_temperature": om_env.required("OM_CHARGE_MIN_BATTERY_TEMPERATURE"),
        "charge_max_battery_temperature": om_env.required("OM_CHARGE_MAX_BATTERY_TEMPERATURE"),
        "charge_stop_balancer_temperature": om_env.required("OM_CHARGE_STOP_BALANCER_TEMPERATURE"),
        "outline_count": om_env.required("OM_OUTLINE_COUNT"),
        "outline_overlap_count": om_env.defaulted("OM_OUTLINE_OVERLAP_COUNT", "0"),
        "outline_offset": om_env.required("OM_OUTLINE_OFFSET"),
        "mow_angle_offset": om_env.defaulted("OM_MOWING_ANGLE_OFFSET", "0"),
        "mow_angle_offset_is_absolute": om_env.defaulted("OM_MOWING_ANGLE_OFFSET_IS_ABSOLUTE", "False"),
        "mow_angle_increment": om_env.defaulted("OM_MOWING_ANGLE_INCREMENT", "0"),
        "motor_hot_temperature": om_env.required("OM_MOWING_MOTOR_TEMP_HIGH"),
        "motor_cold_temperature": om_env.required("OM_MOWING_MOTOR_TEMP_LOW"),
        "mower_power_max": om_env.defaulted("OM_MOWER_POWER_MAX", "0.5"),
        "gps_timeout": om_env.defaulted("OM_GPS_TIMEOUT_SEC", "10.0"),
        "rain_mode": om_env.defaulted("OM_RAIN_MODE", "0"),
        "rain_delay_minutes": om_env.defaulted("OM_RAIN_DELAY_MINUTES", "30"),
        "rain_check_seconds": om_env.defaulted("OM_RAIN_CHECK_SECONDS", "20"),
        "undock_angled_distance": om_env.defaulted("OM_UNDOCK_ANGLED_DISTANCE", "0.0"),
        "undock_angle": om_env.defaulted("OM_UNDOCK_ANGLE", "0.0"),
        "undock_fixed_angle": om_env.defaulted("OM_UNDOCK_FIXED_ANGLE", "True"),
        "undock_use_curve": om_env.defaulted("OM_UNDOCK_USE_CURVE", "True"),
        "emergency_input_config": om_env.optional("OM_EMERGENCY_INPUT_CONFIG"),
        "uss_input_config": om_env.optional("OM_USS_INPUT_CONFIG"),
        "ignore_charging_current": om_env.defaulted("OM_IGNORE_CHARGING_CURRENT", "False"),
    }
    if sim:
        logic["ignore_gps_errors"] = True
        logic["gps_wait_time"] = 0
    else:
        logic["gps_wait_time"] = om_env.defaulted("OM_GPS_WAIT_TIME_SEC", "10.0")
    ld.add_action(Node(package="mower_logic", executable="mower_logic", name="mower_logic",
                       output="screen", parameters=[logic]))

    ld.add_action(Node(package="slic3r_coverage_planner", executable="slic3r_coverage_planner",
                       name="slic3r_coverage_planner", output="screen"))

    ld.add_action(Node(package="twist_mux", executable="twist_mux", name="twist_mux",
                       output="screen", remappings=[("cmd_vel_out", "/cmd_vel")],
                       parameters=[os.path.join(PARAMS_DIR, "twist_mux_topics.yaml")]))

    ld.add_action(Node(
        package="xbot_monitoring", executable="xbot_monitoring", name="xbot_monitoring",
        output="screen", respawn=True, respawn_delay=10.0,
        parameters=[{
            "external_mqtt_enable": om_env.defaulted("OM_MQTT_ENABLE", "False"),
            "external_mqtt_hostname": om_env.optional("OM_MQTT_HOSTNAME"),
            "external_mqtt_port": om_env.optional("OM_MQTT_PORT"),
            "external_mqtt_username": om_env.optional("OM_MQTT_USER"),
            "external_mqtt_password": om_env.optional("OM_MQTT_PASSWORD"),
            "external_mqtt_topic_prefix": om_env.optional("OM_MQTT_TOPIC_PREFIX"),
            "publish_json": om_env.defaulted("OM_MQTT_PUBLISH_JSON", "False"),
            "software_version": om_env.optional("OM_SOFTWARE_VERSION"),
        }],
        remappings=[("xbot_monitoring/remote_cmd_vel", "/joy_vel")],
    ))

    if om_env.defaulted("OM_HEATMAP_SENSOR_IDS", "UNSET") != "UNSET":
        ld.add_action(Node(
            package="xbot_monitoring", executable="heatmap_generator",
            name="heatmap_generator", output="screen", respawn=True, respawn_delay=10.0,
            parameters=[{"sensor_ids": om_env.optional("OM_HEATMAP_SENSOR_IDS")}],
        ))

    ld.add_action(Node(package="xbot_remote", executable="xbot_remote", name="xbot_remote",
                       output="screen", respawn=True, respawn_delay=10.0,
                       remappings=[("xbot_remote/cmd_vel", "/joy_vel")]))

    ld.add_action(Node(package="mower_logic", executable="monitoring", name="monitoring",
                       output="screen", respawn=True, respawn_delay=10.0))

    om_env.dump_audit()
    return ld
