"""`launch/sim_mower_logic.launch` in ROS 2 Python launch — transcribed unchanged.

The `battery_critical_voltage` fallback in the XML (`battery_empty_voltage if
battery_critical_voltage=='' else battery_critical_voltage`) is reproduced explicitly: an
empty optional must not become a parameter of 0.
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
from om_env import LAUNCH_DIR, PARAMS_DIR, RVIZ_DIR


def _include(name):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, "include", name)))


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(_include("_move_base.launch.py"))
    ld.add_action(_include("_teleop.launch.py"))

    empty = om_env.required("OM_BATTERY_EMPTY_VOLTAGE")
    critical = om_env.optional("OM_BATTERY_CRITICAL_VOLTAGE")

    ld.add_action(Node(package="rviz2", executable="rviz2", name="rviz",
                       arguments=["-d", os.path.join(RVIZ_DIR, "sim_mower_logic.rviz")]))
    ld.add_action(Node(package="mower_map", executable="mower_map_service", name="mower_map",
                       output="screen", parameters=[{"map_filename": "map.geojson"}]))
    ld.add_action(Node(package="slic3r_coverage_planner", executable="slic3r_coverage_planner",
                       name="slic3r_coverage_planner", output="screen"))
    ld.add_action(Node(
        package="mower_logic", executable="mower_logic", name="mower_logic", output="screen",
        remappings=[("xbot_positioning/odom_3d_out", "/mower/odom")],
        parameters=[{
            "ignore_gps_errors": True, "gps_wait_time": 0,
            "automatic_mode": om_env.defaulted("OM_AUTOMATIC_MODE", "0"),
            "docking_distance": om_env.required("OM_DOCKING_DISTANCE"),
            "undock_distance": om_env.required("OM_UNDOCK_DISTANCE"),
            "tool_width": om_env.required("OM_TOOL_WIDTH"),
            "enable_mower": om_env.required("OM_ENABLE_MOWER"),
            "battery_empty_voltage": empty,
            "battery_critical_voltage": critical if critical != "" else empty,
            "battery_full_voltage": om_env.required("OM_BATTERY_FULL_VOLTAGE"),
            "outline_count": om_env.required("OM_OUTLINE_COUNT"),
            "outline_overlap_count": om_env.defaulted("OM_OUTLINE_OVERLAP_COUNT", "0"),
            "outline_offset": om_env.required("OM_OUTLINE_OFFSET"),
            "mow_angle_offset": om_env.defaulted("OM_MOWING_ANGLE_OFFSET", "0"),
            "mow_angle_offset_is_absolute": om_env.defaulted("OM_MOWING_ANGLE_OFFSET_IS_ABSOLUTE", "False"),
            "mow_angle_increment": om_env.defaulted("OM_MOWING_ANGLE_INCREMENT", "0"),
            "motor_hot_temperature": om_env.required("OM_MOWING_MOTOR_TEMP_HIGH"),
            "motor_cold_temperature": om_env.required("OM_MOWING_MOTOR_TEMP_LOW"),
            "rain_mode": om_env.defaulted("OM_RAIN_MODE", "0"),
            "rain_delay_minutes": om_env.defaulted("OM_RAIN_DELAY_MINUTES", "30"),
            "rain_check_seconds": om_env.defaulted("OM_RAIN_CHECK_SECONDS", "20"),
        }]))
    ld.add_action(Node(package="twist_mux", executable="twist_mux", name="twist_mux",
                       output="screen", remappings=[("cmd_vel_out", "/cmd_vel")],
                       parameters=[os.path.join(PARAMS_DIR, "twist_mux_topics.yaml")]))
    ld.add_action(Node(
        package="xbot_monitoring", executable="xbot_monitoring", name="xbot_monitoring",
        output="screen", respawn=False,
        parameters=[{
            "external_mqtt_enable": om_env.defaulted("OM_MQTT_ENABLE", "False"),
            "external_mqtt_hostname": om_env.optional("OM_MQTT_HOSTNAME"),
            "external_mqtt_port": om_env.optional("OM_MQTT_PORT"),
            "external_mqtt_username": om_env.optional("OM_MQTT_USER"),
            "external_mqtt_password": om_env.optional("OM_MQTT_PASSWORD"),
            "external_mqtt_topic_prefix": om_env.optional("OM_MQTT_TOPIC_PREFIX"),
        }],
        remappings=[("xbot_monitoring/remote_cmd_vel", "/joy_vel")]))
    ld.add_action(Node(package="xbot_remote", executable="xbot_remote", name="xbot_remote",
                       output="screen", respawn=True, respawn_delay=10.0,
                       remappings=[("xbot_remote/cmd_vel", "/joy_vel")]))
    ld.add_action(Node(package="mower_logic", executable="monitoring", name="monitoring",
                       output="log", respawn=True, respawn_delay=10.0))
    if om_env.defaulted("OM_HEATMAP_SENSOR_IDS", "UNSET") != "UNSET":
        ld.add_action(Node(package="xbot_monitoring", executable="heatmap_generator",
                           name="heatmap_generator", output="screen", respawn=True,
                           respawn_delay=10.0,
                           parameters=[{"sensor_ids": om_env.optional("OM_HEATMAP_SENSOR_IDS")}]))
    om_env.dump_audit()
    return ld
