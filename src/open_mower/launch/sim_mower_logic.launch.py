"""`launch/sim_mower_logic.launch` in ROS 2 Python launch — same nodes, same names, typed.

Transcribed from the XML with two deliberate differences, both inherited from the product entry
(`open_mower.launch.py`) so the two entries do not hand one node two different shapes:

* **The environment values are converted here, not handed through as text.** This is the entry a
  simulation start takes, and `mower_logic` is the same behaviour server with the same declaration
  tables; text here meant INTEGER and BOOLEAN parameters arrived as strings from this file while
  arriving typed from the product entry. Each read keeps the roslaunch form the XML had.
* **The `battery_critical_voltage` fallback in the XML (`battery_empty_voltage if
  battery_critical_voltage=='' else battery_critical_voltage`) is reproduced explicitly**, then
  converted: an empty optional must not become a parameter of 0, and it must not become an empty
  string on a DOUBLE either.

One supplied name is not declared by the node — `battery_critical_voltage` is in no table of
`MowerLogicConfig.h`. It is kept as the XML supplies it and reported, not deleted here.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env
import heatmap_archive
from om_env import LAUNCH_DIR, PARAMS_DIR, RVIZ_DIR


def _include(name):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, "include", name)))


def _include_package(package, name):
    """An include that lives in ANOTHER package's share directory.

    The ROS 1 form was `$(find <package>)/launch/<name>`; the ROS 2 equivalent of `$(find)` is
    the ament index lookup, not a path relative to this file.
    """
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory(package), "launch", name)))


def generate_launch_description():
    ld = LaunchDescription()
    # F4 (LAUNCH-PARITY): this is the XML's first include (`sim_mower_logic.launch:6`), the
    # simulated board. The port dropped it, which left a "sim" entry that started a navigation
    # stack, a gamepad and a planner with nothing pretending to be a mower on the other end.
    ld.add_action(_include_package("mower_simulation", "_mower_simulation.launch.py"))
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
    # Same dictionaries, same names in the same order as the XML, and the same typed readers the
    # product entry uses. The node declares each of these INTEGER / DOUBLE / BOOLEAN / STRING in
    # `MowerLogicConfig.h`, and a ROS 2 parameter is typed on the way in: text here became a STRING
    # parameter, which is what `readConfig`'s per-parameter WARN and its `rejected` list are for.
    # Nothing is dropped: this entry has no `optional` read behind a typed parameter, so the
    # `UNSET` marker cannot reach it and no `drop_unset` is needed (see `om_env.drop_unset`).
    logic = {
        # Typed literals, not text. The XML wrote `true` and `0` and the parameter server inferred
        # bool and double; a bare `0` handed to a DOUBLE is refused by `rclcpp` on the way in, which
        # is the same defect pointing the other way that the product entry fixed.
        "ignore_gps_errors": True, "gps_wait_time": 0.0,
        "automatic_mode": om_env.integer(
            "automatic_mode", om_env.defaulted("OM_AUTOMATIC_MODE", "0")),
        "docking_distance": om_env.floating(
            "docking_distance", om_env.required("OM_DOCKING_DISTANCE")),
        "undock_distance": om_env.floating(
            "undock_distance", om_env.required("OM_UNDOCK_DISTANCE")),
        "tool_width": om_env.floating(
            "tool_width", om_env.required("OM_TOOL_WIDTH")),
        "enable_mower": om_env.boolean(
            "enable_mower", om_env.required("OM_ENABLE_MOWER")),
        "battery_empty_voltage": om_env.floating("battery_empty_voltage", empty),
        # The XML's fallback, reproduced before the conversion rather than after it: the empty
        # optional takes the empty-voltage value, exactly as the `eval` did. Declared by no table
        # in the node (see the module docstring) and kept as the XML supplies it.
        "battery_critical_voltage": om_env.floating(
            "battery_critical_voltage", critical if critical != "" else empty),
        "battery_full_voltage": om_env.floating(
            "battery_full_voltage", om_env.required("OM_BATTERY_FULL_VOLTAGE")),
        "outline_count": om_env.integer(
            "outline_count", om_env.required("OM_OUTLINE_COUNT")),
        "outline_overlap_count": om_env.integer(
            "outline_overlap_count", om_env.defaulted("OM_OUTLINE_OVERLAP_COUNT", "0")),
        "outline_offset": om_env.floating(
            "outline_offset", om_env.required("OM_OUTLINE_OFFSET")),
        "mow_angle_offset": om_env.floating(
            "mow_angle_offset", om_env.defaulted("OM_MOWING_ANGLE_OFFSET", "0")),
        "mow_angle_offset_is_absolute": om_env.boolean(
            "mow_angle_offset_is_absolute", om_env.defaulted("OM_MOWING_ANGLE_OFFSET_IS_ABSOLUTE", "False")),
        "mow_angle_increment": om_env.floating(
            "mow_angle_increment", om_env.defaulted("OM_MOWING_ANGLE_INCREMENT", "0")),
        "motor_hot_temperature": om_env.floating(
            "motor_hot_temperature", om_env.required("OM_MOWING_MOTOR_TEMP_HIGH")),
        "motor_cold_temperature": om_env.floating(
            "motor_cold_temperature", om_env.required("OM_MOWING_MOTOR_TEMP_LOW")),
        "rain_mode": om_env.integer(
            "rain_mode", om_env.defaulted("OM_RAIN_MODE", "0")),
        "rain_delay_minutes": om_env.integer(
            "rain_delay_minutes", om_env.defaulted("OM_RAIN_DELAY_MINUTES", "30")),
        "rain_check_seconds": om_env.integer(
            "rain_check_seconds", om_env.defaulted("OM_RAIN_CHECK_SECONDS", "20")),
    }
    ld.add_action(Node(
        package="mower_logic", executable="mower_logic", name="mower_logic", output="screen",
        remappings=[("xbot_positioning/odom_3d_out", "/mower/odom")],
        parameters=[logic]))
    ld.add_action(Node(package="twist_mux", executable="twist_mux", name="twist_mux",
                       output="screen", remappings=[("cmd_vel_out", "/cmd_vel")],
                       parameters=[os.path.join(PARAMS_DIR, "twist_mux_topics.yaml")]))
    ld.add_action(Node(
        package="xbot_monitoring", executable="xbot_monitoring", name="xbot_monitoring",
        output="screen", respawn=False,
        parameters=[{
            # BOOLEAN in the node (`xbot_monitoring.cpp` declares `external_mqtt_enable` false and
            # reads it as a bool), so it is converted rather than handed as text — same reader the
            # product entry uses, which is the point: one node, one spelling set, both entries.
            "external_mqtt_enable": om_env.boolean(
                "external_mqtt_enable", om_env.defaulted("OM_MQTT_ENABLE", "False")),
            # Left as text on purpose, exactly as in the product entry: each of these five is
            # declared STRING by the merged node (`external_mqtt_port` is `std::string("1883")`,
            # read with `readStringParameter`), so the text *is* the declared type and converting
            # the port would introduce a type error the node does not have.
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
        # Same plumbing as open_mower.launch.py (task-117): rotate the previous boot's fixed-name
        # heatmap outputs aside, or Jazzy's rosbag2 refuses the writer and the archive on disk
        # never refreshes. Rationale and era citation: heatmap_archive.py.
        ld.add_action(heatmap_archive.rotation_action(om_env.optional("OM_HEATMAP_SENSOR_IDS")))
        ld.add_action(Node(package="xbot_monitoring", executable="heatmap_generator",
                           name="heatmap_generator", output="screen", respawn=True,
                           respawn_delay=10.0,
                           parameters=[{"sensor_ids": om_env.optional("OM_HEATMAP_SENSOR_IDS")}]))
    om_env.dump_audit()
    return ld
