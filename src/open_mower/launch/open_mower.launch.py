"""`launch/open_mower.launch` in ROS 2 Python launch — the product graph.

Every `OM_*` name in the ROS 1 file appears here with the same spelling and the same
required/defaulted/optional treatment. `team/tools/launch/env_parity.py` — in the harness area, outside
this repository — proves that against a generated baseline; it is not a claim in this comment.

Two things a reader should not mistake for a redesign:

* **Node entries name the same packages the XML named.** Several of them now build on
  this branch (`tools/PACKAGE_STATE.txt` is the authority and moves with every port; the
  base-era claim that they "are not built" went false mid-epic and is corrected here);
  the ones the image still cannot resolve are what `ros2 launch` reports as a
  `package '<name>' not found` marker — re-run at your tree and quote that marker, as
  `launch/AGENTS.md` requires. That is the honest state of a launch tree written ahead
  of its last ports — the alternative is inventing a graph nobody has built.
* **The parameter block is transcribed, not re-typed.** `mower_logic`'s ~50 parameters are
  the app-facing configuration; a typo here is a mower running on a default. The parity
  checker covers the environment names; the parameter *names* are covered by the diff
  against the XML in the acceptance page.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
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


def _gazebo_branch(context, *args, **kwargs):
    """The `gazebo:=true` posture — evaluated when the launch RUNS, not when it is built.

    Epic-3 M1 (board task-158, PLAN-v2 §1 M1, owner O-5): with the default `gazebo:=false`
    this returns `[]` and the pinned product graph is byte-unchanged — the M1 interim
    posture is gazebo-OFF lists (the flip to gazebo-ON pinned lists rides M3, PLAN-v2 §5).
    The include lives inside an OpaqueFunction handler on purpose: the pinned-list generator
    walks the launch description's `entities` and sees neither this include nor any row from
    it (a visible conditional include would either add rows — moving the five pinned lists,
    which M1 forbids — or trip the generator's named missing-include refusal, since
    `sensors.launch.py` is not under THIS package's launch dir).

    Guard, in the tree's one guard doctrine (the om_env.py table): a launch-argument text
    goes through `om_env.truthy()`, the single comparison point — never an inline `in (...)`
    and never bare Python truth (the deployment's literal `False` is a non-empty string).
    A hardware profile that asks for the sim graph is REFUSED by name, before any node of
    the graph is started: `OM_HW_SIMULATION` is the profile switch, also read through
    `om_env` — `flag()` is `truthy(defaulted(...))`, the spelling for a defaulted guard
    name; it is the same switch line 47+ of this file already branches on.
    """
    gazebo = perform_substitutions(
        context, normalize_to_list_of_substitutions(LaunchConfiguration("gazebo")))
    if not om_env.truthy(gazebo):
        return []
    if not om_env.flag("OM_HW_SIMULATION"):
        sys.stderr.write(
            "[open_mower launch] gazebo:=true REFUSED: this is a hardware profile — "
            "OM_HW_SIMULATION is not true (guard name: gazebo-on-hardware-profile; "
            "the sim graph would replace the comms profile it was not started for). "
            "Set the profile (striga.env / OM_HW_SIMULATION) deliberately, do not pass "
            "gazebo:=true to a mower.\n")
        sys.stderr.flush()
        raise SystemExit("gazebo-on-hardware-profile: gazebo:=true requires OM_HW_SIMULATION true")
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory("mower_gazebo")
    # task-168 (owner order 2026-12-28 verbatim: 'in gazebo:=true start also a gazebo sim
    # with args: gz sim -v4 --render-engine-gui ogre'): the `gui` pass-through lands on the
    # include. Default FALSE keeps the pinned headless posture byte-unchanged — the client
    # is an ExecuteProcess (not-nodes class, no list row; GUI-VIEWING Kit D is the owner's
    # window posture: ogre-v1, the only engine that renders on the GPU-less bench). X11
    # dependency: headless the client dies with one launch ERROR line, the graph untouched
    # (measured acceptance/T168); the owner bench compose already carries DISPLAY +
    # ~/.Xauthority, where a window appears — owner-verifiable, not team-verifiable here.
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(share, "launch", "sensors.launch.py")),
        launch_arguments=[("gui", LaunchConfiguration("gui"))])]


def generate_launch_description():
    om_env.dump_audit  # noqa: B018 - the audit is dumped by the entry point, not here
    ld = LaunchDescription()

    # Epic-3 M1 (board task-158): the gazebo posture switch. Default `false` = today's pinned
    # graph, byte-for-byte; the enabled branch resolves `mower_gazebo/sensors.launch.py` (an
    # M1 placeholder that starts nothing) and refuses on a hardware profile. Placed FIRST so
    # the refusal lands before any node of the graph is started.
    ld.add_action(DeclareLaunchArgument(
        "gazebo", default_value="false",
        description="Include the mower_gazebo sensor graph. Refuses (named, before any node starts) unless OM_HW_SIMULATION is true."))
    # task-168 (owner order 2026-12-28): the GUI-client switch, consumed by the gazebo
    # branch's include ONLY (see _gazebo_branch). Default FALSE = the pinned headless
    # posture, lists byte-unchanged; true additionally starts the gz GUI client with the
    # owner's args ('gz sim -v4 --render-engine-gui ogre', engine ogre-v1 = GUI-VIEWING
    # Kit D, the only window posture proven on the GPU-less bench host). The client needs
    # DISPLAY+X11: headless its death is one launch ERROR line, the graph runs on
    # (measured, acceptance/T168); it is an ExecuteProcess — a process, not a node, no
    # pinned-list row either way.
    ld.add_action(DeclareLaunchArgument(
        "gui", default_value="false",
        description="With gazebo:=true, also start the gz GUI client (gz sim -v4 "
                    "--render-engine-gui ogre). Needs DISPLAY+X11; false keeps the QA posture."))
    ld.add_action(OpaqueFunction(function=_gazebo_branch))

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
    # `mower_map` is built on this branch, and the map service names the type each of these has to
    # arrive as, in its own readers: `map_filename` and `mode` go through `readParamString`, so the
    # environment's text IS the declared type there and no conversion is needed; the datum trio goes
    # through `readParamNumber` (`mower_map_service.cpp`), which warns `parameter 'datum_lat' is set
    # but is not a number` and falls back to its default — and with all three defaulted the node
    # prints `You need to provide datum_lat and datum_long and datum_height in order to use the
    # absolute mode` and exits 2. That is the measured production-image death, and the values behind
    # these names in the shipped env files are clean numbers, so the only thing wrong was the type
    # this launch handed. `floating` converts to a double, or stops the launch naming parameter,
    # value and declared type — including for `OM_DATUM_LAT=`, which the merged typed readers refuse
    # as an empty supplied value rather than dropping the name.
    map_params = [{"map_filename": om_env.required("OM_MAP_FILENAME"),
                   "mode": "relative" if relative else "absolute"}]
    if not relative:
        map_params[0]["datum_lat"] = om_env.floating(
            "datum_lat", om_env.required("OM_DATUM_LAT"))
        map_params[0]["datum_long"] = om_env.floating(
            "datum_long", om_env.required("OM_DATUM_LONG"))
        map_params[0]["datum_height"] = om_env.floating(
            "datum_height", om_env.required("OM_DATUM_HEIGHT"))
    ld.add_action(Node(package="mower_map", executable="mower_map_service",
                       name="map_service", output="screen", parameters=map_params))

    sim = om_env.flag("OM_HW_SIMULATION")
    # The behaviour server declares these typed — `MowerLogicConfig.h`'s own tables say INTEGER,
    # DOUBLE, BOOLEAN or STRING for every one — and a ROS 2 parameter is typed on the way in.
    # Each read keeps the roslaunch form it had (`required` / `defaulted` / `optional`, which is
    # what `env_parity.py` counts) and the typed wrapper converts the text into that declared
    # type, or stops the launch naming the parameter and the value. Handing the text through is
    # what made every one of these arrive as a string, and an integer impossible to produce.
    logic = {
        "automatic_mode": om_env.integer(
            "automatic_mode", om_env.defaulted("OM_AUTOMATIC_MODE", "0")),
        "docking_distance": om_env.floating(
            "docking_distance", om_env.required("OM_DOCKING_DISTANCE")),
        "docking_approach_distance": om_env.floating(
            "docking_approach_distance", om_env.defaulted("OM_DOCKING_APPROACH_DISTANCE", "1.5")),
        "docking_extra_time": om_env.floating(
            "docking_extra_time", om_env.defaulted("OM_DOCKING_EXTRA_TIME", "0")),
        "docking_retry_count": om_env.integer(
            "docking_retry_count", om_env.defaulted("OM_DOCKING_RETRY_COUNT", "4")),
        "docking_redock": om_env.boolean(
            "docking_redock", om_env.defaulted("OM_DOCKING_REDOCK", "False")),
        "undock_distance": om_env.floating(
            "undock_distance", om_env.required("OM_UNDOCK_DISTANCE")),
        # `optional` on a name the deployment does not set answers "", which is the spelling of
        # "not supplied" — see `drop_unset` below, and `isUnsetSpelling` in the node. This is the
        # only read in the tree that opts in, and it may because this dictionary IS passed through
        # `drop_unset`. Note what opting in costs: `optional` cannot tell an unset name from
        # `OM_PERIMETER_SIGNAL=`, so both are answered with the NOTE that names the parameter and
        # the node's declared default standing — which is also what the node's own
        # `isUnsetSpelling` decides for an empty string, so the two spellings mean the same thing
        # at both ends. A name that must have a value is `required`, and refuses.
        "perimeter_signal": om_env.integer(
            "perimeter_signal", om_env.optional("OM_PERIMETER_SIGNAL"), allow_unset=True),
        "tool_width": om_env.floating(
            "tool_width", om_env.required("OM_TOOL_WIDTH")),
        "enable_mower": om_env.boolean(
            "enable_mower", om_env.required("OM_ENABLE_MOWER")),
        "battery_empty_voltage": om_env.floating(
            "battery_empty_voltage", om_env.required("OM_BATTERY_EMPTY_VOLTAGE")),
        "battery_full_voltage": om_env.floating(
            "battery_full_voltage", om_env.required("OM_BATTERY_FULL_VOLTAGE")),
        "battery_low_voltage": om_env.floating(
            "battery_low_voltage", om_env.required("OM_BATTERY_LOW_VOLTAGE")),
        "battery_low_soc": om_env.integer(
            "battery_low_soc", om_env.required("OM_BATTERY_LOW_SOC")),
        "battery_shutdown_voltage": om_env.floating(
            "battery_shutdown_voltage", om_env.required("OM_BATTERY_SHUTDOWN_VOLTAGE")),
        "battery_shutdown_soc": om_env.integer(
            "battery_shutdown_soc", om_env.required("OM_BATTERY_SHUTDOWN_SOC")),
        "charge_start_voltage": om_env.floating(
            "charge_start_voltage", om_env.required("OM_CHARGE_START_VOLTAGE")),
        "charge_start_soc": om_env.integer(
            "charge_start_soc", om_env.required("OM_CHARGE_START_SOC")),
        "charge_max_current": om_env.floating(
            "charge_max_current", om_env.required("OM_CHARGE_MAX_CURRENT")),
        "charge_stop_voltage": om_env.floating(
            "charge_stop_voltage", om_env.required("OM_CHARGE_STOP_VOLTAGE")),
        "charge_stop_soc": om_env.integer(
            "charge_stop_soc", om_env.required("OM_CHARGE_STOP_SOC")),
        "charge_stop_current": om_env.floating(
            "charge_stop_current", om_env.required("OM_CHARGE_STOP_CURRENT")),
        "charger_min_voltage": om_env.floating(
            "charger_min_voltage", om_env.required("OM_CHARGER_MIN_VOLTAGE")),
        "charger_max_voltage": om_env.floating(
            "charger_max_voltage", om_env.required("OM_CHARGER_MAX_VOLTAGE")),
        "charge_min_battery_temperature": om_env.floating(
            "charge_min_battery_temperature", om_env.required("OM_CHARGE_MIN_BATTERY_TEMPERATURE")),
        "charge_max_battery_temperature": om_env.floating(
            "charge_max_battery_temperature", om_env.required("OM_CHARGE_MAX_BATTERY_TEMPERATURE")),
        "charge_stop_balancer_temperature": om_env.floating(
            "charge_stop_balancer_temperature", om_env.required("OM_CHARGE_STOP_BALANCER_TEMPERATURE")),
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
        "mower_power_max": om_env.floating(
            "mower_power_max", om_env.defaulted("OM_MOWER_POWER_MAX", "0.5")),
        "gps_timeout": om_env.floating(
            "gps_timeout", om_env.defaulted("OM_GPS_TIMEOUT_SEC", "10.0")),
        "rain_mode": om_env.integer(
            "rain_mode", om_env.defaulted("OM_RAIN_MODE", "0")),
        "rain_delay_minutes": om_env.integer(
            "rain_delay_minutes", om_env.defaulted("OM_RAIN_DELAY_MINUTES", "30")),
        "rain_check_seconds": om_env.integer(
            "rain_check_seconds", om_env.defaulted("OM_RAIN_CHECK_SECONDS", "20")),
        "undock_angled_distance": om_env.floating(
            "undock_angled_distance", om_env.defaulted("OM_UNDOCK_ANGLED_DISTANCE", "0.0")),
        "undock_angle": om_env.floating(
            "undock_angle", om_env.defaulted("OM_UNDOCK_ANGLE", "0.0")),
        "undock_fixed_angle": om_env.boolean(
            "undock_fixed_angle", om_env.defaulted("OM_UNDOCK_FIXED_ANGLE", "True")),
        "undock_use_curve": om_env.boolean(
            "undock_use_curve", om_env.defaulted("OM_UNDOCK_USE_CURVE", "True")),
        # Declared STRING: the text *is* the declared type, so no conversion — and no refusal.
        "emergency_input_config": om_env.optional("OM_EMERGENCY_INPUT_CONFIG"),
        "uss_input_config": om_env.optional("OM_USS_INPUT_CONFIG"),
        # Supplied to this node but not declared by it: `monitoring.cpp` reads it across nodes.
        # Kept as supplied, BOOLEAN per that reader, and reported as a finding — the launch tree
        # is not the place to decide which node owns the name.
        "ignore_charging_current": om_env.boolean(
            "ignore_charging_current", om_env.defaulted("OM_IGNORE_CHARGING_CURRENT", "False")),
    }
    if sim:
        logic["ignore_gps_errors"] = True
        # DOUBLE in the node's table. A bare `0` here was an INTEGER handed to a DOUBLE, which is
        # the same defect pointing the other way: `rclcpp` refuses it on the way in.
        logic["gps_wait_time"] = 0.0
    else:
        logic["gps_wait_time"] = om_env.floating(
            "gps_wait_time", om_env.defaulted("OM_GPS_WAIT_TIME_SEC", "10.0"))
    logic = om_env.drop_unset(logic)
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
            "external_mqtt_enable": om_env.boolean(
                "external_mqtt_enable", om_env.defaulted("OM_MQTT_ENABLE", "False")),
            "external_mqtt_hostname": om_env.optional("OM_MQTT_HOSTNAME"),
            # Left as text on purpose, and the reason is the node's own declaration, not its absence:
            # `xbot_monitoring.cpp` declares `external_mqtt_port` with a `std::string` default
            # ("1883") and reads it as a string, so text is the declared type here and converting it
            # would introduce a type error the node does not have. What is wrong is the shipped
            # `striga.env` value: `OM_MQTT_PORT="11883"`, and `docker run --env-file` keeps the
            # quotes, so the node is handed `"11883"` including the quote characters. The fix is the
            # quoting in the env file, not this line — and it belongs to the owner's file, which this
            # task does not edit.
            "external_mqtt_port": om_env.optional("OM_MQTT_PORT"),
            "external_mqtt_username": om_env.optional("OM_MQTT_USER"),
            "external_mqtt_password": om_env.optional("OM_MQTT_PASSWORD"),
            "external_mqtt_topic_prefix": om_env.optional("OM_MQTT_TOPIC_PREFIX"),
            "publish_json": om_env.boolean(
                "publish_json", om_env.defaulted("OM_MQTT_PUBLISH_JSON", "False")),
            "software_version": om_env.optional("OM_SOFTWARE_VERSION"),
            # task-93 owner rule: E3KV scheduling is for the radio bridge, and the bridge only
            # exists on the split-radio hardware path. Derivation per the owner's design:
            #   simulation                     -> false (the node attempts nothing, no WARN spam)
            #   hardware, OM_RADIO_MODE=split  -> true  (the joined pair per acceptance/H6)
            #   hardware, direct radio         -> false (no radio_bridge in the graph)
            # `sim` is the same om_env.flag() the include pair above reads — flag() goes through
            # truthy(), the tree's one deployment-string comparison (om_env.py: do not re-decide
            # it at a call site). `optional` per the owner's spelling: unlike include/_gps this
            # read must NOT hard-require the name on the sim path, where _gps is never included.
            # The node default stays true (hardware unchanged); this line is what turns it off.
            "e3kv_enabled": (not sim) and (om_env.optional("OM_RADIO_MODE") == "split"),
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
