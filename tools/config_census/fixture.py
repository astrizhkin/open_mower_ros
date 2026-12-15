#!/usr/bin/env python3
"""THE pinned config-census fixture: per-file parameter NAME SETS plus a per-file
migration state. One source of truth - `census.py` and `plain_reads.py` both import this
file and neither carries its own copy of the numbers.

RULING: team/epic/epic-1-ros2/plan.md §11.7 (architect, 2026-12-03, task-154). It is not
re-decided here. The old fixture pinned bare counts and one total; **a count can only
fall as ports land, and a rename hides inside a constant total** - drop one name, add
one, the total is unchanged and the check stays green. So the assertion is now:

  * the set of files DISCOVERED from `generate_dynamic_reconfigure_options()` blocks
    equals the set pinned `live-dr` (both directions), and
  * every `live-dr` or `migrated` file still exists and still parses to its pinned
    NAME SET, and
  * totals are reported figures, never assertions.

STATES
  live-dr   still wired into a generate_dynamic_reconfigure_options() block.
  migrated  the codegen block was removed by a named port. The .cfg stays in the tree as
            the RECORD of the parameter set and is still censused - by this file's list,
            not by discovery. `"port"` names the port, so the removal is attributable.
  absent    the package is not on this branch: the file must NOT exist.

HOW A PORT USES THIS: in the same commit that removes a codegen block, flip that file's
`"state"` to "migrated" and name the port in `"port"`. Nothing else moves. If you delete
a .cfg, delete its entry - that is a deliberate act, and `census.py --expect` will tell
you the file is gone before you decide it.

If the tree disagrees with this table, the TREE is reported. Changing a name set or a
state is a deliberate act that must be justified in a commit message.

The name sets below were produced from the tree at ros2_dev @ b422162 and cross-checked
against the previously pinned census.json: all 7 files parse to name sets IDENTICAL to
the ones already pinned (35/7/3/14/6/61/8 = 134). The record did not move; only the live
surface did (4 files, 88 parameters). **Those counts are dated at b422162 and describe
that one cross-check - they are not the current tree, and the current figures are the ones
the tool prints.**

**This file is the source of truth; `census.json` is a generated copy of it.** After any
change here, regenerate the artifact:

    python3 tools/config_census/census.py --json tools/config_census/census.json

`census.py --expect` compares the committed artifact against what it generates now and
exits **1** naming the file (task-227), so a stale `census.json` cannot sit beside a
changed fixture unnoticed. That gap is how `RangeSensorLayer.cfg` stayed `live-dr` in the
artifact after this file said `migrated`: commit `2b96c25` (branch `ros2_dev`, merged at
`9f18765`) changed the fixture and the instrument and never regenerated the file, and
nothing compared the two.

CITATION RULE, learned the hard way: a commit cited here must be reachable from a branch at
the moment it is written, with the branch named beside it. This file used to cite `773ce71`
(dead: reachable from no branch after a re-anchor - a reader cloning the integration branch
finds no such commit); its live twin, mapped with `git patch-id --stable`, is `2b96c25`.
The full dead-to-live map is in README.md.
"""

LIVE_DR = "live-dr"
MIGRATED = "migrated"
ABSENT = "absent"
STATES = (LIVE_DR, MIGRATED, ABSENT)

# state of the fixture as pinned: 0 live-dr, 6 migrated, 0 absent (6 files).
# (The line before task-137 read "2 live-dr, 5 migrated, 0 absent" and had gone stale at
# the task-193 flip, which left 1/6/0 — fixed while the entry set moved; the census
# output, not this line, is the authority.)
# Counted from fixture.FILES, not carried by hand — census.json's totals_reported
# block is the same three numbers, produced by census.py from this file.
FILES = {
    "src/mower_logic/cfg/MowerLogic.cfg": {
        "state": MIGRATED,
        "port": (
            "task-278 - mower_logic ported to ament_cmake / rclcpp "
            "(branch task/278-mower-logic-ament, cut from ros2_dev @ 0d0a23d). The codegen "
            "block is gone because dynamic_reconfigure has no Jazzy release; the live "
            "declarations are mower_logic::declareParameters() over the binding tables in "
            "include/mower_logic/MowerLogicConfig.h, which carry the same 61 names, types "
            "and defaults as this file. The file stays in the tree as the record those "
            "tables are checked against; it is no longer fed to a generator."
        ),
        "names": [
            "add_fake_obstacle", "automatic_mode", "battery_empty_voltage", "battery_full_voltage",
            "battery_low_soc", "battery_low_voltage", "battery_shutdown_soc",
            "battery_shutdown_voltage", "charge_max_battery_temperature", "charge_max_current",
            "charge_min_battery_temperature", "charge_start_soc", "charge_start_voltage",
            "charge_stop_balancer_temperature", "charge_stop_current", "charge_stop_soc",
            "charge_stop_voltage", "charger_max_voltage", "charger_min_voltage",
            "dock_station_at_home", "docking_approach_distance", "docking_distance",
            "docking_extra_time", "docking_redock", "docking_retry_count", "emergency_input_config",
            "enable_mower", "gps_timeout", "gps_wait_time", "ignore_gps_errors",
            "manual_pause_mowing", "max_first_point_attempts", "max_first_point_trim_attempts",
            "max_position_accuracy", "motor_cold_temperature", "motor_hot_temperature",
            "mow_angle_increment", "mow_angle_offset", "mow_angle_offset_is_absolute",
            "mower_power", "mower_power_max", "outline_count", "outline_offset",
            "outline_overlap_count", "perimeter_dry_run", "perimeter_signal", "rain_check_seconds",
            "rain_delay_minutes", "rain_mode", "sensor_behavior", "tool_width", "undock_angle",
            "undock_angled_distance", "undock_distance", "undock_fixed_angle", "undock_use_curve",
            "uss_input_config", "wheel_motor_overload_power_long",
            "wheel_motor_overload_power_short", "wheel_motor_phase_resistance",
            "wheel_motor_thermal_enabled",
        ],
    },
    "src/lib/ftc_local_planner/cfg/FTCPlanner.cfg": {
        "state": MIGRATED,
        "port": (
            "M4.1 / task-37 - FTCPlanner re-parented onto nav2_core::Controller "
            "(194fa9a, merged into ros2_dev at c8334c2). The codegen block is gone "
            "because dynamic_reconfigure has no Jazzy release; the live declarations "
            "are FTCPlanner::declare_parameters() (plan §4b)."
        ),
        "names": [
            "acceleration", "check_obstacles", "debug_obstacle", "debug_pid", "forward_only",
            "goal_timeout", "kd_ang", "kd_lat", "kd_lon", "ki_ang", "ki_ang_max", "ki_lat",
            "ki_lat_max", "ki_lon", "ki_lon_max", "kp_ang", "kp_lat", "kp_lon", "max_cmd_vel_ang",
            "max_cmd_vel_speed", "max_follow_distance", "max_goal_angle_error",
            "max_goal_distance_error", "obstacle_footprint", "obstacle_lookahead",
            "oscillation_omega_eps", "oscillation_recovery", "oscillation_recovery_min_duration",
            "oscillation_v_eps", "restore_defaults", "speed_angular", "speed_fast",
            "speed_fast_threshold", "speed_fast_threshold_angle", "speed_slow",
        ],
    },
    "src/lib/navigation_layers/range_sensor_layer/cfg/RangeSensorLayer.cfg": {
        "state": MIGRATED,
        "port": (
            "task-193 - range_sensor_layer ported to nav2 1.3.14's "
            "nav2_costmap_2d::Layer (branch task/193-costmap-layer-port, cut from "
            "ros2_dev @ e4ece25). The codegen block is gone because dynamic_reconfigure "
            "has no Jazzy release; the live declarations are "
            "RangeSensorLayer::onInitialize()'s declareBounded()/declarePlain() calls, "
            "which carry the same 14 names and the tuned defaults the .cfg comments "
            "record (plan §4b, §11.4)."
        ),
        "names": [
            "clear_on_max_reading", "clear_threshold", "delta_slope", "enabled", "gamma_exp",
            "gamma_exp_clear", "inflate_cone", "mark_threshold", "min_obstacle_thickness",
            "no_readings_timeout", "obstacle_center_offset", "phi", "pixel_decay", "use_decay",
        ],
    },
    "src/mower_simulation/cfg/MowerSimulation.cfg": {
        "state": MIGRATED,
        "port": (
            "M2.3 - the simulation comms node is not built on this branch (876b27b); "
            "it ran a dynamic_reconfigure SERVER, which has no Jazzy release."
        ),
        "names": [
            "battery_voltage", "emergency_stop", "is_charging", "mower_error", "mower_running",
            "rain", "temperature_mower", "wheels_stalled",
        ],
    },
    "src/lib/hoverboard-driver/config/Hoverboard.cfg": {
        "state": MIGRATED,
        "port": (
            "task-77 (H5) - hoverboard_driver carved to a msgs-only ament package: the "
            "generate_dynamic_reconfigure_options() block went with the catkin node build; "
            "the .cfg stays in the tree as the record of the 7 names"
        ),
        "names": [
            "antiwindup", "d", "f", "i", "i_clamp_max", "i_clamp_min", "p",
        ],
    },
    # DELETED ENTRY (task-137, 2026-12-15): social_navigation_layers/cfg/ProxemicLayer.cfg
    # (6 names: amplitude covariance cutoff enabled factor keep_time). The package was
    # DELETED by owner ruling 2026-12-15 ("just delete social_navigation_layers for now"),
    # not ported — so the docstring's deletion rule applies (delete the entry), not the
    # port rule (flip to migrated). The red that preceded the deletion is recorded at
    # team/epic/epic-1-ros2/acceptance/T137/raw/10-census-red-before-entry-removal.txt.
    # Name set and .cfg bytes: git history (package present through 604a2da) plus the
    # archived revival reference at team/epic/epic-1-ros2/acceptance/T137/port-reference/.
    "src/lib/navigation_layers/contact_sensor_layer/cfg/ContactSensorLayer.cfg": {
        "state": MIGRATED,
        "port": (
            "M2.3 - the codegen block was REMOVED, not commented out (d8ffe36), "
            "when contact_sensor_layer still built its interfaces only. Each clause "
            "names its tree: at ros2_dev @ 1c25110 the package is interfaces-only "
            "and the layer is not loaded on Jazzy; from 2b96c25 (task-193, merged "
            "into ros2_dev at 9f18765) it is a built nav2_costmap_2d::Layer "
            "plugin, loaded and initialised in task-193's bring-up runs, and the three "
            "names below are declared by ContactSensorLayer::onInitialize() instead. "
            "dynamic_reconfigure has no Jazzy release either way, so the .cfg stays "
            "in the tree as the record."
        ),
        "names": [
            "enabled", "obstacle_forward_offset", "obstacle_radius",
        ],
    },
}


def files():
    return sorted(FILES)


def state(relpath):
    return FILES[relpath]["state"]


def port(relpath):
    return FILES[relpath].get("port")


def names(relpath):
    """The pinned parameter NAME SET for one .cfg."""
    return frozenset(FILES[relpath]["names"])


def by_state(value):
    return sorted(f for f in FILES if FILES[f]["state"] == value)


def selfcheck():
    """The fixture must be well-formed before it is allowed to certify anything.

    A malformed pin that silently asserts nothing is the false green this whole tool
    exists to avoid (TEAM.md §3: a checker that passes having examined nothing).
    Returns a list of problems; empty means the table is internally consistent.
    """
    problems = []
    for rel, rec in sorted(FILES.items()):
        st = rec.get("state")
        if st not in STATES:
            problems.append("%s: state %r is not one of %s" % (rel, st, STATES))
        if st == MIGRATED and not rec.get("port"):
            problems.append("%s: migrated without naming the port" % rel)
        if st != MIGRATED and rec.get("port"):
            problems.append("%s: port named on a %s file" % (rel, st))
        ns = rec.get("names") or []
        if not ns:
            problems.append("%s: empty name set - this file now asserts nothing" % rel)
        if len(ns) != len(set(ns)):
            problems.append("%s: duplicate names in the pinned set" % rel)
        if any(not n for n in ns):
            problems.append("%s: blank name in the pinned set" % rel)
    return problems
