# mower_logic

**Tier: contract.** This package decides what the robot does, and its topics, service names and
`dynamic_reconfigure` config are consumed by four other packages. Treat everything in the tables below
as a public interface: renaming one is a breaking change that needs the owner.

Purpose: `mower_logic` is the behaviour state machine of the mower — it owns the only decision loop that
moves the robot, and it turns raw position/status/GPS data into `IDLE`, `MOWING`, `DOCKING` and friends.
It publishes one motion topic (`/logic_vel`) and one status topic (`mower_logic/current_state`);
everything the app, the low-level board and the dashboard know about the robot's intent comes from those
two.

Names in the text are repo-relative (`src/<package>/…`); the links resolve relative to this file.
Main node: [`src/mower_logic/mower_logic.cpp`](src/mower_logic/mower_logic.cpp),
behaviours in [`src/mower_logic/behaviors/`](src/mower_logic/behaviors).

---

## The fact everything else rests on: actions go to the *current* behaviour

An incoming action is **not** looked up in a global table. It is handed to whatever behaviour is running
right now:

- `xbot/action` (plain string) → [`mower_logic.cpp:1025`](src/mower_logic/mower_logic.cpp#L1025)
  → `actionReceived` ([`:889`](src/mower_logic/mower_logic.cpp#L889)) →
  `currentBehavior->handle_action(action->data)` ([`:901-903`](src/mower_logic/mower_logic.cpp#L901)).
- `xbot/action_ext` (`xbot_msgs/ActionData`, carries `parameters`) →
  [`:1026`](src/mower_logic/mower_logic.cpp#L1026) → `actionExtReceived`
  ([`:906`](src/mower_logic/mower_logic.cpp#L906)) →
  `currentBehavior->handle_action(action->action_id, action->parameters)`
  ([`:918-920`](src/mower_logic/mower_logic.cpp#L918)).

Two ids are handled **before** dispatch, regardless of the running behaviour:
`mower_logic/reset_emergency` ([`:907-911`](src/mower_logic/mower_logic.cpp#L907)) and
`mower_logic/new_map` ([`:913-916`](src/mower_logic/mower_logic.cpp#L913)). Everything
else is silently dropped if it does not match the current behaviour's own
`handle_action` — there is no error, no nack, no log line saying "unknown action".

**Consequence for any external controller (the app, `botctrl`): publish an action only when
`mower_logic/current_state` reports `state_name == "IDLE"`, or it is a no-op.**
`mower_logic:idle/start_mowing` is handled only by `IdleBehavior`
([`IdleBehavior.cpp:204-209`](src/mower_logic/behaviors/IdleBehavior.cpp#L204)); sent
during `MOWING` it matches nothing in `MowingBehavior::handle_action` and disappears. That is why the
T1 command path waits for `IDLE` first, and it is the single most important thing to get right when
automating this robot.

The behaviour pointer is a single global, `currentBehavior`, initialised to
`&IdleBehavior::INSTANCE` ([`mower_logic.cpp:102`](src/mower_logic/mower_logic.cpp#L102))
and swapped in the main loop: `start()` → `execute()` → `exit()` → assign the returned pointer
([`:1211-1221`](src/mower_logic/mower_logic.cpp#L1211)). `execute()` blocks for the whole
behaviour; a behaviour returns the *next* one (or itself). If it ever returns `nullptr` while `ros::ok()`
is still true, the node logs `null behavior - emergency mode`, latches an emergency and spins at 1 Hz
([`:1222-1232`](src/mower_logic/mower_logic.cpp#L1222)).

---

## Executables

| Target | Source | What it is | Started by |
|---|---|---|---|
| `mower_logic` | `src/mower_logic/mower_logic.cpp` | the behaviour machine + safety supervisor | `src/open_mower/launch/open_mower.launch:23`, `launch/sim_mower_logic.launch` |
| `monitoring` | `src/monitoring/monitoring.cpp` | translates ROS status into `xbot_monitoring/*` for the app, and re-publishes the `/mower_logic` config it **polls** as the latched sensor limits — the read is a fetch-and-cache round, [PORT-NOTES.md §4](PORT-NOTES.md) | the `monitoring` entry in `launch/ros2/open_mower.launch.py` (`respawn=True`, `respawn_delay=10.0`) |
| `mag_calibration` | `src/mag_calibration/mag_calibration.cpp` | manual helper: subscribes `imu/mag` (`:73`), prints `export OM_MAG_BIAS_X/Y/Z` (`:85-87`) | never launched; run by hand |

Declared in `CMakeLists.txt:168` (`mower_logic`), `:191` (`mag_calibration`), `:195` (`monitoring`).
`mower_logic` also generates the `dynamic_reconfigure` config (`CMakeLists.txt:106`) and one message,
`msg/CheckPoint.msg`.

---

## Behaviours

`Behavior` is the base class: `enter()` once, `execute()` blocking, `exit()` once, `reset()` to clear
internal state, `abort()` to ask for a stop
([`Behavior.h:144-184`](src/mower_logic/behaviors/Behavior.h#L144)).
`needs_gps()` makes the supervisor stop that behaviour when GPS goes stale; `redirect_joystick()` decides
whether `/joy_vel` is forwarded to `/logic_vel`
([`Behavior.h:186-191`](src/mower_logic/behaviors/Behavior.h#L186)).

| Class | `state_name()` | `get_state()` | `needs_gps()` | `redirect_joystick()` | action prefix |
|---|---|---|---|---|---|
| `IdleBehavior::INSTANCE` | `IDLE` | `HIGH_LEVEL_STATE_IDLE` | no | no | `mower_logic:idle` |
| `IdleBehavior::DOCKED_INSTANCE` | `IDLE` | `HIGH_LEVEL_STATE_IDLE` | no | no | `mower_logic:idle` |
| `MowingBehavior` | `MOWING`, or `PAUSED` while paused | `AUTONOMOUS` | **yes** | no | `mower_logic:mowing` |
| `DockingBehavior` | `DOCKING` | `AUTONOMOUS` | only while approaching (`inApproachMode`) | no | `mower_logic:docking` |
| `UndockingBehavior::INSTANCE` / `RETRY_INSTANCE` | `UNDOCKING` | `AUTONOMOUS` | `gpsRequired` | no | `mower_logic:undocking` |
| `PerimeterSearch/Docking/Undocking/MoveToGps` | `DOCKING` / `UNDOCKING` | `AUTONOMOUS` | no | no | none |
| `ManualBehavior` | `MANUAL` | `MANUAL` | no | **yes** | `mower_logic:manual_mode` |
| `AreaRecordingBehavior` | `AREA_RECORDING` | `MANUAL` | no | **yes** | `mower_logic:area_recording` |
| `DebugBehavior` | `DEBUG` | `AUTONOMOUS` | `gpsRequired` | no | `mower_logic:behavior` |

Sources: `IDLE` [`IdleBehavior.cpp:40-42,188-190`](src/mower_logic/behaviors/IdleBehavior.cpp#L40);
the two instances [`:37-38`](src/mower_logic/behaviors/IdleBehavior.cpp#L37);
`MOWING`/`PAUSED` [`MowingBehavior.cpp:54-59`](src/mower_logic/behaviors/MowingBehavior.cpp#L54)
and `needs_gps` [`:156-158`](src/mower_logic/behaviors/MowingBehavior.cpp#L156);
`DOCKING` [`DockingBehavior.cpp:229-231,315-318`](src/mower_logic/behaviors/DockingBehavior.cpp#L229);
`UNDOCKING` [`UndockingBehavior.cpp:37-39`](src/mower_logic/behaviors/UndockingBehavior.cpp#L37);
perimeter names [`PerimeterDocking.cpp:78,144,219,370`](src/mower_logic/behaviors/PerimeterDocking.cpp#L78);
`MANUAL` [`ManualBehavior.cpp:12-14,67-73`](src/mower_logic/behaviors/ManualBehavior.cpp#L12);
`AREA_RECORDING` [`AreaRecordingBehavior.cpp:33-35,447-453`](src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L33);
`DEBUG` [`DebugBehavior.cpp:33-35,233,270-277`](src/mower_logic/behaviors/DebugBehavior.cpp#L33).

What each one actually does, in one line each:

- **`IDLE`** — the resting state. Calls `mower_map_service/get_mowing_areas` and
  `get_docking_point`; if either fails it hands over to `AREA_RECORDING`
  ([`IdleBehavior.cpp:44-57`](src/mower_logic/behaviors/IdleBehavior.cpp#L44)). Otherwise
  it loops at 25 Hz with the blade off and `stopMoving("idle")`
  ([`:65-68`](src/mower_logic/behaviors/IdleBehavior.cpp#L65)) and turns GPS **off**
  ([`:59`](src/mower_logic/behaviors/IdleBehavior.cpp#L59)). It leaves when
  `automatic_mode`/a semiautomatic task says go *and* the battery/motor/rain gates pass
  ([`:80-87`](src/mower_logic/behaviors/IdleBehavior.cpp#L80)), or when something set
  `manual_start_mowing` / `next_desired_mode`. If the robot is sitting on the charger
  (`v_charge > charger_min_voltage`) it first snaps its pose to the docking point and undocks
  ([`:93-100`](src/mower_logic/behaviors/IdleBehavior.cpp#L93)); if it is already out, it
  goes straight to `MOWING` ([`:102-104`](src/mower_logic/behaviors/IdleBehavior.cpp#L102)).
- **`MOWING`** — plans and drives one mowing area at a time
  ([`MowingBehavior.cpp:81-104`](src/mower_logic/behaviors/MowingBehavior.cpp#L81)).
  Coverage comes from `slic3r_coverage_planner/plan_path`; the angle is auto-detected from the area's
  first long edge ([`:182-194`](src/mower_logic/behaviors/MowingBehavior.cpp#L182)) then
  refined by trying every 0.1 rad and picking the plan with the least total rotation
  ([`:227-242`](src/mower_logic/behaviors/MowingBehavior.cpp#L227)). Each path segment is
  sent to `/move_base_flex/exe_path` with controller `FTCPlanner`, 5° / 0.2 m tolerance
  ([`:529-532`](src/mower_logic/behaviors/MowingBehavior.cpp#L529)). The blade is enabled
  only once the robot is on the mow segment, not on the way to it
  ([`:519-520`](src/mower_logic/behaviors/MowingBehavior.cpp#L519)). When the area list is
  exhausted or planning fails, it goes to `DOCKING`
  ([`:91`](src/mower_logic/behaviors/MowingBehavior.cpp#L91),
  [`:112`](src/mower_logic/behaviors/MowingBehavior.cpp#L112)).
- **`DOCKING`** — if `v_charge` already says we're on the charger it skips straight to
  `IDLE (docked)` ([`DockingBehavior.cpp:235-239`](src/mower_logic/behaviors/DockingBehavior.cpp#L235)).
  Otherwise: wait for good GPS ([`:241-244`](src/mower_logic/behaviors/DockingBehavior.cpp#L241)),
  drive to a point `docking_approach_distance` behind the dock, then creep along a 10-points-per-metre
  line at 1° / 0.1 m ([`:94-134`](src/mower_logic/behaviors/DockingBehavior.cpp#L94)),
  then switch GPS **off** ([`:266`](src/mower_logic/behaviors/DockingBehavior.cpp#L266))
  and drive `docking_distance` straight in
  ([`:150`](src/mower_logic/behaviors/DockingBehavior.cpp#L150)). Failures retry up to
  `docking_retry_count`, and a failed *final* approach retries via `UNDOCKING` first
  ([`:246-285`](src/mower_logic/behaviors/DockingBehavior.cpp#L246)). Success is decided by
  the charger voltage crossing a **hard-coded 5.0 V** (`:190,204`), not by `charger_min_voltage`;
  `dock_station_at_home` (`cfg:14`) changes whether merely reaching the end pose counts as success
  (`:204-211`).
- **`UNDOCKING`** — reverse out `undock_distance` in 3 poses (the FTC planner needs ≥3
  [`:60`](src/mower_logic/behaviors/UndockingBehavior.cpp#L60)), then a second stage at
  `undock_angle` — fixed, or randomised per attempt when `undock_fixed_angle` is false
  ([`:69-83`](src/mower_logic/behaviors/UndockingBehavior.cpp#L69)) — with controller
  `DockingFTCPlanner` ([`:103`](src/mower_logic/behaviors/UndockingBehavior.cpp#L103)).
  Then it waits for GPS and returns to whoever asked: `INSTANCE` → `MOWING`, `RETRY_INSTANCE` →
  `DOCKING` ([`:34-35,126`](src/mower_logic/behaviors/UndockingBehavior.cpp#L34)).
- **`PERIMETER_*`** — the same dock/undock done by following the perimeter wire instead of dead reckoning.
  Gated by config: the search stage runs only if `perimeter_signal != 0`
  ([`PerimeterDocking.cpp:74-75`](src/mower_logic/behaviors/PerimeterDocking.cpp#L74),
  called at [`DockingBehavior.cpp:268`](src/mower_logic/behaviors/DockingBehavior.cpp#L268));
  the perimeter undock additionally needs `undock_distance > 1.0`
  ([`PerimeterDocking.cpp:140-141`](src/mower_logic/behaviors/PerimeterDocking.cpp#L140),
  called at [`IdleBehavior.cpp:96`](src/mower_logic/behaviors/IdleBehavior.cpp#L96)). The
  sign of `perimeter_signal` picks the follow direction and its magnitude the signal number
  ([`PerimeterDocking.cpp:356-357`](src/mower_logic/behaviors/PerimeterDocking.cpp#L356)).
  Needs the wire receiver, so it is dead on the sim path.
- **`MANUAL`** — GPS on, joystick forwarded, blade toggled by actions
  ([`ManualBehavior.cpp:16-29,79-95`](src/mower_logic/behaviors/ManualBehavior.cpp#L16)).
- **`AREA_RECORDING`** — map authoring. Forwards the joystick, and is driven both by actions and by
  latched-style topics `/record_dock`, `/record_polygon`, `/record_mowing`, `/record_navigation`,
  `/record_auto_point_collecting`, `/record_collect_point`
  ([`AreaRecordingBehavior.cpp:145-156`](src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L145)).
  Writes areas through `mower_map_service`.
- **`DEBUG`** — drives an ellipse of its own choosing to exercise the planner
  ([`DebugBehavior.cpp:37-60`](src/mower_logic/behaviors/DebugBehavior.cpp#L37)); entered
  from `IDLE` via `mower_logic:idle/start_debug`.

---

## Action ids

Registered with `xbot/register_actions` (server: `src/lib/xbot_monitoring/src/xbot_monitoring.cpp:837`)
using a **prefix per behaviour**, so the id an external caller must send is
`<prefix>/<action_id>`. `handle_action` compares the **full namespaced string**, not the bare id.

| Sent id | Declared | Effect |
|---|---|---|
| `mower_logic/reset_emergency` | `mower_logic.cpp:954-960` (`e3_key 0x03E0`) | pre-dispatch: clears every emergency bit |
| `mower_logic/new_map` | `mower_logic.cpp:962-967` (`0x03E1`) | pre-dispatch: `handleNewMapAction`, only from `IDLE`/`AREA_RECORDING` and only with an RTCM 1005 fix younger than 60 s (`:865-873`); the key-table divergence around `0x03E1` is documented on the [`e3_lib` page](../lib/e3_lib/README.md) |
| `mower_logic:idle/start_mowing` | `IdleBehavior.cpp:198` (`0x0300`) | `command_start()`; optional `parameters` = comma-separated area names (`:207-209`) |
| `mower_logic:idle/start_area_recording` | `:199` (`0x0301`) | → `AREA_RECORDING` |
| `mower_logic:idle/start_manual_mode` | `:200` (`0x0302`) | → `MANUAL` |
| `mower_logic:idle/start_debug` | `:201` (`0x0303`) | → `DEBUG` |
| `mower_logic:mowing/pause`, `/continue`, `/abort_mowing`, `/skip_area`, `/skip_path` | `MowingBehavior.cpp:698-702` (`0x03C0-0x03C4`), registered `:741`, matched `:705` | pause / resume / abort / skip one area / skip one path |
| `mower_logic:docking/abort_docking` | `DockingBehavior.cpp:39` (`0x0360`) | aborts docking |
| `mower_logic:undocking/abort_undocking` | `UndockingBehavior.cpp:192` (`0x0380`) | aborts undocking |
| `mower_logic:manual_mode/start_manual_mowing`, `/stop_manual_mowing`, `/start_area_recording`, `/start_docking`, `/abort_manual` | `ManualBehavior.cpp:99-103` (`0x0320-0x0324`) | blade on/off, mode switches |
| `mower_logic:area_recording/*` (12 ids) | `AreaRecordingBehavior.cpp:504-515` (`0x0340-0x034B`) | recording control |
| `mower_logic:behavior/abort` | `DebugBehavior.cpp:267` (`0x03A0`) | stops `DEBUG` |

The node also answers the legacy service `mower_service/high_level_control`
([`mower_logic.cpp:1030`](src/mower_logic/mower_logic.cpp#L1030),
handler [`:810-862`](src/mower_logic/mower_logic.cpp#L810)) with `COMMAND_HOME` /
`COMMAND_START` / `COMMAND_S1` / `COMMAND_S2` / `COMMAND_DELETE_MAPS` / `COMMAND_NEW_MAP` /
`COMMAND_RESET_EMERGENCY`. `COMMAND_HOME` is `abort()` on the current behaviour — it does **not** mean
"drive home". `COMMAND_DELETE_MAPS` and `COMMAND_NEW_MAP` are refused unless the state is `IDLE` or
`AREA_RECORDING` ([`:836-842`](src/mower_logic/mower_logic.cpp#L836),
[`handleNewMapAction:865-869`](src/mower_logic/mower_logic.cpp#L865)).

---

## Topics and services

### Published

| Topic | Type | Rate / notes |
|---|---|---|
| `/logic_vel` | `geometry_msgs/Twist` | **the only motion output.** queue depth 1 (`:986`). Zero twist from `stopMoving()` (`:382-388`), joystick passthrough (`:928-942`). It is one of the twist-mux entries under `topics:` and the highest-priority one: `nav_vel` priority 10 / timeout 0.5 s, `antislip_vel` 50, `uss_vel` 70, `logic_vel` **100 / timeout 0.5 s** (`src/open_mower/params/twist_mux_topics.yaml`, the entries `topics.navigation` / `topics.antislip` / `topics.uss` / `topics.logic`, handed to the `name="twist_mux"` node by `launch/ros2/open_mower.launch.py`). The planner's own output arrives as `nav_vel`, so it never passes through this node — `mower_logic` overrides it by priority, not by being upstream. What the mux forwards on every entry and on its output is plain `Twist`, and that is two settings rather than a property of this node: `use_stamped` in that file plus `enable_stamped_cmd_vel` in [`params/nav2_controller_server.yaml`](../open_mower/params/nav2_controller_server.yaml) — see [the parameter-surface page](../open_mower/params/README.md) |
| `mower_logic/current_state` | `mower_msgs/HighLevelStatus` | latched, 1 Hz from `updateUI` (`:991`, `:424-459`, timer `:1199`). `state` packs the state in the low 5 bits and the sub-state at `SUBSTATE_SHIFT = 6` (`src/mower_msgs/msg/HighLevelStatus.msg:10`, `:450-451`) |
| `mower_logic/mowing_path` | `nav_msgs/Path` | advertised at `:990` and **never published** by this package; only `src/mower_utils/src/planner_test.cpp:23` publishes it |

`current_state` has five consumers: `src/mower_comms/src/mower_comms.cpp:1238`,
`src/mower_simulation/src/mower_comms_sim.cpp:413`, `src/mower_logic/src/monitoring/monitoring.cpp:315`,
`src/mower_comms/src/uss_slowdown.cpp:303`, `src/mower_comms/src/uss_slowdown_costmap.cpp:430`.
Renaming it breaks the low-level board, the sim, the app dashboard and the ultrasonic layer at once.

### Subscribed

| Topic | Type | Why |
|---|---|---|
| `/mower/status` | `mower_msgs/Status` | battery, ESCs, rain, emergency flags — the supervisor's input (`:1018`) |
| `/xbot_positioning/xb_pose` | `xbot_msgs/AbsolutePose` | position + accuracy + fusion flag (`:1020`) |
| `/xbot_positioning/odom_3d_out` | `nav_msgs/Odometry` | 3D pose; the gravity-angle tip-over check reads it (`:1021`, `:471-477`) |
| `/joy_vel` | `geometry_msgs/Twist` | forwarded to `/logic_vel` **only** when the current behaviour has `redirect_joystick()` true (`:930`); reverse flips the sign of `angular.z` (`:932-937`) |
| `/joy_mower` | `std_msgs/Float32` | manual blade power, −1…+1 → 0…1 (`:944-952`) |
| `xbot/action` | `std_msgs/String` | actions, no parameters (`:1025`) |
| `xbot/action_ext` | `xbot_msgs/ActionData` | actions with parameters (`:1026`) |
| `xbot_driver_gps/gnss_info` | `xbot_msgs/GNSSInfo` | base-station fix, required by `new_map` (`:1027`, `:870-873`) |

`ManualBehavior` and `AreaRecordingBehavior` open their own `/joy` subscriptions while active
(`ManualBehavior.cpp:39`, `AreaRecordingBehavior.cpp:145`) and close them on exit
(`ManualBehavior.cpp:48`).

### Services provided

`mower_service/high_level_control` (`:1030`) — the only one.

### Services and actions consumed

| Name | Kind | Where |
|---|---|---|
| `slic3r_coverage_planner/plan_path` | service | `:993`, used `MowingBehavior.cpp:229,246` |
| `mower_map_service/get_mowing_area`, `get_mowing_areas`, `get_docking_point`, `set_nav_point`, `clear_nav_point`, `clear_map`, `new_map` | services | `:994-997,1006,1011-1012` |
| `xbot_positioning/set_gps_state`, `xbot_positioning/set_robot_pose` | services | `:999-1000` |
| `xbot/register_actions` | service | `:1001` |
| `mower_service/mow_enabled`, `mower_service/emergency` | services | `:1003-1004` — provided by `src/mower_comms/src/mower_comms.cpp:1235-1236` and by the sim at `src/mower_simulation/src/mower_comms_sim.cpp:410-411` |
| `/move_base_flex/move_base`, `/move_base_flex/exe_path` | actions | `:1015-1016` |
| `/move_base_flex/FTCPlanner/planner_get_progress` | service | `:1008-1009`, used `MowingBehavior.cpp:312-321` |

---

## Parameters

`mower_logic` is a `dynamic_reconfigure` **server** on its private namespace
([`mower_logic.cpp:983-984`](src/mower_logic/mower_logic.cpp#L983)); the 61 parameters and
their built-in defaults are declared in
[`cfg/MowerLogic.cfg`](cfg/MowerLogic.cfg) and the launch file sets most of them from `OM_*` env vars
(`src/open_mower/launch/open_mower.launch:23-76`).

**This config is not private to this package.** Three other packages are clients of `/mower_logic`:

- `monitoring` reads it to set the sensor display limits it publishes — and the read is a poll into a
  cache, not a call at the point of use: `requestParameters()` fetches a batch, `pollParameters()`
  refreshes the cache every second, and `refreshLogicConfig()` compares it and re-publishes the latched
  `xbot_monitoring/sensors/<id>/info`. No callback in that file waits on a service: a read that waited
  added the node to a second executor and aborted the process, and `respawn` hid the abort
  ([PORT-NOTES.md §4](PORT-NOTES.md)). The fetched values land on the second or third poll tick, so the
  first latched publish carries the compiled limits; and the batch is intersected with the names
  `/mower_logic` declares, because naming one undeclared name empties the whole answer
  ([the parameter-surface page](../open_mower/params/README.md));
- `src/mower_comms/src/mower_comms.cpp:1169` reads it **and writes it back** (`:976`) — it consumes
  `sensor_behavior` (`:427`), `emergency_input_config` (`:1084-1087`), `uss_input_config` (`:1132`),
  `charge_stop_balancer_temperature` (`:943`);
- `src/lib/xbot_monitoring/src/xbot_monitoring.cpp:860` mirrors it to the app's parameter screen
  (`:316-332`).

So **adding, removing or renaming a field in `cfg/MowerLogic.cfg` is a four-package change**, and the
generated header must be rebuilt everywhere.

The parameters that change mowing behaviour, with the line that reads them:

| Parameter | Default (`cfg`) | Effect |
|---|---|---|
| `automatic_mode` | `0` Manual / `1` Semiauto / `2` Auto (`cfg:7`) | whether `IDLE` starts mowing on its own (`IdleBehavior.cpp:72-75,87`) |
| `enable_mower` | `False` (`cfg:28`) | **hard kill on the blade**: `setMowerEnabledEx` forces `enabled = false` regardless of what a behaviour asked (`mower_logic.cpp:341-344`); also gates the mow-ESC error check (`:579`) and the blade-RPM check (`:607`) |
| `mower_power_max` × `mower_power` | `0.5` × `0.75` (`cfg:62-63`) | duty cycle sent to the blade ESC (`mower_logic.cpp:346`) |
| `manual_pause_mowing` | `False` (`cfg:29`) | forces a docking request at the next safety tick (`mower_logic.cpp:741-744`); set automatically when `rain_mode == 3` (`:785-789`) |
| `battery_shutdown_voltage` / `battery_shutdown_soc` | `-1` (`cfg:37-38`) | immediate docking request (`:747-752`) |
| `battery_low_voltage` / `battery_low_soc` | `-1` (`cfg:34-35`) | docking request, evaluated on the max voltage seen over a 20 s window (`:755-765`) |
| `motor_hot_temperature` / `motor_cold_temperature` | `75` / `50` (`cfg:56-57`) | hot → dock (`:767-770`); cold is the gate that lets `IDLE` start again (`IdleBehavior.cpp:84`) |
| `rain_mode` / `rain_delay_minutes` / `rain_check_seconds` | `0` / `1` / `0` (`cfg:71-73`) | dock on rain; `2` also waits out the delay in `IDLE` (`IdleBehavior.cpp:76`); `3` disables automatic mode (`mower_logic.cpp:785-789`) |
| `charge_start_voltage` / `charge_start_soc` | `-1` (`cfg:40-41`) | `IDLE` refuses to start mowing until the battery is above these (`IdleBehavior.cpp:81-82`) |
| `charger_min_voltage` | `0` (`cfg:48`) | "am I on the dock" test — decides undock-first (`IdleBehavior.cpp:93`), skip docking (`DockingBehavior.cpp:235`) and auto-clearing an emergency while docked (`mower_logic.cpp:507-511`) |
| `docking_retry_count`, `docking_approach_distance`, `docking_distance`, `docking_extra_time`, `docking_redock` | `4` / `1.5` / `2` / `0` / `False` (`cfg:15-19`) | docking attempts and geometry (`DockingBehavior.cpp:252,276,97,150,192`; redock `IdleBehavior.cpp:116-119`) |
| `undock_distance`, `undock_angled_distance`, `undock_angle`, `undock_fixed_angle`, `undock_use_curve` | `2` / `0` / `0` / `True` / `True` (`cfg:8-12`) | undock path (`UndockingBehavior.cpp:61,86,69-83,88`) |
| `outline_count`, `outline_overlap_count`, `outline_offset`, `tool_width` | `3` / `0` / `0.0` / `0.14` (`cfg:21-23`, `cfg:27`) | passed straight to the coverage planner (`MowingBehavior.cpp:212-218`) |
| `mow_angle_offset`, `mow_angle_offset_is_absolute`, `mow_angle_increment` | `0` / `False` / `0` (`cfg:24-26`) | mowing direction; `increment` accumulates once per completed map (`:147`) and is folded into the offset (`:197-207`) |
| `perimeter_dry_run` | `False` (`cfg:13`) | plan perimeter-only **and keep the blade off** (`:220`, `:519`) |
| `max_position_accuracy`, `gps_wait_time`, `gps_timeout`, `ignore_gps_errors` | `0.2` m / `10.0` / `10.0` / `False` (`cfg:64-66,68`) | accuracy needed to call GPS good (`mower_logic.cpp:461-469`); `gps_timeout` is how long a `needs_gps()` behaviour keeps driving on the last good fix (`:681-697`); `gps_wait_time` is only the pacing of the wait loops in `UNDOCKING` (`UndockingBehavior.cpp:179`) and `DEBUG` (`DebugBehavior.cpp:255`); `ignore_gps_errors` is labelled simulation-only (`cfg:68`) |
| `max_first_point_attempts`, `max_first_point_trim_attempts` | `3` / `3` (`cfg:69-70`) | how many times it retries the first pose of a path before trimming the path start (`MowingBehavior.cpp:473-490`) |
| `add_fake_obstacle` | `False` (`cfg:67`) | plants a nav point ahead of an outline to help the planner approach (`:408-411`) |
| `wheel_motor_thermal_enabled`, `wheel_motor_overload_power_long/short`, `wheel_motor_phase_resistance` | `True` / `50` / `120` / `0.2` (`cfg:58-61`) | I²R overload windows of 180 s and 30 s → 300 s and 30 s emergencies (`mower_logic.cpp:623-656`) |
| `emergency_input_config`, `uss_input_config`, `sensor_behavior` | `""` / `""` / `1` (`cfg:74-81`) | **not read by `mower_logic` at all** — they live in this config only so `mower_comms` can pick them up (`mower_comms.cpp:1084-1087,1132,427`) |

---

## The 0.5 Hz safety supervisor

`checkSafety` runs on a timer every 0.5 s
([`mower_logic.cpp:1198`](src/mower_logic/mower_logic.cpp#L1198),
body [`:482-801`](src/mower_logic/mower_logic.cpp#L482)). It is not part of any behaviour
and cannot be paused. In order, it:

1. mirrors `emergency` and `is_charging` from `/mower/status` into the status message (`:492-493`);
2. on an emergency, pauses (`temporary_emergency`) or aborts an **autonomous** behaviour, and if the robot
   is docked and idle clears the emergency instead (`:496-517`);
3. emergencies, each of which `return`s early: IMU timeout (`:519`), pose or odom older than **1 s**
   (`:533`), gravity vector more than 30° off vertical — tip-over (`:545-553`, cleared below 25° `:555`),
   `/mower/status` older than **3 s** or `ll_timeout` (`:563`), any wheel ESC in `ERROR` — the mow ESC
   only if `enable_mower` (`:575-579`), any ESC `OVERHEATED` → a 300 s emergency (`:594-601`), blade RPM
   below **1000 for 10 s** while the blade should be running (`:606-621`), wheel-motor I²R overload
   (`:623-656`);
4. GPS: quality percentage (`:664-687`), and for behaviours with `needs_gps()` a stale fix stops the blade
   and the robot (`:689-697`);
5. joystick timeout of 10 s in joystick-redirecting behaviours (`:699-703`);
6. the blade enable/disable for this tick (`:706-724`);
7. docking requests — manual pause, critical SOC/voltage, low voltage over 20 s, hot mow motor, rain —
   which `abortExecution()` unless the current behaviour is already `DOCKING`, an undock retry, or either
   `IDLE` (`:736-800`).

`setEmergencyMode()` stops the blade and the robot **before** it even calls the service
([`:393-398`](src/mower_logic/mower_logic.cpp#L393)) and retries the call 10 times at 1 Hz
(`:408-417`). A duration argument makes the emergency self-clearing (`:404`).

---

## Startup gates — why the node sits at "Waiting for …" and then dies

`mower_logic` does not start its behaviour loop until the world is present:

- it reads its 61 parameters first, and **a value it cannot parse stops it there with exit 6** —
  see "A parameter this node cannot parse stops the node" below;
- it waits **indefinitely** for the first `/mower/status`, `/xbot_positioning/xb_pose` and
  `/xbot_positioning/odom_3d_out` (`:1037-1067`). **The odom half of that wait is a wire-name question, not a
  node question:** on this branch `/xbot_positioning/odom_3d_out` exists only because
  `launch/ros2/include/_localization.launch.py` remaps it back — before that remap this is where the node
  stopped, in an unbounded wait, with no marker ever printed. The mechanism, the names still unprefixed and
  why the pinned lists cannot see it: [the launch tree page](../open_mower/launch/README.md).
- then it waits **60 s each** for `mower_service/emergency`, `slic3r_coverage_planner/plan_path`,
  `mower_service/mow_enabled`, `xbot_positioning/set_gps_state`, `xbot_positioning/set_robot_pose`
  (exit **1**, `:1069-1117`), then `mower_map_service/get_mowing_area`, `get_mowing_areas`,
  `get_docking_point`, `set_nav_point`, `clear_nav_point` (exit **2**, `:1118-1159`), then the
  `/move_base_flex/move_base` action and `FTCPlanner/planner_get_progress` (exit **3**, `:1161-1177`);
- then up to 10 s for an emergency to appear so it can clear it (`:1179-1189`), registers the root
  actions (`:1192`), clears the emergency again (`:1202`) and only then creates the timers and enters the
  behaviour loop (`:1198-1211`).

`mower_logic` is **not** `required` in the launch file, so when it exits the rest of the stack stays up
and looks healthy while the robot has no brain. Check for the process before concluding that a
bring-up succeeded.

---

## Hardware dependencies

The node itself needs no device files. It needs, at runtime: a low-level board (or sim) publishing
`/mower/status` and serving `mower_service/mow_enabled` + `mower_service/emergency`;
`xbot_positioning` publishing pose and 3D odometry; `move_base_flex` with the `FTCPlanner` controller;
`slic3r_coverage_planner`; `mower_map_service` with a saved map; `xbot_monitoring` for action
registration. The perimeter behaviours additionally need a perimeter-wire receiver, and `new_map` needs a
base-station RTCM 1005 fix (`:870-873`).

---

## Runs in simulation?

**Yes, and it is the path the acceptance runs use** — `OM_HW_SIMULATION=True` swaps the board for
`mower_comms_sim` (`src/open_mower/launch/open_mower.launch:6-7`), which publishes `mower/status`
(`src/mower_simulation/src/mower_comms_sim.cpp:400`) and serves both `mower_service/mow_enabled` and
`mower_service/emergency` (`:410-411`), so every startup gate above passes.

What the sim **stubs** (`mower_comms_sim.cpp`: `publishStatus()` and `fillEscStatus()`):

- battery is a constant: `v_battery = 39.0`, `v_charge = 0.0`, `battery_soc = 95`, temperatures 20 °C —
  so no battery, charging or temperature docking trigger can ever fire;
- every **wheel** ESC reports `ESC_STATUS_OK`, `rpm = 0`, currents and tacho 0. The blade is the one shaft
  the simulator now models: `updateBladeRpm()` ramps the constructed member `sim_blade_rpm`
  (`kBladeRpmAtFullPower`, `kBladeRpmRampPerTick`) from the duty `mower_service/mow_enabled` was given;
- `mow_enabled` in the status message now reports that same blade-enable state
  (`status_msg.mow_enabled = mower_enabled != 0`) — it used to be hard-coded `true` regardless of what the
  service was called with;
- rain, IMU and low-level timeouts are hard-coded `false`.

**Both blade bullets changed on this branch, and neither produces a measurement.** The reported shaft speed is
a simulator constant scaled by the commanded duty — never a reading — and the field-by-field states with their
measurements belong to [mower_simulation's page](../mower_simulation/README.md).

What is **not** stubbed: planning, the map service, `move_base_flex`/`FTCPlanner`, positioning, and the
whole behaviour machine — the behaviour logic under test is the real thing.

Two consequences worth knowing before you automate a mowing run in sim:

- because `v_charge = 0.0`, `IDLE` never takes the undock branch (the `last_status.v_charge > charger_min_voltage`
  test in `IdleBehavior::execute()`): whenever the behaviour machine is running at all, a sim run goes
  `IDLE → MOWING` directly and `UNDOCKING` is never exercised;
- the blade-RPM emergency lives in `checkSafety()` — the callback on the 0.5 s `safety_timer`. While
  `mowerShouldBeOn` (`enable_mower` **and** the current behaviour's `mower_enabled()` **and**
  `mower_power_max * mower_power > 0`), `mow_esc_status.rpm < 1000` sustained for 10 s raises `EMERGENCY_ESC`
  with reason *"mower blade low RPM"*. **The shipped configuration arms it:** on a product start `enable_mower`
  is not the `False` spelled in `cfg/MowerLogic.cfg` but comes from the required `OM_ENABLE_MOWER`
  (`launch/ros2/open_mower.launch.py`), which the corrected deployed env copy sets `true`. **The check runs in
  simulation:** every rclcpp service client of this node takes its reply in `serviceClientGroup` — a callback
  group separate from the default group that carries `safety_timer` — so a blocking service call from a
  callback no longer holds the group the timer is in, and the 0.5 s check ticks. Measured on a cold dev-image
  build of this tree (2026-12-07; commands and outputs in
  `team/epic/epic-1-ros2/reviews/task-299-logic-executor.md`): the check's own throttled `GPS quality:` log
  line appears within a second of `Entered state: IDLE`, `/mower_logic/current_state` publishes at 1 Hz, and
  an `echo --once` sample carries `battery_percent` and `gps_quality_percent` — the fields only
  `checkSafety()` writes — where the shipped artifact's publisher produced nothing. **The emergency itself is
  still neither demonstrated nor excluded:** `EMERGENCY: mower blade RPM` appears in no sim run on this
  branch, and no sim run has yet held `MOWING` long enough for the 10 s `mowerShouldBeOn` window to elapse —
  the run that drove the machine to `MOWING` through the `actionJson` seam was in `DOCKING` again inside a
  second, by the simulator's own state. A future claim that this emergency works needs a sim run holding
  `MOWING` for ≥ 10 s while `mowerShouldBeOn` holds; the field states are on
  [mower_simulation's page](../mower_simulation/README.md).

---

## Change hazards

- **Renaming `mower_logic/current_state` or `/logic_vel` breaks five and one consumers respectively** —
  see the lists above. Both names are cross-package contracts with no compile-time check.
- **Action ids are strings compared in `handle_action`.** The prefix comes from the `registerActions(...)`
  call in each behaviour (`IdleBehavior.cpp:139,146`, `DockingBehavior.cpp:340`,
  `UndockingBehavior.cpp:215`, `AreaRecordingBehavior.cpp:163,563`, `ManualBehavior.cpp:46,113`,
  `DebugBehavior.cpp:289`). Change a prefix and the app keeps advertising the old id while the behaviour
  silently stops matching it.
- **`MowerLogic.cfg` is a four-package interface** (see Parameters).
- **`stopMoving()` is not a brake.** It publishes one zero twist on `/logic_vel`
  ([`mower_logic.cpp:382-388`](src/mower_logic/mower_logic.cpp#L382)); the comment at `:381`
  says it only temporarily overrides the autonomous commands, and the duration is the twist-mux timeout of
  that input — the `timeout` of the `logic` entry under `topics:` in
  `src/open_mower/params/twist_mux_topics.yaml`, **0.5 s**. A still-live `nav_vel` from the
  planner (priority 10) takes over again as soon as `logic_vel` goes stale, which is why `IDLE` re-publishes
  the stop at 25 Hz (`IdleBehavior.cpp:65-68`) and the supervisor re-sends it on each 0.5 s tick while GPS is
  timed out (`mower_logic.cpp:692-694`). A behaviour that simply stops calling `stopMoving()` does not hold
  the robot still.
- **The mowing checkpoint is a file, not a topic.** `MowingBehavior::checkpoint()` writes the store
  into the process's working directory and `restore_checkpoint()` reads it back. The store name is
  one constant, `mower_logic::checkpointStoreUri()`: the reference's was `checkpoint.bag`, this
  port's is **`checkpoint`** — rosbag2 writes a directory, so the name has no extension — and the
  message's fields are snake_case. Under roslaunch the working directory is the node default,
  `ROS_HOME`, normally `~/.ros`; no launch file in this repo sets `cwd=`. The checkpoint therefore
  survives restarts, lives outside the repo, and is not per-map: it is honoured only if the SHA-256
  digest of the planned poses still matches, otherwise the area restarts from the beginning.
- **`MowingBehavior::INSTANCE` is a singleton with state that outlives the behaviour.** `reset()` clears
  the area list and bumps the angle increment (`:142-154`); `enter()` refills it from the map service only
  when it is empty (`:120-129`). `IdleBehavior` passes area names into it through `setMowingAreas`
  (`IdleBehavior.cpp:89`, `MowingBehavior.cpp:65-79`).
- **`IdleBehavior::enter()` resets `DockingBehavior::INSTANCE`** (`IdleBehavior.cpp:131`) — that is what
  re-arms the docking retry counter. Removing it makes docking give up permanently after one failed
  series.
- **`redirect_joystick()` is the gate on `/joy_vel`.** A gamepad moves the robot only in `MANUAL` and
  `AREA_RECORDING`; in `IDLE`, `MOWING` and `DOCKING` the joystick is read and discarded (`:930`).
- **`mower_logic` is not `required`** in `open_mower.launch:23`, so its death is silent at the stack level.

---

## What the ROS 2 port moved in this contract (task-278)

The package is now `ament_cmake` and builds. Four things a reader of an old recording, an external
tool, or another package's launch file needs to know. The long form, with the measurements, is
[PORT-NOTES.md](PORT-NOTES.md); this is the short form that belongs on the package page.

### `msg/CheckPoint.msg` field names — renamed, and the old names are what old data uses

`rosidl` refuses a message field that is not `[a-z][a-z0-9_]*`, so the ROS 1 camelCase fields could not
be generated at all. The rename is at the message and at its accesses only; `MowingBehavior`'s own
member variables keep their ROS 1 spelling because they are not a contract.

| ROS 1 (and any recording made before this port) | now |
|---|---|
| `currentMowingPath` | `current_mowing_path` |
| `currentMowingAreaName` | `current_mowing_area_name` |
| `currentMowingPoseIndex` | `current_mowing_pose_index` |
| `currentMowingPlanDigest` | `current_mowing_plan_digest` |
| `currentMowingAngleIncrementSum` | `current_mowing_angle_increment_sum` |

Anyone reading an old `checkpoint.bag`, or writing a tool against the message, must use the left column
for old data and the right column for new. Nothing in this repo reads the old names: the grep that says
so is in PORT-NOTES §3, with the rosidl error quoted.

### The checkpoint file format changed — a checkpoint written by the reference cannot be restored

`rosbag::Bag` has no ROS 2 equivalent, so the store moved to the rosbag2 C++ API. What is on disk
changed in two ways, and an earlier version of this page named neither of them correctly:

- **The name is not the same.** The reference wrote one file, `checkpoint.bag`. The port writes a
  rosbag2 storage **directory** named **`checkpoint`** — no extension, because it is a directory —
  from the single constant `mower_logic::checkpointStoreUri()`.
- **The chunk format is not sqlite.** A rosbag2 directory is a `metadata.yaml` plus one or more chunk
  files, and `writeCheckpoint()` deliberately leaves `storage_id` empty, so the installed rosbag2
  default decides it. On Jazzy that default is **mcap** — measured in the pinned dev image, where
  `ros2 bag record --help` prints `-s {sqlite3,mcap} … defaults to 'mcap'`. sqlite3 is installed
  there and is not what this store gets.

**A checkpoint written before this port is not read by the port.** `restore_checkpoint()` finds no
message and returns false, so the mowing area restarts from its beginning rather than failing. That is
a behaviour change visible to a user mid-session, and it is stated here so it is not discovered by
losing a mowing run. The old `checkpoint.bag` is left in place, unread and undeleted.

**Each write replaces the store, and it has to.** `writeCheckpoint()` removes the existing `checkpoint`
directory before opening a new one. That is what the reference's `bag.open(path, Write)` did to the
file — measured, not assumed: three successive `rosbag.Bag(path, "w")` opens on one path all succeed in
the pinned ROS 1 image. rosbag2 refuses an existing store directory instead.

Before that was fixed, the port wrote **one checkpoint per fresh environment and failed every one
after it**, and it failed silently: `MowingBehavior::checkpoint()` ignores the return value, so the
only trace was an ERROR line. The consequence is data loss with a two-day delay — a mowing session
that is interrupted resumes at the pose index of the *first* checkpoint of the *first* session, so the
robot starts the area over. No compile, and no start test, surfaces this; it appears only when a
session is interrupted and the robot restarts the area. It was found by calling the product's own
`writeCheckpoint()`/`readCheckpoint()` in a round-trip harness, which is also what proves the store
round-trips at all: all five fields read back equal, a second write succeeds, and the read returns the
**last** checkpoint. The harness has a negative control (`--corrupt` changes one expected field; the
run must report DIFFERENT and exit 1) so the pass is not vacuous — see `PORT-NOTES.md` §3 for the
artifact paths.

The store is not an append-only history; at any moment it holds the last checkpoint written.

### Navigation goals: different action names and types

The reference used `actionlib` with `mbf_msgs`. The port uses `rclcpp_action` with the nav2 action
types that exist in this tree.

| reference exposed | the port exposes |
|---|---|
| action `/move_base_flex/exe_path` (`mbf_msgs/ExePathAction`) | action `/follow_path` (`nav2_msgs/action/FollowPath`) |
| action `/move_base_flex/move_base` (`mbf_msgs/MoveBaseAction`) | action `/compute_path_to_pose` (`nav2_msgs/action/ComputePathToPose`), then `/follow_path` (`nav2_msgs/action/FollowPath`) |
| service `/move_base_flex/FTCPlanner/planner_get_progress` | service `FTCPlanner/planner_get_progress` (and `/DockingFTCPlanner/planner_get_progress` for the docking controller) |

Consumers checked: the launch tree's recording lists and the parameter files (the two stale
`src/open_mower/launch/ros2/...` recording entries that still name the old topics are listed in
PORT-NOTES §2; they are not this package's files to fix).

**The rows above are exact about names and types; what they do not say is what the seam does with
the path it gets, and that silence is what made a bench `start_mowing` run move nowhere
(task-101, `0fae343`).** The port's planner returns path poses with **identity orientations**: this
tree's `GridBased.plugin` is
`nav2_navfn_planner::NavfnPlanner` (`src/open_mower/params/nav2_planner_server.yaml`), which has no
orientation support — measured 2176/2176 poses exactly `(0,0,0,1)` on live `/compute_path_to_pose`
results before the fix (`team/epic/epic-1-ros2/acceptance/T101/raw/before-run4/plan-stream.txt`).
The reference filled them: the ROS 1 line ran `global_planner/GlobalPlanner` with
`orientation_mode: 1` = FORWARD (`src/open_mower/params/global_planner_params.yaml` on `HW_0.1.X`) —
path-forward yaw on every pose except the last, which keeps the goal pose's own orientation — and
the FTCPlanner was written against that contract: `PRE_ROTATE` aligns the robot to
`plan[0].pose.orientation`, and the `FOLLOWING` angle control slerps consecutive plan orientations
(the plugin's own harness feeds yaw-carrying plan poses,
`src/lib/ftc_local_planner/test/ftc_controller_harness_node.cpp`). The port swapped the planner and
`global_planner_params.yaml` did not cross, and nothing else in the tree restored the fill — so the
robot was never turned to face the route: `PRE_ROTATE` reported finished ~5 ms after `setPlan` on
every boot, the dead-reckoned control point ran away from a robot that never moved, `forward_only`
clamped linear speed to 0, and the 1.0 m `max_follow_distance` guard tripped ~2 s into `FOLLOWING`
at a frozen ~1.203 m distance (error 105) — net: zero motion, on every DriveToPose leg.

`DriveToPoseClient::sendGoal` (`include/mower_logic/nav_adapters.h`) therefore runs
`fillPathOrientations()` between the planner result and `follow_->sendGoal`: every pose but the last
gets the yaw of the segment toward the next pose (segment yaw — the same convention the slic3r
coverage paths use), a duplicate consecutive point keeps the previous segment's yaw instead of
inventing one, and the **last pose keeps the orientation the behaviour put on the target pose** —
the shape GlobalPlanner FORWARD produced. **Every leg that drives to a pose inherits the fill**
(FIRST POINT, inter-segment moves, the docking approach and creep — all go through
`DriveToPoseClient`). **Coverage never sees it**: coverage routes are sent through
`FollowPathClient` straight to `/follow_path`, and the slic3r planner fills their orientations
itself — which is why the one T87 boot whose FIRST POINT was skipped by a glitch drove its coverage
segments normally (explained in the task-101 record) while every DriveToPose leg froze.

The gate consequence, learned the hard way: **wire-level checks are blind to this class** — the
census and QoS pairing were 100% green while motion was 0%. A regression gate for this seam must
assert orientation **content** on live `/compute_path_to_pose` results (the identity-orientation
share of non-final poses, and the last pose equalling the goal orientation), not merely that the
two actions exist and join. The named instrument, the before/after captures and the reviewer's QA
recommendation are in the task-101 acceptance record
(`team/epic/epic-1-ros2/acceptance/T101/` — FINDINGS + REPORT; `team/epic/epic-1-ros2/acceptance/R101/REVIEW.md`).

### Parameters: the same 61 names, types and defaults — but the launch's string spelling is accepted

`dynamic_reconfigure` is gone; the 61 parameters of `cfg/MowerLogic.cfg` are declared on the node with
their recorded defaults (15 int / 33 double / 11 bool / 2 string; the table is in PORT-NOTES §4). The
launch tree substitutes environment values, which arrive as strings, and a strictly typed declaration
kills the node at startup with `InvalidParameterTypeException` — measured, exit code -6. The
declarations therefore carry `dynamic_typing` and `readConfig()` coerces a string to the declared type,
logging the coercion. Names, types and defaults are unchanged; what changed is that a value the
deployment wrote as a string is used instead of being rejected.

The `.cfg`'s min/max bounds are **not** re-enforced as ROS 2 parameter constraints. That is a deliberate
change, recorded in PORT-NOTES §4 as a product change, because the bounds in the `.cfg` were never
validated against the deployed files here and enforcing them would be a new failure mode nobody asked
for.

### A parameter this node cannot parse stops the node — it does not become a default

Three different events, three different answers:

| what arrived | what the node does |
|---|---|
| nothing for that name, or the empty string the launch substitutes for an unset `$(optenv)` | uses the declared default and logs a WARN |
| a value it can parse, including the launch tree's string spelling (`"True"`, `"3"`) | coerces it, logs the coercion at WARN, and **uses the operator's value** |
| a value it **cannot** parse — a string that does not reduce to the declared type, or a type it was not | **refuses to start**, naming every such parameter with the value as it arrived, and exits **6** |

The third row is the contract, and it is the reason the second row is safe. A deployment value the
node could not read used to log an ERROR, keep the built-in default, and carry on mowing. In the
port's own product-graph run that hit seven battery and charge voltages at once — the owner's env
file writes `OM_BATTERY_EMPTY_VOLTAGE=40 #2.5*16`, and `docker run --env-file` keeps the inline
comment as part of the value — so the node ran with `battery_empty_voltage = 0.0`, the threshold
that decides when the mower docks to charge. A node that quietly substitutes defaults for values an
operator explicitly set is the same family of defect as a node that publishes zero for a sensor it
does not have.

A change made at runtime (`ros2 param set`) is refused the same way: the set-parameters callback
validates the proposed value, returns `successful = false` with the parameter and the value in the
reason, and leaves both the store and the running config on the last value that meant something.

The empty string counts as "not supplied" on purpose: that is what the launch tree substitutes for a
name the deployment left unset, and refusing to start over it would break a case the reference
handled. A non-empty string that does not parse is the case that stops the node.

---

### Service calls: the wait is unbounded, and that is the contract

Every service call in this package goes through `mower_logic::callService()`
(`include/mower_logic/service_call.h`), which **has no timeout**. A call ends when the response
arrives, when the node shuts down, or when the server disappears mid-call — never because a clock
ran out. That matches the reference, whose `ros::ServiceClient::call()` blocked with no timeout.

This matters most in `MOWING`: the angle search issues **63** `slic3r_coverage_planner/plan_path`
calls per area, plus the final one, and a coverage plan on a real area can take a long time. A
timeout there does not look like a timeout — it looks like a wrong mowing angle (the slow angle is
skipped) or an abandoned area (`Error during coverage planning`). If a bound is ever added it must be
a declared product decision with a measured allowance for `plan_path`, not a default in the helper.

The bounds that do exist are declared: **60 s** for each startup service/action existence wait (the
reference's own `waitForExistence(60 s)`), and **10 s** for an action **goal-send acknowledgement**
(`nav_adapters.h`) — a local handshake, not a computation. The 10 s value is not measured against a
live `controller_server`; it is named as unverified.

---

## Open questions

- **`extern void setEmergencyMode(bool emergency);` in `IdleBehavior.cpp:23` does not match the actual
  function**, which takes four arguments (`mower_logic.cpp:393`). Nothing calls it today, so it is dead —
  but it will not fail until someone uses it. Should be deleted or fixed.
- **`mower_logic/mowing_path` is advertised and never published** (`mower_logic.cpp:990`). **Answered on the
  follow-up pass — it is neither reserved nor a leftover, it is a visualization topic.** There are exactly two
  publishers, with identical calls: this package
  ([`:990`](src/mower_logic/mower_logic.cpp#L990)) and
  `mower_utils`' `planner_test`
  ([`planner_test.cpp:23`](../mower_utils/src/planner_test.cpp#L23)) — both `nav_msgs::Path`, queue 100,
  **latched**. **No node subscribes to it**; the only consumers in the tree are rviz displays in
  [`record_map.rviz`](../open_mower/rviz/record_map.rviz#L328) (`:328,352`) and
  [`playback.rviz`](../open_mower/rviz/playback.rviz#L322) (`:322,346`). So `mower_logic` reserves the name and publishes nothing, while
  the dev tool publishes into it — which also means **two latched publishers exist on one topic**, and a late
  subscriber gets whichever published last. See
  [the `mower_utils` page](../mower_utils/README.md).
- **`ManualBehavior` subscribes `/joy` and stores it in `last_joy`
  (`ManualBehavior.cpp:39,58-60`) but nothing reads `last_joy`.** Meanwhile the gamepad node is remapped to
  publish `/teleop_joy` for every gamepad except `xbox360`
  (`src/open_mower/launch/include/_teleop.launch:21`), so `/joy` may not exist at all. Is manual-mode
  joystick input actually live?
- **`AreaRecordingBehavior` also subscribes `/joy`** (`:145`) — same question.
- **The startup gate at `mower_logic.cpp:1118` only checks that `mower_map_service/get_mowing_area`
  exists** — the first real call passes an area name taken from the map (`MowingBehavior.cpp:166-171`).
  What is the failure mode for a map whose areas have unexpected names: a failed first mow attempt, or a
  silent skip to `DOCKING`?
- **`sensor_behavior`, `uss_input_config` and `emergency_input_config` are declared in this package's
  config but only read by `mower_comms`.** Should they move to a config that belongs to the package that
  consumes them?
- **`charge_stop_balancer_temperature` is set by the launch file (`open_mower.launch:50`) and consumed by
  `mower_comms.cpp:943`, never by `mower_logic`.** Same question as above.
