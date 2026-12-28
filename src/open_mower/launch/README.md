# The launch tree — every switch, and which ones stop roslaunch

**Tier: contract.**

**A decision, written down so the next reader knows it was not an accident:** this page owns the include-by-include
and switch-by-switch detail. [`../README.md`](../README.md) is the entry point and keeps its summary of the product
graph; it links here rather than repeating this matrix. Two copies of an env-var table in one repository drift, and
this repository has already shown that failure mode twice.

## The shape of the tree — era: 2026-12-10 (task-83)

The python launch tree lives at **this directory's root**: `launch/*.launch.py`, `launch/include/*.launch.py`,
`launch/debug/*.launch.py`, plus [`om_env.py`](om_env.py) (it moved up from `launch/` with its tree; the old
`launch/` directory is gone). **One line of history:** `heatmap_archive.py` — task-117's launch-level rotation,
which renamed every stale `<anything>_<sensor>.bag` (rosbag2 dir, era single-file bag, half-written leftover) to
`<name>_prev_<UTC>` as an `OpaqueFunction` placed immediately before the `heatmap_generator` `Node` on both hosts
— sat in this directory and is **deleted by board task-119**. It went because renaming, before the node started,
the very archive `load()` reads reset the heatmap history at every boot, while the node now replaces that archive
at every save and moves every stale shape aside itself: the ruling and its measurements are
`acceptance/R118/REVIEW.md` §8, the boots that removed it are `acceptance/T119/`, and the node-owned behaviour is
in [`../../lib/xbot_monitoring/README.md`](../../lib/xbot_monitoring/README.md). FILENAMES did not change — only
directories moved — so the start and gate forms
`ros2 launch open_mower <name>.launch.py` are the same commands as before the move. `include/` and `debug/` keep the
same shapes the ROS 1 tree had, so a pair's extension-stripped path (`include/_comms`, `debug/slip`) names the same
file in both trees — the convention `env_parity.py` already used.

**The ROS 1 XML tree was removed by ledger, not wholesale.** task-83 deleted the 20 XML files both reviews judge
GREEN — the removal ledger is reviewer-t86's ruling in
[`R86/review.md`](../../../../team/epic/epic-1-ros2/acceptance/R86/review.md) ("The HOLD list for task-83"),
re-judging the 11-green baseline in [`LAUNCH-PARITY/report.md`](../../../../team/epic/epic-1-ros2/acceptance/LAUNCH-PARITY/report.md)
§5. Four XML survive, and their reasons live **here**, not in the XML files — those files are behavioural specs,
not ledgers:

| surviving XML | why it stays (who holds it, and what releases it) |
|---|---|
| [`include/_odrive_can4x4.launch`](include/_odrive_can4x4.launch) | F2: the `subst_value` param pile the python twin does not restate — released by task-68's pile landing (R86 HOLD list) |
| [`include/_hoverboard4x4.launch`](include/_hoverboard4x4.launch) | same F2 pile (R86 HOLD list) |
| [`include/_gps.launch`](include/_gps.launch) | F15 `clear_params` unadjudicated + F13 unwrapped gps/radio yamls + F19 README row missing (R86 HOLD list; F13 detail in LAUNCH-PARITY §1 row 4) |
| [`include/_ntrip_client.launch`](include/_ntrip_client.launch) | GREEN by the ledger but **held by the held**: [`_gps.launch:7`](include/_gps.launch) includes it, so deleting it would make a held spec unstartable. The ledger's "20 green, 3 hold" counts deletions, not decisions — the 21st green file is this one |

**Era rule for citations:** everything below that counts `.launch` files, quotes `file=`/`arg` lines, or carries a
`<name>.launch:<line>` citation describes the whole-XML era. The referent for a deleted file is its last text:
`git show 27eb49254a6a:src/open_mower/launch/<path>` (the commit task-83 cut from). Links were re-pointed by
referent on 2026-12-10: live claims link to the `.launch.py` that now owns the behaviour; dated claims keep the
XML name as a code span. Dated era rows keep their dates and their counts — they are read as of their stamp,
not as of today.

## Three kinds of switch, and they fail differently

Counted over the 24 `.launch` files under this directory on `HW_0.1.X_ROS2 @ 1a98b87` — **a dated era row**: 20 of
those files were deleted by task-83 (referents per the era rule above); the contract below is what the port is
checked against and has not moved. **Keep these three columns
separate — conflating them is how a missing variable becomes a mystery at 2 a.m.**

| form | count | if the variable is unset |
|---|---|---|
| `$(env NAME)` | **51** | **roslaunch refuses to start** — no fallback exists |
| `$(optenv NAME default)` | **33** | silently uses the named default |
| `$(optenv NAME)` — no default | **16** | **silently substitutes the empty string** |

The third row is the one to read twice. `$(optenv X)` with no second argument is not an error and not a default: it
is `""`. It covers `OM_MQTT_HOSTNAME`, `OM_MQTT_USER`, `OM_MQTT_PASSWORD`, `OM_MQTT_TOPIC_PREFIX`,
`OM_SOFTWARE_VERSION`, `OM_PERIMETER_SIGNAL`, `OM_EMERGENCY_INPUT_CONFIG`, `OM_USS_INPUT_CONFIG`,
`OM_GPS_BAUDRATE`, `OM_GPS_PORT`, `OM_RADIO_BAUDRATE`, `OM_RADIO_PORT`, `OM_HEATMAP_SENSOR_IDS`,
`OM_BATTERY_CRITICAL_VOLTAGE` and `ROBOT_ID`
(the `robot_id` arg in [`_gps.launch`](include/_gps.launch)'s `split`-mode radio group —
`default="$(optenv ROBOT_ID)"`, documented as *"First chars of `/etc/machine-id`"*). Several of those
are guarded by an `if` that tests the same variable for
emptiness, which is the correct pattern; the MQTT ones are not all guarded that way, so an unset host can reach a
node as an empty string.

**Of the 51 no-default variables, 35 appear only unguarded** — unset means the graph does not start. That set is
almost entirely the battery/charger block (`OM_CHARGE_*`, `OM_BATTERY_*`), the NTRIP block (`OM_NTRIP_*`), the
geometry block (`OM_WHEEL_RADIUS_M`, `OM_WHEEL_SEPARATION_M`, `OM_TOOL_WIDTH`, `OM_DOCKING_DISTANCE`,
`OM_UNDOCK_DISTANCE`, `OM_MAP_FILENAME`), and `OM_ENABLE_MOWER`, `OM_DRIVE_ESC_TYPE`, `RECORDINGS_PATH`,
`OM_OUTLINE_COUNT`, `OM_OUTLINE_OFFSET`, `OM_MOWING_MOTOR_TEMP_HIGH/LOW`.

**16 appear only inside a guard**, so they are required only when that guard passes: `OM_BODY`, `PARAMS_PATH`, the
six `OM_EXT_*`, `OM_GAMEPAD`, `OM_RADIO_MODE`, `OM_USE_NTRIP`, `OM_USE_RELATIVE_POSITION`, `OM_DATUM_LAT`,
`OM_DATUM_LONG`, `OM_DATUM_HEIGHT`.

### How this was counted, and what the count misses

Stated because a bare grep over these files gives a different number, and the difference is the interesting part.

- **Three variables that look required are commented out and read by nothing.** `OM_ACCEL_BIAS_X`,
  `OM_ACCEL_BIAS_Y`, `OM_ACCEL_BIAS_Z` appear only inside a multi-line XML comment — the commented
  `accel_bias_x/y/z` `param` block inside the `xbot_positioning` node in
  `_localization.launch`. A grep counts them; roslaunch does not. They
  are excluded from the 51.
- **A fifth syntax is not matched by a `$(env X)` search at all:** `$(eval env('X') == '…')`, used in five places —
  the `OM_GAMEPAD` `group` guards in `_teleop.launch` and
  `remote_gamepad_control.launch` and the radio `group` guard
  (`OM_RADIO_MODE == 'split'`) in [`_gps.launch`](include/_gps.launch). Same variable, different spelling, and it is the guard rather than
  the value that reads it.
- **Guarded vs unguarded is decided per occurrence**, by whether the enclosing tag carries `if=`/`unless=`. A
  variable used both ways is counted as guarded; none of the 51 is used both ways.
- **`if=`/`unless=` test the substituted text, not a Python object.** roslaunch runs the value through
  `roslaunch.loader.convert_value(value, "bool")`, which lowercases and strips first: `true`/`1` is True,
  `false`/`0` is False, anything else is an error — so the deployment's `True`/`False` are accepted on the
  ROS 1 side. The deployment sends its switches as the strings `True` and `False`, so the ROS 2 side must
  compare the text — `om_env.truthy(...)` for a hard-required name, `om_env.flag(NAME, default)` for one
  with a default — and a bare Python truth test on `om_env.required(...)` inverts the operator's intent
  (the string `False` is truthy in Python).

## Four variables do not hold values — they name files

This is the sharpest hazard in the tree. A typo in these is not a wrong value, it is a missing file:

| variable | what it selects | where (live sites since task-83; the XML-era sites of the deleted files are referents per the era rule) |
|---|---|---|
| `OM_BODY` | a **directory** under `params/hardware_specific/` | the `hardware_specific/<OM_BODY>/…` path built by `om_env` in [`include/_comms.launch.py`](include/_comms.launch.py), [`include/_gps.launch.py`](include/_gps.launch.py), [`include/_move_base.launch.py`](include/_move_base.launch.py), [`include/_hoverboard4x4.launch.py`](include/_hoverboard4x4.launch.py), [`include/_odrive_can4x4.launch.py`](include/_odrive_can4x4.launch.py) — and the `rosparam file=` of the surviving holds [`_gps.launch`](include/_gps.launch), [`_hoverboard4x4.launch`](include/_hoverboard4x4.launch), [`_odrive_can4x4.launch`](include/_odrive_can4x4.launch) |
| `OM_DRIVE_ESC_TYPE` | an **include file**, by name: `_…<esc>.launch.py` | the ESC include computed in [`include/_comms.launch.py`](include/_comms.launch.py) |
| `OM_RADIO_MODE` | a **params file**: `<OM_BODY>/<OM_RADIO_MODE>_gps_params.yaml` | the `xbot_driver_gps` parameters in [`include/_gps.launch.py`](include/_gps.launch.py) — and the radio `group` guard in the surviving [`_gps.launch`](include/_gps.launch). Since task-93 it is also read as a plain equality (`== 'split'`) to derive the `xbot_monitoring` parameter `e3kv_enabled` in [`open_mower.launch.py`](open_mower.launch.py) — there it selects a feature, not a file, and it goes through `om_env.optional` so the sim path, where `_gps` is never included, does not newly hard-require the name |
| `OM_MAP_FILENAME` | a map file | the `map_filename` parameter of the `map_service` node in [`open_mower.launch.py`](open_mower.launch.py) |

**The valid values are fixed by what exists in the tree.** `OM_DRIVE_ESC_TYPE` ∈ {`hoverboard4x4`, `odrive_can4x4`}
— those are the only two includes that match the pattern. `OM_RADIO_MODE` ∈ {`direct`, `split`} — those are the only
two `*_gps_params.yaml` files present. `OM_BODY` has exactly one value in this repository, `STRIGA`. **None of these
is validated anywhere; a wrong value is a roslaunch file-not-found, not a configuration error.**

## The include tree — **ROS 1 era table** (whole-XML counts as of the era stamp; live graph = the `.launch.py` twins, same include shape)

Unlinked names below are deleted files — read them at the era referent (`git show 27eb49254a6a:src/open_mower/launch/<name>.launch`); linked names still exist. The **python** include graph is the live one: same include names, same switches, per the LAUNCH-PARITY pair map.

| include | what it starts | switches it reads | selected by |
|---|---|---|---|
| `_comms.launch` | `mower_comms` (`unless` `OM_NO_COMMS`), `antislip`, `uss_slowdown_costmap`, then two includes | `OM_NO_COMMS`, `OM_EXT_COMMS_PARAMS`, `OM_WHEEL_RADIUS_M`, `OM_WHEEL_SEPARATION_M`, `OM_ENABLE_MOWER`, `OM_DRIVE_ESC_TYPE`, `OM_NO_GPS` | `OM_HW_SIMULATION` false (the `unless`/`if` include pair in `open_mower.launch`) |
| `_comms_sim.launch` | `mower_comms_sim` **named `mower_comms`** — the simulator takes the real node's name | same geometry/enable switches, plus `OM_SIM_INITIAL_POSE_X/_Y/_Z/_YAW` (`optenv`-style, defaults `0.0 / 3.0 / 0.5 / 0.0`; the pre-task-165 hard-code was `0 / 3 / 30 / 0` — z moved by owner order 2026-12-28; the gazebo mirror asserts the mower at this z and lets it DROP to the world floor — datum default 0.0 = world floor is the map floor, `src/mower_gazebo/README.md`) | `OM_HW_SIMULATION` true (the same include pair in `open_mower.launch`) |
| [`_gps.launch`](include/_gps.launch) | `xbot_driver_gps`, and in `split` mode `xbot_radio` + `radio_bridge`; conditionally `_ntrip_client.launch` | `OM_EXT_GPS_PARAMS`, `OM_GPS_*`, `OM_USE_RELATIVE_POSITION`, `OM_DATUM_*`, `OM_RADIO_MODE`, `OM_RADIO_*`, `OM_EXT_RADIO_PARAMS`, `ROBOT_ID`, `OM_USE_NTRIP` | `OM_NO_GPS` false — it is included from `_comms.launch`, not from the top level |
| [`_ntrip_client.launch`](include/_ntrip_client.launch) | `ntrip_client_node`, `respawn="true" respawn_delay="10"` | five no-default `OM_NTRIP_*` as `arg` defaults, two `OM_NTRIP_RECONNECT_*` with defaults | `$(env OM_USE_NTRIP)` true (the `if=` include at the top of [`_gps.launch`](include/_gps.launch)) |
| [`_hoverboard4x4.launch`](include/_hoverboard4x4.launch) | `hoverboard_driver` + `controller_spawner` **twice**, in `front` and `rear` namespaces | `OM_BODY` (twice), `OM_EXT_DRIVE_PARAMS` | `OM_DRIVE_ESC_TYPE=hoverboard4x4` |
| [`_odrive_can4x4.launch`](include/_odrive_can4x4.launch) | `odrive_ros_control_node`, `controller_spawner` | `OM_BODY`, `OM_EXT_DRIVE_PARAMS` | `OM_DRIVE_ESC_TYPE=odrive_can4x4` |
| `_localization.launch` | `xbot_positioning`, **`required="true"`** | `OM_EXT_LOCALIZATION`; `max_gps_accuracy` hard-coded `0.2` | every product graph |
| `_move_base.launch` — **the ROS 1 include** | `mbf_costmap_nav` **`required="true"`**, `move_base_legacy_relay.py`, `robot_state_publisher`, a standalone `costmap_2d_node` named `uss_costmap` | `OM_BODY` / `OM_EXT_URDF` for `robot_model` | included by `open_mower.launch`, `move_around.launch`, `sim_*.launch` |
| [`include/_move_base.launch.py`](include/_move_base.launch.py) — **the ROS 2 include: the navigation graph the product start reaches on this branch** | `robot_state_publisher` (node name `rob_st_pub`), `controller_server` (pkg `nav2_controller`) and `planner_server` (pkg `nav2_planner`) — both `LifecycleNode` with `autostart=True` — and a standalone `nav2_costmap_2d` node named `uss_costmap`. **No `mbf_costmap_nav`, no legacy relay, no ROS 1 `costmap_2d` node.** Parameters come from the `nav2_*` files in `params/`, not the ROS 1 costmap yamls | none read directly: `om_env` resolves `OM_BODY` / `OM_EXT_URDF` for the URDF and exits 2 if that file is missing | `launch/open_mower.launch.py` (unconditional include) |
| `_teleop.launch` | `joy_node` + a teleop node, **all `required="true"`** | `OM_GAMEPAD` selects `xbox360` vs everything else (the two `group` guards); `OM_EXT_GAMEPAD_PARAMS` | `OM_TELEOP_ENABLED` (default `True`, the `group` guard in `open_mower.launch`) |
| `_record.launch` | two `rosbag record` nodes | `OM_ENABLE_RECORDING`, `OM_ENABLE_RECORDING_ALL`, `RECORDINGS_PATH` | included unconditionally; the nodes are `if=`-guarded |
| `_rosbridge.launch` | one line: includes `rosbridge_server/rosbridge_websocket.launch` | none | the remote graphs |

**Two things the table makes visible that a single file does not.**

- **`required="true"` on `xbot_positioning`, `mbf_costmap_nav`, `joy_node` and the teleop node** — all four in
  the **ROS 1** XML — means one of those dying takes the whole launch down. [`../README.md`](../README.md) owns
  the consequence; the point here is that the flag is on the *localization* and *planning* nodes, not on the
  comms node. **The ROS 2 graph has no `required=` equivalent, and its navigation nodes fail differently:** a
  `LifecycleNode` whose plugin cannot load is left `unconfigured [1]` or `inactive [2]` with its process still
  running — measured at `task/181-nav2-bringup`, `controller_server` sits `inactive` while still publishing
  `/nav_vel`, because the layer plugins it names are not built. So in the ROS 2 graph, presence in the graph
  is not readiness: the derived gate lists and the readiness gate (`ready_gate.py`, in the harness area
  at `team/tools/launch/` since task-256) assert node names and publishers, **not**
  lifecycle state (task-181 review M3, still open), and the state must be read from `/…/get_state` or the
  node's log — never from `ros2 lifecycle get`, which is unstable on these nodes.
- **`_teleop.launch` reads `OM_GAMEPAD` twice, in two different syntaxes** — as a group guard via
  `$(eval env('OM_GAMEPAD') == 'xbox360')` (the two `group` guards) and as a value inside a file name in
  the `OM_EXT_GAMEPAD_PARAMS` `rosparam`: `file="$(env PARAMS_PATH)/$(env OM_GAMEPAD)_$(env OM_EXT_GAMEPAD_PARAMS)"`.
  **`OM_EXT_GAMEPAD_PARAMS` is not a path — it is a filename suffix**, unlike every other `OM_EXT_*`, which is a
  complete path relative to `PARAMS_PATH`. Same naming, different contract.

## The override seam is not one seam

The `OM_EXT_*` variables look uniform and are not. Two different shapes appear:

- **Either/or.** For comms and GPS, the in-repo file is loaded **`unless`** the override is set:
  `<rosparam unless="$(eval optenv('OM_EXT_COMMS_PARAMS')!='')" file="…/hardware_specific/$(env OM_BODY)/comms_params.yaml"/>`
  (the `unless`-guarded `rosparam` inside the `mower_comms` node in `_comms.launch`,
  with the `if=`-guarded override `rosparam` immediately after it). **Setting
  the override removes the in-repo parameters entirely** — it does not layer on top of them. Same shape for GPS (the
  `unless`/`if` `rosparam` pair inside the `xbot_driver_gps` node in [`_gps.launch`](include/_gps.launch)).
- **Layered on top.** For the drive stack, both in-repo files load and the override is added afterwards:
  `drive4x4.yaml` then `hoverboard4x4.yaml` then the `OM_EXT_DRIVE_PARAMS` file, all with `command="load"`
  (the three `rosparam` lines at the top of [`_hoverboard4x4.launch`](include/_hoverboard4x4.launch)). Here the override genuinely wins key-by-key,
  and **the order of the two in-repo files decides which one wins where they overlap.**

A reader who assumes one shape for all six seams will reason wrongly about which file a deployed machine is actually
reading.

## The top-level graphs — **ROS 1 era table** (deleted XMLs: referent `git show 27eb49254a6a:…`; the live entry points are the python twins in the next table)

| graph | includes | purpose |
|---|---|---|
| `open_mower.launch` | `_record`, `_comms`/`_comms_sim` (the `OM_HW_SIMULATION` `unless`/`if` pair), `_move_base`, `_localization`, `_teleop` inside an `OM_TELEOP_ENABLED` group | the product graph |
| `move_around.launch` | `_comms`, `_move_base`, `_localization`; `_record` **commented out** | drive without mower logic |
| `gamepad_and_gps.launch` | `_comms`, `_localization`, `_record` | GPS + teleop bring-up |
| `gamepad_remote_control.launch` | `_comms`, `_localization`, `_teleop` | gamepad control |
| `remote_gamepad_control.launch` | reads `OM_GAMEPAD` and `OM_EXT_GAMEPAD_PARAMS` directly | the remote-side gamepad graph |
| `remote_rviz.launch` | no includes | RViz only |
| `sim_mower_logic.launch` | `mower_simulation/launch/_mower_simulation.launch`, `_move_base`, `_teleop` | simulation |
| `sim_navigation.launch` | the same three | simulation |
| `test_playback.launch` | no includes | rosbag playback; owned by the `mower_utils` page |
| `uss_slowdown_sim.launch` | no includes; references `urdf.xml` | USS slowdown bench |
| `debug/mbf.launch` | `_move_base` only | planner alone |
| `debug/positioning.launch` | `_localization` only | positioning alone |
| `debug/slip.launch` | no includes | antislip bench |

**Live entry points since task-83** — the python tree, same names, started through the package
(`ros2 launch open_mower <name>.launch.py`): [`open_mower.launch.py`](open_mower.launch.py) (product graph; the
only one whose start is a product form), [`move_around.launch.py`](move_around.launch.py),
[`gamepad_and_gps.launch.py`](gamepad_and_gps.launch.py),
[`gamepad_remote_control.launch.py`](gamepad_remote_control.launch.py),
[`remote_gamepad_control.launch.py`](remote_gamepad_control.launch.py),
[`remote_rviz.launch.py`](remote_rviz.launch.py), [`sim_mower_logic.launch.py`](sim_mower_logic.launch.py),
[`sim_navigation.launch.py`](sim_navigation.launch.py), [`test_playback.launch.py`](test_playback.launch.py),
[`uss_slowdown_sim.launch.py`](uss_slowdown_sim.launch.py), [`debug/mbf.launch.py`](debug/mbf.launch.py),
[`debug/positioning.launch.py`](debug/positioning.launch.py), [`debug/slip.launch.py`](debug/slip.launch.py).
Which of these actually start is a package-resolvability question — the marker form and the current state are
owned by [`AGENTS.md`](AGENTS.md), not by this page.

**The sim graphs do not include `_comms_sim.launch`** — they include `mower_simulation`'s own
`_mower_simulation.launch`, which is a different entry point from the product graph's simulation path. Two
simulation routes exist and they are not the same route.

**Not part of the mower graph**, and not to be counted as one:
`../../lib/hoverboard-driver/launch/4x4.launch` and `hoverboard.launch` (vendored driver examples),
`../../lib/ros_odrive/odrive_botwheel_explorer/launch/botwheel_explorer.launch.py` (**a ROS 2 Python launch file —
it is not a ROS 1 graph and cannot be started by `roslaunch`**), and
`../../lib/ros_odrive/odrive_node/launch/example_launch.yaml` (upstream example, wired to nothing).

## What cannot be settled from this repository

§4.1 in operational form. The repository fixes the *shape* of the seams and nothing about their *contents*:

- **which environment a given machine actually runs with** — the variables are read from the process environment,
  and the file that sets them is not in this repository;
- **what `PARAMS_PATH` points at**, and therefore which file each `OM_EXT_*` names;
- **whether any `OM_EXT_*` is set at all** — which, per the either/or shape above, decides whether the in-repo
  `hardware_specific/STRIGA/*.yaml` files are read at all;
- **what is actually running.**

Commands that answer those on a live machine, rather than inferring them from these files:

```bash
roslaunch open_mower open_mower.launch --screen   # prints the resolved graph
rosnode list ; rostopic list
rosparam list ; rosparam get /mower_comms/wheel_radius_m
env | grep '^OM_'                                 # what the shell actually exported
```

## ROS 2

### The ROS 2 tree as it is on this branch

Everything above counts the **ROS 1** XML tree, and that is still what the page owns. The ROS 2 tree is
no longer a plan, so it gets a factual description rather than a wish:

- **Location and entry point.** The ROS 2 launch tree is `launch/**` (`*.launch.py` at this directory's root,
  in `include/` and in `debug/` — task-83 dissolved `launch/`), and the product enters it at
  `open_mower.launch.py`. On this branch that tree **is** the product launch tree: a start that names a
  file by path proves the file parses, not that the package resolves.
- **The three kinds of switch survive, in a different spelling.** The abort / default / empty-string
  distinction the ROS 1 table above is built on is re-expressed by `om_env.py`, which reads the same
  `OM_*` names and refuses a missing or malformed one the way `$(env)` does. The names themselves are
  pinned in `OM_ENV_NAMES.txt` — in the harness area at `team/tools/launch/` since task-256, because it
  is the input of a checker CI does not invoke — generated from the ROS 1 tree, and the ROS 2 tree is
  checked against that record — so the env matrix on this page and the ROS 2 tree cannot quietly
  disagree. That sentence is now literally true: `check` **opens** the record it is given (task-86,
  LAUNCH-PARITY F12 — it used to accept the path and re-derive both trees instead, which made the file
  decoration). It also compares the record against a fresh scan of the surviving XML. **Since task-83 the
  live form is `check <launch dir> <launch dir> OM_ENV_NAMES.txt --frozen-record`**: the XML-removal froze the
  record as the pinned contract, so a record name no surviving XML reads is *era*, not staleness, but the ROS
  2-vs-record name check (DROPPED/ADDED/kinds) and the guard that a surviving XML may read nothing outside the
  record both stay enforced. The whole-XML-era check form stays correct against an extraction of the removal
  commit `27eb49254a6a`; pointing it at the post-removal tree fails by design (that is the era rationale, not a
  regression). The record argument is
  not optional, a missing or unreadable one exits **2** — could not ask — rather than passing, and an empty or
  nonexistent scanned tree now also exits **2** rather than answering vacuously.
- **Two variants, not one graph.** `OM_HW_SIMULATION` selects the simulation or hardware branch and
  `OM_DRIVE_ESC_TYPE` selects an include file by name. The expected-node lists are therefore
  **per variant**: `team/epic/epic-1-ros2/tools/EXPECTED_NODES.simulation.txt` and
  `team/epic/epic-1-ros2/tools/EXPECTED_NODES.hardware.txt` (they sat in `launch/tools/` until the
  owner ruling of 2026-12-16 moved them out of the repository, board task-144) are
  generated by executing the launch definition for that variant, so mutually exclusive branches are
  never merged into one list. `EXPECTED_NODES.txt` beside them is the union and is a review aid, not a gate
  input — no single graph satisfies it.
  The `xbot_monitoring` row of that graph also carries a launch-derived **parameter** (owner rule,
  task-93): `e3kv_enabled = (not truthy(OM_HW_SIMULATION)) and (OM_RADIO_MODE == 'split')` — false in
  simulation, where no `/radio_bridge` exists to answer the schedule service, true only on split-radio
  hardware (the H6-joined pair), false for `direct`. The node's own declaration defaults to `true`, so
  a standalone node keeps hardware behavior; it is the launch tree that turns the feature off, never
  the node default.
  The same name now selects one more launch-derived **parameter** (owner sign-off, task-125,
  2026-12-12): on the simulation shape only, `include/_move_base.launch.py` appends a SECOND
  parameter source — after the yaml sources, so it wins for the name it names — setting
  `FTCPlanner.kp_lat` to 1.0; see the `SIM-SCOPED kp_lat OVERRIDE` block in that file. The
  hardware shape adds nothing: the robot keeps `params/mower_ftc_local_planner.yaml`'s 4.0, and
  the `DockingFTCPlanner` instance is never second-sourced. Measured basis: the T124 sweeps
  (`acceptance/T124/FINDINGS.md` §3a/§6); live param-dump proofs: `acceptance/T126`. The
  expected-node lists carry the move in one column — `controller_server`'s param-sources
  count 5→6 — regenerated with the change (derived-artifact rule above).
- **The lists are derived artifacts.** A hand-edited expected-node list stops being a check; a change
  anywhere under `launch/**`'s `*.launch.py` is not finished until the lists are regenerated from it.
- **No launch-side instrument lives in this repository any more — and the gates still run.** The
  dependency cross-check and the pinned lists it reads sat in `tools/` **here** and were the branch
  runner's eleventh step; the owner ruling of 2026-12-16 (board task-144 — "the tools at
  src/open_mower/launch/tools might be useful but they should live not in the repository") moved them
  to `team/epic/epic-1-ros2/tools/`, where the round driver runs the cross-check against the worktree
  and a `SHA256SUMS` manifest holds the lists. The instruments nothing in CI invokes — the node-list
  generator, the
  environment-parity checker and the readiness gate — had already been moved out of the repository by task-256
  (`TEAM.md` §5 rule 19) to the harness area at `team/tools/launch/`. `stub_graph.launch.py` and
  `stub_node.py`, which existed only to stand up a graph for the readiness gate, were deleted: test
  scaffolding does not ship in the product tree. What is left in `launch/` is the launch tree itself.
- **The sim graphs include the simulation again.** The two paragraphs above this list count the ROS 1 tree,
  and they are right about it: `sim_mower_logic.launch:6` and `sim_navigation.launch:5` include
  `mower_simulation`'s own `_mower_simulation.launch`. The ROS 2 twins did **not** — they included
  `_move_base` and `_teleop` and nothing else, so `sim_navigation` started a navigation stack with nothing
  simulating a mower under it, and the only trace that the entry ever had a simulated board was this page
  (LAUNCH-PARITY F4). They now include `mower_simulation/launch/_mower_simulation.launch.py`, the twin that
  task-86 added, at the same place in the include graph. Both of its entries are **inert** at this tip by
  the rule in [`../../../AGENTS.md`](../../../AGENTS.md): `mobile_robot_simulator` is not in the dev pin
  (`ros2 pkg prefix` → not found), and this branch does not build `mower_simulation`'s own node
  (`src/mower_simulation/CMakeLists.txt:9-15` — the target is undeclared because the node runs a
  `dynamic_reconfigure` server and that has no Jazzy release). Restoring the include puts the graph back;
  it does not make the simulation run, and the page that would claim otherwise should be read with suspicion.
- **What is still not true.** The product start does not come up on this branch: the transcription names
  packages the branch does not build. A green gate against stubs is not a bring-up.

### Environment names that have no ROS 1 counterpart, and how that is allowed

`OM_HWCOMMPUB` (default `False`) is read by `launch/include/_comms.launch.py` and twice by
`launch/include/_gps.launch.py`, and feeds the `hwcomm_publish` parameter — the H5 radio-bridge
addition. **No ROS 1 XML ever had it**, so the generated record cannot contain it and the ROS 2 tree
cannot be compared against a record that omits it: the check reported `ADDED: ['OM_HWCOMMPUB']` and
exited **1** (LAUNCH-PARITY F12), which is the correct verdict for an unrecorded addition and the wrong
verdict for a decided one. The record therefore has a marked section, and this page is where the
decision is written:

| name | where it is recorded | what makes it legitimate |
|---|---|---|
| `OM_GZ_T_WORLD_MAP_Z` | a `+`-prefixed row in `OM_ENV_NAMES.txt` (kind `comment-only`) | read by the **node**, not by the launch — `mower_gazebo`'s `pose_mirror.cpp` takes it through `std::getenv` as the `t_world_map_z` default (M3a/85c820d; the R164 carry: "datum law … must ride the env-parity surface (OM_ENV_NAMES)"). Its `+` row lands at task-165 because the pairing rule comment in `include/_comms_sim.launch.py` puts the NAME onto the launch tree's comment surface, and env_parity counts a comment mention as a name — recording it is the honest closure of that carry |
| `OM_HWCOMMPUB` | a `+`-prefixed row in `OM_ENV_NAMES.txt` — the only hand-written rows in that file, and `check` fails if the name stops being read | the H5 ladder step (`team/epic/epic-1-ros2/acceptance/H4/`, `H5/`), and `src/lib/xbot_driver_gps/package.xml` naming the parameter it forwards |
| `OM_SIM_INITIAL_POSE_X` | a `+`-prefixed row in `OM_ENV_NAMES.txt` | board task-165 / owner order 2026-12-28 ("set initial imulation pose trough bench.env / default z is 0.5") — the sim start pose of `include/_comms_sim.launch.py`, which ROS 1 never named (the ROS 1 XML had no `initial_pose_*` at all; the values were ROS 2-port hard-codes) |
| `OM_SIM_INITIAL_POSE_Y` | a `+`-prefixed row in `OM_ENV_NAMES.txt` | same decision, same file; default `3.0` keeps the pre-task-165 hard-code |
| `OM_SIM_INITIAL_POSE_Z` | a `+`-prefixed row in `OM_ENV_NAMES.txt` | same decision; default **`0.5`** per the owner order — the port's `30.0` hard-code died with it. The gazebo mirror ASSERTS the model at this z and the drop-to-rest is physics (`OM_GZ_T_WORLD_MAP_Z` default 0.0 = world floor is the map floor; the datum knob is only for a built world floor that differs: `datum = (world floor height in map frame) − sim start z`, `src/mower_gazebo/README.md`) |
| `OM_SIM_INITIAL_POSE_YAW` | a `+`-prefixed row in `OM_ENV_NAMES.txt` | same decision; default `0.0` keeps the pre-task-165 hard-code |

All four are read through `om_env.defaulted` (the `$(optenv NAME default)` form) and converted at
substitution — but with a **call-site guarded fallback**: an unparsable or empty spelling warns,
naming name/value/default, and the start continues on the launch default. That is the board's chosen
contract for a simulator start pose, and it is deliberately NOT the general typed-parameter contract
(`om_env`'s typed readers still refuse everywhere else, "Fix the value, not the launch") — see the
`_initial_pose` docstring in `include/_comms_sim.launch.py`.

A `+` row is how an addition says *"this was decided"*; a name that simply appears in the ROS 2 tree
still reads as `ADDED` and still fails, which is the whole value of the instrument — a rename is an
addition nobody decided.

### Bags: what `rosbag` became, and which half of the split policy did not survive

The ROS 1 recorder line is `rosbag record -j --split --duration 1h --max-splits 6 -o … -e <regex>`
(`include/_record.launch`). The ROS 2 recorder is the Jazzy CLI, run as an
`ExecuteProcess` in [`include/_record.launch.py`](include/_record.launch.py),
and the flag mapping is **measured against the pinned image's own `--help`**, not from upstream prose:

| ROS 1 | Jazzy (`ros2 bag record`) | status |
|---|---|---|
| `-e <regex>` | `--regex <regex>` (same short form, one value) | ported, and the pattern now has **two parts** (task-106): the ROS 1 alternation carried verbatim — `/heatmap/`, `/rosout_agg$`, `/move_base_flex/global_costmap/costmap_updates$`, `/move_base_flex/GlobalPlanner/potential$` — plus one **shape** alternation added by task-106 for the nav2 map-republish family: a topic whose **whole last path segment** is `costmap` or `layer` — optionally with a leading word joined by an underscore (`static_layer`, `uss_layer`) and the optional `_raw` / `_updates` suffixes — at any depth, with or without a host prefix. The ROS 1 **intent** is unchanged — keep the heavy map streams out of the diag bag — the names moved, the intent did not. The pattern is still a negated lookahead, i.e. an include filter that excludes, which is how the XML expressed it too |
| `--split --duration 1h` | `--max-bag-duration 3600` | ported (`-d`; seconds) |
| `--max-splits 6` | **no counterpart** | **not ported.** `--max-bag-files` is not an option in this Jazzy build, so splits accumulate instead of rolling. Nothing on a field machine bounds that directory except the deployment's own disk hygiene |
| `-j` (bz2) | `--compression-mode file --compression-format zstd` | **deliberately not used** — a different codec, chosen away from a parity fix |

The shape half of the pattern is deliberately future-covering: a topic whose whole last segment is a
`costmap`/`<layer>` republish spelling stays out of a diag bag **the day it appears**, not the day somebody
remembers to name it — while map-adjacent names that are *not* that spelling (`*/published_footprint`,
`/FTCPlanner/costmap_marker`) are measured to stay in, so the word `costmap` in a topic name is not itself a
drop. Wanting a costmap in a bag is not a reason to widen the regex: `OM_ENABLE_RECORDING_ALL` already runs an
unfiltered `-a` twin of the same recorder, writing `all_<prefix>` beside the diag bag — same artifact format,
and that is the gated way to ask for one.

The recorder is not theoretical here: the deployment turns it on (`OM_ENABLE_RECORDING=True` in the
owner's file `striga-container/striga.env:271`), so the leg runs in both product variants. Its argv was
run through that same file against a live publisher and a `/heatmap/*` publisher, and the bag listed the
first and not the second — transcript `team/epic/epic-1-ros2/acceptance/L86/raw/05-*`. The leg was re-run
as a mechanism experiment under task-106, and the stronger form is what the shape rule rests on: launched with
`ros2 launch` under the **era-only** pattern of the time, the same file dropped a publisher named **exactly**
like the era entry `/move_base_flex/global_costmap/costmap_updates` while keeping `/global_costmap/costmap_updates`
— the same leaf, no era host prefix — and a no-`--regex` control recorded both, which proves the era pattern
still fires and only its names have gone: transcript
`team/epic/epic-1-ros2/acceptance/T106/raw/step0-mechanism-experiment.txt`. The playback legs
of `test_playback`, `uss_slowdown_sim`, `debug/positioning` and `debug/slip` went the same way: the port
had them as `Node(package="rosbag2_cli", executable="rosbag2")` with Noetic flags, `rosbag2_cli` is not
a package in the pin, and `--use-sim-time` is not a play flag (`raw/06`) — they are now `ros2 bag play`
processes with `--clock`, `--start-offset`, `--rate`, `--playback-duration`, `-i`, `--topics`.

`use_sim_time` is the other half of `--clock`, and it belongs to the nodes: the four graphs whose XML set
it at global scope (`debug/mbf.launch:2`, `debug/positioning.launch:6`, `debug/slip.launch:6`,
`uss_slowdown_sim.launch:71`) had it dropped entirely in the port (F5). ROS 2 has no global parameter, so
it is set per node, and where a bag-driven graph reaches an include the value crosses as a declared launch
argument (`_localization.launch.py`, `_move_base.launch.py`, default `false` — the product graph never set
it in the XML, and still does not).

### The parameter files the port hands to nodes, and which of them are still ROS 1-shaped

The sanctioned divergence list allows a parameter file's **format** to differ where the values match. That
sentence was covering half the list, so the list is written out (measured per file at this tip; the audit's
wrapper audit is `LAUNCH-PARITY/raw/06`):

| handed to a ROS 2 node as `parameters=[…]` | has a `ros__parameters` wrapper? |
|---|---|
| `params/twist_mux_topics.yaml`, `params/nav2_*.yaml` (5), `params/mower_ftc_local_planner.yaml`, `params/docking_ftc_local_planner.yaml`, `params/hardware_specific/STRIGA/comms_params.yaml` | **yes** — rclcpp reads them |
| `params/hardware_specific/STRIGA/{drive4x4,hoverboard4x4,odrive4x4,split_gps_params,direct_gps_params,radio_params}.yaml`, all five `params/gamepads/*.yaml`, `params/uss_costmap_params.yaml` | **no** — ROS 1-shaped; rclcpp refuses an unwrapped file with *"root parameter namespace must be a fully-qualified node name"*, so the node that is handed one does not come up |

The second row is the state of the port, not a bug in the checker: those entries name real files and real
nodes, and the files have to be wrapped (or the nodes given inline parameters) before those graphs can
start. `params/hardware_specific/STRIGA/urdf.xml` is a different class again — it is read as a **string**
into `robot_description` by `_move_base.launch.py`, so it has no wrapper to acquire.

### The nav2 costmap files — the era's multi-level costmap, restored (task-133)

The two costmaps the graph runs on are `params/nav2_global_costmap.yaml`
(`global_costmap.global_costmap`) and `params/nav2_local_costmap.yaml`
(`local_costmap.local_costmap`). The map builder's three track tiers — mowing `0.0`, navigation
`0.25`, prohibited `1.0`, plus the `cv::blur(5×5)` that makes the edges smooth — reach those files
as int8 costs 0 / ≈24 / 100 and a ramp. Whether a costmap **keeps** them is one flag, and the port
had lost it; the measurement is `acceptance/T131/FINDINGS.md`, the fix is task-133:

| parameter | where nav2 reads it | value | lineage |
|---|---|---|---|
| `trinary_costmap` | the **costmap node** — nav2 jazzy's `StaticLayer` reads the same bare key on the node, *not* under `static_layer:` (the era read it under `<costmap>/static_layer/…`: a different host, a different namespace, the same key — both placements are true of their own tree) | `false` | era `costmap_common_params.yaml:9-10`, loaded into **both** namespaces (`_move_base.launch:14-15`); era param dumps live-False (`epic-0 acceptance/T1.2/roslaunch.log:97,117`). The port carried no line → nav2's default `true` collapsed every output grid to exactly `{0,100}` (measured cell-for-cell, T131 §3.2-3.3; one-variable A/B at the pin 2 → 73 distinct values, T131 §3.4). Restored at node level in both files. |
| `track_unknown_space` | the costmap node (`Costmap2DROS`) | `false` | the port wrote it under `static_layer:` where nav2 does not read it (inert); moved to the read position, value unchanged. The era set it in no costmap file. |

The **local** file's plugin set is now the era set exactly: `contact_layer` only. The era kept the
StaticLayer line commented (`local_costmap_params.yaml:17`, *"uncomment to see in local map global
bounds"*) and its runtime dump lists the local plugins as contact only
(`roslaunch.log:110`); the port's static registration was the deviation (T131 §5). `contact_layer`
stays because the era has it live there (`local_costmap_params.yaml:25`) — it is not a port-only
addition. Ultrasonic stays out of both eras' nav costmaps by the era comment on that same file — the
standalone `uss_costmap` node owns it (next section). `params/costmap_common_params.yaml` itself is
still an era leftover only the ROS 1 tree reads (the leftovers section below records the three era
costmap files as installed); its `trinary_costmap: false` line survives as the source of this row.
Not touched, deliberately: no inflation layer in either era, no per-track cost fields — those are
architect/owner design decisions, not parity items (T131 §6).

### The two gamepad graphs, and where the gamepad YAMLs actually go

`include/_teleop.launch.py` and `remote_gamepad_control.launch.py` had disagreed with each other
as well as with the XML (LAUNCH-PARITY F7, F8), so the truth is written once here:

* `_teleop.launch`: **one** `joy_teleop` node (`:29-31`) and **two** parameter files — the gamepad
  YAML (`:26`) and the `OM_EXT_GAMEPAD_PARAMS` overlay (`:27`). The port had turned the overlay
  into a second node, `joy_teleop_ext`, which put a second teleop node on the same `/teleop_joy`
  input. One node, both files, base first then overlay — the order that made the overlay overrule
  the base file in ROS 1.
* `remote_gamepad_control.launch`: **two** nodes, both `remote_joy`, one per `OM_GAMEPAD` guard, and
  nothing else. The port added a `joy_teleop` node that neither XML ever started; it is gone. The
  file's two top-level `rosparam … command="load"` lines are kept as comments because they are part
  of what the file says: they wrote into the ROS 1 **global parameter server**, which is how a gamepad
  YAML reached a teleop node started by a *different* launch run. ROS 2 has no global parameter
  server, so there is no equivalent at that site — the YAMLs belong to the graph that starts the node
  that reads them, which is the bullet above. If the remote-control case is supposed to run its own
  teleop node, that is a behaviour decision someone has to make deliberately (it would be a node the
  XML never had), and it is reported rather than assumed.
* Both graphs keep the XML's `required="true"` as `on_exit=Shutdown()`. The executable name is the
  Jazzy one, measured: `ros2 pkg executables joy_teleop` → `joy_teleop` (the XML's
  `joy_teleop.py` is a ROS 1 script name and is not an executable in this distro).


### The two ROS 2 files that disagree about the same ultrasonic costmap

`uss_slowdown_sim.launch.py` used to start its costmap inside `namespace="costmap"` while its own replay
and record topic lists named `/uss_costmap/costmap/…`, and `include/_move_base.launch.py` had already
removed that namespace for the same node with a written reason (the ROS 1 sub-namespace came from
`Costmap2DROS("costmap")` inside the node, not from launch). The namespace is gone from both, so the
lists name topics the graph has (F9). The two files still differ in **which package** they name for that
node — the sim graph keeps the XML's `costmap_2d/costmap_2d_node`, the product include uses
`nav2_costmap_2d` — and that difference is reported rather than unified: switching a sim bench to nav2's
lifecycle host is a behaviour decision, and `costmap_2d` is not installed in the dev pin anyway
(`ros2 pkg prefix costmap_2d` → not found), which makes the sim entry inert by the rule in
[`../../../AGENTS.md`](../../../AGENTS.md).

### Who plans and who drives — NavfnPlanner plans, FTC drives (task-131 probe, `acceptance/T132/FINDINGS.md`)

One paragraph, pasted from the probe's §7, because the split is the thing owners and screenshots
keep misreading (who builds the path to the dock):

> In both the old (ROS 1) system and this one, the path to the dock is drawn by the *global
> planner*, and FTC is the *driver* that follows it. FTC has never computed the route — it receives
> one, republishes it on its own topic (which is why screenshots and bags show the plan "coming
> from FTC"), and its crashes-and-retries cycle is what makes the plan look like it keeps being
> rebuilt "by FTC": each retry simply asks the planner again from where the robot now stands.
> In the old system the planner was `GlobalPlanner` — nobody wrote "NavFn" anywhere in the launch
> files, but GlobalPlanner *is* a wrapper around the same NavFn wavefront algorithm. The ROS 2
> port couldn't install the old GlobalPlanner package (it doesn't exist for Jazzy), so it names
> NavFn directly, in writing, with the reasoning recorded in the params file. The only dock phases
> where no planner runs at all are the last two — the straight line into the station — and those
> are drawn by mower_logic itself, driving on the FTC controller tuned for docking
> (DockingFTCPlanner, final segment only). So seeing NavFN draw the dock approach is the port
> behaving *like the era did*, just with the planner's real name finally visible.

The tree facts behind it, at this tip: the era host `move_base_flex` loaded
`global_planner/GlobalPlanner` (`params/move_base_flex.yaml:2-3`, the only tuning key being
`GlobalPlanner.orientation_mode: 1`, carried behaviourally by `fillPathOrientations` since task-101);
this branch's `planner_server` names `nav2_navfn_planner::NavfnPlanner` in
`params/nav2_planner_server.yaml` with the lineage in that file's comments, and `controller_servers`
run `FTCPlanner` / `DockingFTCPlanner` — controllers only, no planner plugin. The era's replan host
(`planner_frequency: 1.0`) has no Jazzy twin; nothing on the port side makes NavFn "the dock builder"
any more than the era made GlobalPlanner so.

### The `xbot_positioning/` prefix — one private handle, one name restored, five still bare

**Mechanism first, because the wrong version of it is sitting in the launch tree as a comment.** ROS 1's
`xbot_positioning.cpp` declares `ros::NodeHandle n; ros::NodeHandle paramNh("~");` and puts **every** publisher
on `paramNh`. A private handle resolves against the **node name**, so the wire names carried the
`xbot_positioning/` prefix because that is what the launch called the node — no namespaced handle
(`ros::NodeHandle nh("xbot_positioning")`) was ever involved, which is what the comment above the new remap in
`launch/include/_localization.launch.py` claims. The remap is right; that sentence is a one-line comment
correction for a code task, and this page states the mechanism instead of editing the launch file.

**What the port did.** `include/_localization.launch.py` sets the **node name**
(`Node(package="xbot_positioning", executable="xbot_positioning", name="xbot_positioning", …)`) and no
namespace, and the node hands **seven** publisher names to `create_publisher(...)` relative to the node handle —
so each one of them goes out **unprefixed**. The launch tree's answer is a remap per name, and two of the seven
have one: `xb_pose_out` (repaired earlier) and `odom_3d_out` (this branch).

**The five still unrepaired, and the switch that would show them:** `odom_2d_out` behind `publish_2d_odom`;
`kalman_state`, `gps_vel`, `gps_baselink` and `debug_expected_motion_vector` behind `debug`. Both switches
default to `false` in `xbot_positioning.cpp`, `_localization.launch.py` passes `debug: False` inline, and
neither switch is set by the converted parameter copy
(`striga-container-ros2/mower_params-ros2/localization-ros2.yaml`). So they are latent: at this tip
`ros2 node info /xbot_positioning` lists `/xbot_positioning/odom_3d_out` and `/xbot_positioning/xb_pose` as the
node's only data publishers besides `/tf`
(`team/epic/epic-1-ros2/reviews/task-12-probes/rev297-E-xbot-positioning-node-info.txt`). Enable either switch
and the five go out unprefixed
while the entry points that use them spell the prefixed form — `launch/debug/positioning.launch.py` and
`launch/test_playback.launch.py` remap `/xbot_positioning/kalman_state`,
`/xbot_positioning/odom_2d_out` and `/xbot_positioning/debug_expected_motion_vector`, and
`rviz/playback.rviz` displays `/xbot_positioning/odom_3d_out`. **A remap whose "from" name is not a name the
node publishes binds to nothing**, which is how a name lost in a port survives every check and still ships.

**Why the lost `odom_3d_out` was not cosmetic.** `mower_logic` subscribes it **absolutely**
(`create_subscription<nav_msgs::msg::Odometry>("/xbot_positioning/odom_3d_out", …)` in `mower_logic.cpp`) and
then waits indefinitely for the first message in `run()`'s startup waits — the loop has no timeout, and the
readiness marker prints only after it, so "never ready" is the whole symptom. The state reporter
(`monitoring.cpp`, the part of `mower_logic` that feeds the app's state) subscribes the same name **relative**, so
a second consumer wanted it too. Measured on the production image before the remap: the bare `/odom_3d_out` had a
publisher, `/xbot_positioning/odom_3d_out` was not a known topic, the node printed its odom wait and the
readiness marker never printed. On the branch that adds
the remap, the prefixed name carries ~10 Hz odometry and that marker appears at 27 s. Transcripts:
`team/epic/epic-1-ros2/reviews/task-12-probes/` (`rev297-A-*`, `rev297-E-*`).

**The pinned lists cannot see this class of fault.** Their `publishes=` column pins **one designated topic per
node**, transcribed from the ROS 1 sources — the generator's own header says the column is read from source and
not observed. `xbot_positioning`'s row names `/xbot_positioning/xb_pose`, a name the port had already repaired,
so a **second** lost name is structurally invisible to the gate: the lists regenerated at the base and at the
remap commit are byte-identical, which is correct — a topic remap cannot change a node list — and blind. The
regeneration was done and re-run by a second role; the review records it as finding **M5** in
`team/epic/epic-1-ros2/reviews/task-12-sim-blade-rpm.md`. What would catch this is a per-name producer/consumer
cross-check that reads the remappings — nobody has such an instrument, and anything living under `team/tools/`
is not a gate (TEAM.md §5 rule 19), so say so when a green list is quoted as a green wire.

### What the package installs, and what it stopped installing

`../CMakeLists.txt` installs `launch params rviz config` into `share/open_mower`. Until task-223 the only
thing it left out was `tools/`, so **the ROS 1 XML tree rode into the ROS 2 package's install space**:
24 `.launch` files, `share/open_mower/launch/open_mower.launch` among them. That is not a cosmetic
problem. `ros2 launch <pkg> <name>` resolves the name by **exact match over the whole share directory,
with no extension appended** (`ros2launch/api/api.py`, `get_share_file_path_from_package`), so the
command `ros2 launch open_mower open_mower.launch` — which is the `CMD` in both `docker/Dockerfile` and
`docker/Dockerfile.proxy` — reached the **ROS 1 XML**, not `launch/open_mower.launch.py`. And
`launch/include/_move_base.launch` loads `params/move_base_flex.yaml` and
`params/global_planner_params.yaml` with two `rosparam` tags, which this branch deleted in `72eaacd`: an installed launch file
naming files the package does not ship.

**Before** (rule: `DIRECTORY launch params rviz config` + `PATTERN "tools" EXCLUDE`): 51 files under
`share/open_mower/launch/` — 24 ROS 1 XML, 24 `.launch.py`, `om_env.py`, and this page plus `AGENTS.md`.

**After** (same rule plus `PATTERN "*.launch" EXCLUDE`): **27** — 24 `.launch.py`, `om_env.py`, and the
two markdown files. `PATTERN` matches complete names at the end of the full path, so `*.launch` excludes
exactly the 24 ROS 1 files at any depth and no `.launch.py`. The acceptance line is the narrow one: **no
installed file carries a live `file=` / `rosparam` reference to a parameter file this branch deleted.**
`grep -rn move_base_flex install/` does **not** go to zero and is not the test — the string survives in
ROS 2 launch files (the provenance comments in `ros2/include/_record.launch.py` and
`ros2/uss_slowdown_sim.launch.py`), in the
nav2 parameter files' provenance comments, which name the deleted files *as deleted*, and in six rviz
configs.

**What changed at task-83 (dated 2026-12-10), and what did not.** The ROS 1 XML tree is no longer whole: 20 of
the 24 are deleted (removal ledger at the top of this page), and the four survivors are still **not installed** —
the `PATTERN "*.launch"` from task-223 is exactly what keeps the held specs out of the start command's reach. The
switch tables above and the abort / default / empty contract `om_env.py` reproduces were transcribed line by line
from the whole XML tree; the tree's last whole text is the era referent `git show 27eb49254a6a`, and this page
remains the transcription that owns the contract. The installed count over the moved tree is **again 27**: 24
`.launch.py`, `om_env.py`, and the two markdown files — same number as the task-223 reading by arithmetic
coincidence (24 XML out either way), which is why the probe, not the number, is the proof. Two related items are
recorded and not fixed here: `params/costmap_common_params.yaml`, `params/local_costmap_params.yaml` and
`params/global_costmap_params.yaml` are still installed although only the ROS 1 tree reads them, and
`src/mower_simulation/CMakeLists.txt` installs its own ROS 1 `launch/_mower_simulation.launch` from a
package this branch does build.

**Status of the numbers above:** the 51 was a reading of the rule; the 27 has been measured. A
`colcon build --merge-install` on `task/223-ros1-launch-install @ 653e66c` installed **27** files under
`share/open_mower/launch/` and **no `*.launch` from this package**, and the branch-verification runner on
that branch printed `BRANCH CHECK PASSED: 8 steps, every one exit 0.` with step 6
`Summary: 9 packages finished [2min 33s]`. The probe forms, the two that mislead, and the transcripts are in
[`AGENTS.md`](AGENTS.md). One correction that only a run could make: the install-wide
`find install -name '*.launch'` is not this package's probe — it still returns
`install/share/mower_simulation/launch/_mower_simulation.launch`, the second package's ROS 1 file, which is
a separate task.

### What still has to change in the port

- **`$(env)` has no direct equivalent in a Python launch file.** The seam has to be rebuilt as launch *arguments*
  with declared defaults, or as `EnvironmentVariable` substitutions — and the three-way distinction this page is
  built on (abort / default / empty) is exactly what a well-declared argument can encode. **Port the distinction,
  not the syntax.**
- The file-naming variables (`OM_BODY`, `OM_DRIVE_ESC_TYPE`, `OM_RADIO_MODE`) are the ones worth redesigning rather
  than porting: in ROS 2 a missing file is still a hard error, and nothing in the port makes a typo in a
  path-building variable easier to diagnose.
- `botwheel_explorer.launch.py` already shows the target form for one vendored package; it is not a model for the
  product graph.
