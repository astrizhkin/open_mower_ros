# The launch tree — every switch, and which ones stop roslaunch

**Tier: contract.**

**A decision, written down so the next reader knows it was not an accident:** this page owns the include-by-include
and switch-by-switch detail. [`../README.md`](../README.md) is the entry point and keeps its summary of the product
graph; it links here rather than repeating this matrix. Two copies of an env-var table in one repository drift, and
this repository has already shown that failure mode twice.

## Three kinds of switch, and they fail differently

Counted over the 24 `.launch` files under this directory on `HW_0.1.X_ROS2 @ 1a98b87`. **Keep these three columns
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
([`_gps.launch:33`](include/_gps.launch#L33) — `arg name="robot_id" default="$(optenv ROBOT_ID)"`, documented as
*"First chars of `/etc/machine-id`"*). Several of those are guarded by an `if` that tests the same variable for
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
  `OM_ACCEL_BIAS_Y`, `OM_ACCEL_BIAS_Z` appear only inside a multi-line XML comment
  ([`_localization.launch:10-12`](include/_localization.launch#L10)). A grep counts them; roslaunch does not. They
  are excluded from the 51.
- **A fifth syntax is not matched by a `$(env X)` search at all:** `$(eval env('X') == '…')`, used in five places —
  the `OM_GAMEPAD` groups ([`_teleop.launch:2,19`](include/_teleop.launch#L2),
  [`remote_gamepad_control.launch:2,10`](remote_gamepad_control.launch#L2)) and the radio group
  ([`_gps.launch:32`](include/_gps.launch#L32)). Same variable, different spelling, and it is the guard rather than
  the value that reads it.
- **Guarded vs unguarded is decided per occurrence**, by whether the enclosing tag carries `if=`/`unless=`. A
  variable used both ways is counted as guarded; none of the 51 is used both ways.

## Four variables do not hold values — they name files

This is the sharpest hazard in the tree. A typo in these is not a wrong value, it is a missing file:

| variable | what it selects | where |
|---|---|---|
| `OM_BODY` | a **directory** under `params/hardware_specific/` | [`_comms.launch:9`](include/_comms.launch#L9), [`_gps.launch:12`](include/_gps.launch#L12), [`_move_base.launch:3`](include/_move_base.launch#L3), [`_hoverboard4x4.launch:2-3`](include/_hoverboard4x4.launch#L2), [`_odrive_can4x4.launch:2-3`](include/_odrive_can4x4.launch#L2) |
| `OM_DRIVE_ESC_TYPE` | an **include file**, by name: `_$(env OM_DRIVE_ESC_TYPE).launch` | [`_comms.launch:46`](include/_comms.launch#L46) |
| `OM_RADIO_MODE` | a **params file**: `$(env OM_BODY)/$(env OM_RADIO_MODE)_gps_params.yaml` | [`_gps.launch:12`](include/_gps.launch#L12) — and it also guards the radio group at [`:32`](include/_gps.launch#L32) |
| `OM_MAP_FILENAME` | a map file | [`open_mower.launch:19`](open_mower.launch#L19) |

**The valid values are fixed by what exists in the tree.** `OM_DRIVE_ESC_TYPE` ∈ {`hoverboard4x4`, `odrive_can4x4`}
— those are the only two includes that match the pattern. `OM_RADIO_MODE` ∈ {`direct`, `split`} — those are the only
two `*_gps_params.yaml` files present. `OM_BODY` has exactly one value in this repository, `STRIGA`. **None of these
is validated anywhere; a wrong value is a roslaunch file-not-found, not a configuration error.**

## The include tree

| include | what it starts | switches it reads | selected by |
|---|---|---|---|
| [`_comms.launch`](include/_comms.launch) | `mower_comms` (`:8`, `unless` `OM_NO_COMMS`), `antislip` (`:19`), `uss_slowdown_costmap` (`:28`), then two includes | `OM_NO_COMMS`, `OM_EXT_COMMS_PARAMS`, `OM_WHEEL_RADIUS_M`, `OM_WHEEL_SEPARATION_M`, `OM_ENABLE_MOWER`, `OM_DRIVE_ESC_TYPE`, `OM_NO_GPS` | `OM_HW_SIMULATION` false ([`open_mower.launch:6`](open_mower.launch#L6)) |
| [`_comms_sim.launch`](include/_comms_sim.launch) | `mower_comms_sim` **named `mower_comms`** (`:8`) — the simulator takes the real node's name | same geometry/enable switches, plus hard-coded `initial_pose_*` (`:18-21`) | `OM_HW_SIMULATION` true ([`open_mower.launch:7`](open_mower.launch#L7)) |
| [`_gps.launch`](include/_gps.launch) | `xbot_driver_gps` (`:9`), and in `split` mode `xbot_radio` (`:35`) + `radio_bridge` (`:49`); conditionally `_ntrip_client.launch` (`:7`) | `OM_EXT_GPS_PARAMS`, `OM_GPS_*`, `OM_USE_RELATIVE_POSITION`, `OM_DATUM_*`, `OM_RADIO_MODE`, `OM_RADIO_*`, `OM_EXT_RADIO_PARAMS`, `ROBOT_ID`, `OM_USE_NTRIP` | `OM_NO_GPS` false — it is included from `_comms.launch:48`, not from the top level |
| [`_ntrip_client.launch`](include/_ntrip_client.launch) | `ntrip_client_node`, `respawn="true" respawn_delay="10"` (`:28`) | five no-default `OM_NTRIP_*` as `arg` defaults (`:6-11`), two `OM_NTRIP_RECONNECT_*` with defaults (`:12-13`) | `$(env OM_USE_NTRIP)` true ([`_gps.launch:7`](include/_gps.launch#L7)) |
| [`_hoverboard4x4.launch`](include/_hoverboard4x4.launch) | `hoverboard_driver` + `controller_spawner` **twice**, in `front` and `rear` namespaces (`:7-18`) | `OM_BODY` (twice), `OM_EXT_DRIVE_PARAMS` | `OM_DRIVE_ESC_TYPE=hoverboard4x4` |
| [`_odrive_can4x4.launch`](include/_odrive_can4x4.launch) | `odrive_ros_control_node` (`:12`), `controller_spawner` (`:18`) | `OM_BODY`, `OM_EXT_DRIVE_PARAMS` | `OM_DRIVE_ESC_TYPE=odrive_can4x4` |
| [`_localization.launch`](include/_localization.launch) | `xbot_positioning`, **`required="true"`** (`:2`) | `OM_EXT_LOCALIZATION`; `max_gps_accuracy` hard-coded `0.2` (`:7`) | every product graph |
| [`_move_base.launch`](include/_move_base.launch) — **the ROS 1 include** | `mbf_costmap_nav` **`required="true"`** (`:12`), `move_base_legacy_relay.py` (`:24`), `robot_state_publisher` (`:6`), a standalone `costmap_2d_node` named `uss_costmap` (`:33`) | `OM_BODY` / `OM_EXT_URDF` for `robot_model` (`:3-4`) | `open_mower.launch:9`, `move_around.launch:6`, `sim_*.launch` |
| [`ros2/include/_move_base.launch.py`](ros2/include/_move_base.launch.py) — **the ROS 2 include: the navigation graph the product start reaches on this branch** | `robot_state_publisher` (node name `rob_st_pub`), `controller_server` (pkg `nav2_controller`) and `planner_server` (pkg `nav2_planner`) — both `LifecycleNode` with `autostart=True` — and a standalone `nav2_costmap_2d` node named `uss_costmap`. **No `mbf_costmap_nav`, no legacy relay, no ROS 1 `costmap_2d` node.** Parameters come from the `nav2_*` files in `params/`, not the ROS 1 costmap yamls | none read directly: `om_env` resolves `OM_BODY` / `OM_EXT_URDF` for the URDF and exits 2 if that file is missing | `launch/ros2/open_mower.launch.py` (unconditional include) |
| [`_teleop.launch`](include/_teleop.launch) | `joy_node` + a teleop node, **both `required="true"`** (`:3,8,20,29`) | `OM_GAMEPAD` selects `xbox360` vs everything else (`:2,19`); `OM_EXT_GAMEPAD_PARAMS` | `OM_TELEOP_ENABLED` (default `True`, [`open_mower.launch:14`](open_mower.launch#L14)) |
| [`_record.launch`](include/_record.launch) | two `rosbag record` nodes | `OM_ENABLE_RECORDING`, `OM_ENABLE_RECORDING_ALL`, `RECORDINGS_PATH` | included unconditionally; the nodes are `if=`-guarded |
| [`_rosbridge.launch`](include/_rosbridge.launch) | one line: includes `rosbridge_server/rosbridge_websocket.launch` | none | the remote graphs |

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
  `$(eval env('OM_GAMEPAD') == 'xbox360')` (`:2,19`) and as a value inside a file name at
  [`:27`](include/_teleop.launch#L27): `file="$(env PARAMS_PATH)/$(env OM_GAMEPAD)_$(env OM_EXT_GAMEPAD_PARAMS)"`.
  **`OM_EXT_GAMEPAD_PARAMS` is not a path — it is a filename suffix**, unlike every other `OM_EXT_*`, which is a
  complete path relative to `PARAMS_PATH`. Same naming, different contract.

## The override seam is not one seam

The `OM_EXT_*` variables look uniform and are not. Two different shapes appear:

- **Either/or.** For comms and GPS, the in-repo file is loaded **`unless`** the override is set:
  `<rosparam unless="$(eval optenv('OM_EXT_COMMS_PARAMS')!='')" file="…/hardware_specific/$(env OM_BODY)/comms_params.yaml"/>`
  ([`_comms.launch:9`](include/_comms.launch#L9)) with the override at [`:10`](include/_comms.launch#L10). **Setting
  the override removes the in-repo parameters entirely** — it does not layer on top of them. Same shape for GPS at
  [`_gps.launch:12`](include/_gps.launch#L12).
- **Layered on top.** For the drive stack, both in-repo files load and the override is added afterwards:
  `drive4x4.yaml` then `hoverboard4x4.yaml` then the `OM_EXT_DRIVE_PARAMS` file, all with `command="load"`
  ([`_hoverboard4x4.launch:2-5`](include/_hoverboard4x4.launch#L2)). Here the override genuinely wins key-by-key,
  and **the order of the two in-repo files decides which one wins where they overlap.**

A reader who assumes one shape for all six seams will reason wrongly about which file a deployed machine is actually
reading.

## The top-level graphs

| graph | includes | purpose |
|---|---|---|
| [`open_mower.launch`](open_mower.launch) | `_record` (`:2`), `_comms`/`_comms_sim` (`:6-7`), `_move_base` (`:9`), `_localization` (`:10`), `_teleop` inside an `OM_TELEOP_ENABLED` group (`:14-15`) | the product graph |
| [`move_around.launch`](move_around.launch) | `_comms`, `_move_base`, `_localization`; `_record` **commented out** (`:8`) | drive without mower logic |
| [`gamepad_and_gps.launch`](gamepad_and_gps.launch) | `_comms`, `_localization`, `_record` | GPS + teleop bring-up |
| [`gamepad_remote_control.launch`](gamepad_remote_control.launch) | `_comms`, `_localization`, `_teleop` | gamepad control |
| [`remote_gamepad_control.launch`](remote_gamepad_control.launch) | reads `OM_GAMEPAD` and `OM_EXT_GAMEPAD_PARAMS` directly (`:2,10,16,17`) | the remote-side gamepad graph |
| [`remote_rviz.launch`](remote_rviz.launch) | no includes | RViz only |
| [`sim_mower_logic.launch`](sim_mower_logic.launch) | `mower_simulation/launch/_mower_simulation.launch` (`:6`), `_move_base`, `_teleop` | simulation |
| [`sim_navigation.launch`](sim_navigation.launch) | the same three (`:5-7`) | simulation |
| [`test_playback.launch`](test_playback.launch) | no includes | rosbag playback; owned by the `mower_utils` page |
| [`uss_slowdown_sim.launch`](uss_slowdown_sim.launch) | no includes; references `urdf.xml` | USS slowdown bench |
| [`debug/mbf.launch`](debug/mbf.launch) | `_move_base` only (`:6`) | planner alone |
| [`debug/positioning.launch`](debug/positioning.launch) | `_localization` only (`:9`) | positioning alone |
| [`debug/slip.launch`](debug/slip.launch) | no includes | antislip bench |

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

- **Location and entry point.** The ROS 2 launch tree is `launch/ros2/**`, and the product enters it at
  `open_mower.launch.py`. On this branch that tree **is** the product launch tree: a start that names a
  file by path proves the file parses, not that the package resolves.
- **The three kinds of switch survive, in a different spelling.** The abort / default / empty-string
  distinction the ROS 1 table above is built on is re-expressed by `om_env.py`, which reads the same
  `OM_*` names and refuses a missing or malformed one the way `$(env)` does. The names themselves are
  pinned in `OM_ENV_NAMES.txt` — in the harness area at `team/tools/launch/` since task-256, because it
  is the input of a checker CI does not invoke — generated from the ROS 1 tree, and the ROS 2 tree is
  checked against that record — so the env matrix on this page and the ROS 2 tree cannot quietly
  disagree.
- **Two variants, not one graph.** `OM_HW_SIMULATION` selects the simulation or hardware branch and
  `OM_DRIVE_ESC_TYPE` selects an include file by name. The expected-node lists are therefore
  **per variant**: `tools/EXPECTED_NODES.simulation.txt` and `tools/EXPECTED_NODES.hardware.txt` are
  generated by executing the launch definition for that variant, so mutually exclusive branches are
  never merged into one list. `tools/EXPECTED_NODES.txt` is the union and is a review aid, not a gate
  input — no single graph satisfies it.
- **The lists are derived artifacts.** A hand-edited expected-node list stops being a check; a change
  anywhere under `launch/ros2/**` is not finished until the lists are regenerated from it.
- **The launch-side instruments split in two places.** In `tools/` **here** sit the two the branch
  runner invokes: the dependency cross-check (step 8) and the deployed-params freshness check (step 9),
  plus the pinned lists they read. The instruments nothing in CI invokes — the node-list generator, the
  environment-parity checker and the readiness gate — were moved out of the repository by task-256
  (`TEAM.md` §5 rule 19) to the harness area at `team/tools/launch/`. `stub_graph.launch.py` and
  `stub_node.py`, which existed only to stand up a graph for the readiness gate, were deleted: test
  scaffolding does not ship in the product tree.
- **What is still not true.** The product start does not come up on this branch: the transcription names
  packages the branch does not build. A green gate against stubs is not a bring-up.

### What the package installs, and what it stopped installing

`../CMakeLists.txt` installs `launch params rviz config` into `share/open_mower`. Until task-223 the only
thing it left out was `tools/`, so **the ROS 1 XML tree rode into the ROS 2 package's install space**:
24 `.launch` files, `share/open_mower/launch/open_mower.launch` among them. That is not a cosmetic
problem. `ros2 launch <pkg> <name>` resolves the name by **exact match over the whole share directory,
with no extension appended** (`ros2launch/api/api.py`, `get_share_file_path_from_package`), so the
command `ros2 launch open_mower open_mower.launch` — which is the `CMD` in both `docker/Dockerfile` and
`docker/Dockerfile.proxy` — reached the **ROS 1 XML**, not `launch/ros2/open_mower.launch.py`. And
`launch/include/_move_base.launch:18` and `:21` load `params/move_base_flex.yaml` and
`params/global_planner_params.yaml`, which this branch deleted in `72eaacd`: an installed launch file
naming files the package does not ship.

**Before** (rule: `DIRECTORY launch params rviz config` + `PATTERN "tools" EXCLUDE`): 51 files under
`share/open_mower/launch/` — 24 ROS 1 XML, 24 `.launch.py`, `om_env.py`, and this page plus `AGENTS.md`.

**After** (same rule plus `PATTERN "*.launch" EXCLUDE`): **27** — 24 `.launch.py`, `om_env.py`, and the
two markdown files. `PATTERN` matches complete names at the end of the full path, so `*.launch` excludes
exactly the 24 ROS 1 files at any depth and no `.launch.py`. The acceptance line is the narrow one: **no
installed file carries a live `file=` / `rosparam` reference to a parameter file this branch deleted.**
`grep -rn move_base_flex install/` does **not** go to zero and is not the test — the string survives in
ROS 2 launch files (`ros2/include/_record.launch.py:22`, `ros2/uss_slowdown_sim.launch.py:48-49`), in the
nav2 parameter files' provenance comments, which name the deleted files *as deleted*, and in six rviz
configs.

**What did not change.** The ROS 1 XML tree is still in the source tree, and this page still owns it: the
switch tables above, and the abort / default / empty contract `om_env.py` reproduces, are transcribed
from those files line by line. §7.3.2 allows migration material on the integration branch and forbids it
crossing into `WORKING_BRANCH`, so the tree stays here and is **not installed**; deleting it from the
branch is a separate task, and it must land before any final port is cut. Two related items are recorded
and not fixed here: `params/costmap_common_params.yaml`, `params/local_costmap_params.yaml` and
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
