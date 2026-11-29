# open_mower

**Purpose.** This package contains no code. It is the **launch orchestration and the parameter set for
the whole mower stack**: `launch/open_mower.launch` is the one file the robot runs, and every node in the
product is either declared in it or included by it. `CMakeLists.txt:104-109` calls `catkin_package()`
with every argument commented out and declares no target and no install rule, so `$(find open_mower)`
resolves to this source directory.

Read this page before changing **what starts, in what combination, or with which parameters**.

## What is in here

| path | what it is |
|---|---|
| `launch/open_mower.launch` | the product bring-up — the only launch file the robot runs |
| `launch/include/` | the pieces it composes: comms, sim comms, move_base, localization, teleop, GPS, recording, ESC drivers |
| `launch/*.launch` | developer and diagnostic entry points, not the product path — table near the bottom |
| `launch/debug/` | single-subsystem bag replays (`mbf`, `positioning`, `slip`) |
| `params/` | costmap, planner, twist_mux, gamepad and per-body hardware parameters |
| `rviz/` | display configs. No launch file in the product path starts rviz |
| `config/mower_config.sh.example` | sample of the env file; the live env file lives on the machine, not in the repo |

## The product graph

`launch/open_mower.launch` composes five includes, then declares its own nodes:

```
open_mower.launch
├─ _record.launch          :2    rosbag recorder, only if OM_ENABLE_RECORDING[_ALL]  (_record.launch:13,16)
├─ _comms.launch           :6    unless OM_HW_SIMULATION — real low-level board
│    ├─ _$(OM_DRIVE_ESC_TYPE).launch   _comms.launch:46   (odrive_can4x4 | hoverboard4x4)
│    └─ _gps.launch        _comms.launch:48   unless OM_NO_GPS
├─ _comms_sim.launch       :7    if OM_HW_SIMULATION — mower_comms_sim, GPS commented out (_comms_sim.launch:24)
├─ _move_base.launch       :9    robot_state_publisher, move_base_flex (required), legacy relay, uss_costmap
├─ _localization.launch    :10   xbot_positioning (required)
└─ _teleop.launch          :15   if OM_TELEOP_ENABLED (default True)      ← the switch added by T1.0
```

Declared inline in the same file: `map_service` `:18`, `mower_logic` `:28`, `slic3r_coverage_planner`
`:83`, `twist_mux` `:85`, `xbot_monitoring` `:91`, `heatmap_generator` `:102` (only when
`OM_HEATMAP_SENSOR_IDS` is set), `xbot_remote` `:106`, `monitoring` `:110`.

## The two switches that change what starts

### `OM_HW_SIMULATION` — default `False` (`launch/open_mower.launch:6-7`)

Picks `_comms.launch` (the real board) or `_comms_sim.launch`. The sim branch runs
`pkg="mower_simulation" type="mower_comms_sim"` **under the node name `mower_comms`**
(`_comms_sim.launch:8`) and seeds a fixed starting pose (`:18-21`); it does not start GPS
(`:24`, commented out). Node names and topics are otherwise the same as on the robot, which is what
makes a sim run mean something.

### `OM_TELEOP_ENABLED` — default `True` (`launch/open_mower.launch:14-16`)

**Why it exists.** `_teleop.launch` starts `joy` and `joy_teleop` with `required="true"` in *both* of its
gamepad branches (`_teleop.launch:3,8` when `OM_GAMEPAD=xbox360`, `:20,29` otherwise). `joy_node` needs a
device under `/dev/input`; where there is none it exits, and a `required` node exiting takes the whole
roslaunch down. So `open_mower.launch` could not be started at all on a machine without a gamepad —
which is every container this team runs.

The switch is **opt-out**: unset or `True` keeps the robot exactly as it was; a test sets `False`.
Resolved with roslaunch's own `XmlLoader` (graph only, no nodes started):

| `OM_TELEOP_ENABLED` | sim path nodes | `joy` / `joy_teleop` | `required` nodes |
|---|---|---|---|
| unset | 16 | present | 4 |
| `True` | 16 — identical list to unset | present | 4 |
| `False` | 14 | absent | 2 |

On the hardware path (`OM_HW_SIMULATION` unset): 20 nodes / 4 `required` with the switch unset, 18 / 2
with it `False`. With the switch unset, the node list from this file is identical to the list from the
pre-change file, on both paths — the default is provably unchanged.

Side effect worth knowing: with `False`, **`OM_GAMEPAD` stops being required**. `_teleop.launch:2,19,26`
read it with `$(env …)`, which aborts roslaunch before any node starts, and those lines are never
reached.

## `required="true"` — one dead node ends the run

The product graph has exactly four `required="true"` nodes:

| node | where | how it dies |
|---|---|---|
| `joy` | `_teleop.launch:3` (xbox360) and `:20` (all other gamepads) | no device under `/dev/input` |
| `joy_teleop` | `_teleop.launch:8` / `:29` | same group as `joy` |
| `move_base_flex` | `_move_base.launch:12` | costmap / planner params fail to load |
| `xbot_positioning` | `_localization.launch:2` | EKF node exits at start-up |

When a stack dies at bring-up, read this list before blaming the node that died last — the one that
died first is usually the one that was `required`.

## The teleop data path — and what does **not** stop when teleop is off

```
gamepad → joy_node → /teleop_joy (_teleop.launch:21; the xbox360 branch has no remap and publishes
        /joy, _teleop.launch:3-6)
        → joy_teleop, params from params/gamepads/$(OM_GAMEPAD).yaml (_teleop.launch:26)
        → publishes joy_vel (params/gamepads/xbox_bt.yaml:26,43)
        → mower_logic subscribes /joy_vel (src/mower_logic/src/mower_logic/mower_logic.cpp:1022)
        → republishes on /logic_vel (same file :986)
        → twist_mux priority 100 (params/twist_mux_topics.yaml:24-28)
        → /cmd_vel (launch/open_mower.launch:86)
```

`joy_vel` is **not** a twist_mux input (`params/twist_mux_topics.yaml:8-28` lists `nav_vel` 10,
`antislip_vel` 50, `uss_vel` 70, `logic_vel` 100): a gamepad moves the robot only because `mower_logic`
forwards it.

Turning teleop off does **not** disable remote driving. `xbot_monitoring` remaps `remote_cmd_vel` →
`/joy_vel` (`launch/open_mower.launch:99`) and `xbot_remote` remaps `cmd_vel` → `/joy_vel` (`:107`), so
the app and the web remote feed the same path with `OM_TELEOP_ENABLED=False`. The switch removes the
physical gamepad and nothing else.

## Runs in simulation?

**Yes — this is the headless acceptance path**: `OM_HW_SIMULATION=True OM_TELEOP_ENABLED=False roslaunch
open_mower open_mower.launch`. It starts no rviz (rviz appears only in `sim_mower_logic.launch:13`,
`sim_navigation.launch:9`, `test_playback.launch:8`, `remote_rviz.launch:2` and
`uss_slowdown_sim.launch:103`). What is stubbed: the low-level board is `mower_comms_sim` (see above)
and GPS is absent, so pose is dead reckoning from `/imu/data_raw` + `/mower/measured_vel` through
`xbot_positioning`.

## Environment variables read by the product graph

`$(env X)` with no default **aborts roslaunch before a single node starts** when `X` is unset.

| variable | default | read at | effect |
|---|---|---|---|
| `OM_HW_SIMULATION` | `False` | `launch/open_mower.launch:6,7` | real comms vs `mower_comms_sim` |
| `OM_TELEOP_ENABLED` | `True` | `launch/open_mower.launch:14` | include `_teleop.launch` or skip it |
| `OM_ENABLE_RECORDING` | `False` | `launch/include/_record.launch:13` | catch-all rosbag recorder |
| `OM_ENABLE_RECORDING_ALL` | `False` | `launch/include/_record.launch:16` | `rosbag record -a` |
| `OM_MAP_FILENAME` | required | `launch/open_mower.launch:21` | map file, resolved under `ROS_HOME` |
| `OM_USE_RELATIVE_POSITION` | required | `launch/open_mower.launch:22,23` | map mode absolute / relative |
| `OM_DATUM_LAT` / `_LONG` / `_HEIGHT` | required unless relative | `launch/open_mower.launch:24-26` | map origin |
| `OM_BODY` | required | `_comms.launch:9`, `_comms_sim.launch:9`, `_move_base.launch:3` | selects `params/hardware_specific/<OM_BODY>/` |
| `OM_GAMEPAD` | required **only when teleop is on** | `_teleop.launch:2,19,26` | selects `params/gamepads/<OM_GAMEPAD>.yaml`, and the xbox360 branch |
| `OM_DRIVE_ESC_TYPE` | required (hardware path) | `_comms.launch:46` | selects the ESC driver include |
| `OM_NO_COMMS` | `False` | `_comms.launch:8`, `_comms_sim.launch:8` | skip the comms node |
| `OM_NO_GPS` | `False` | `_comms.launch:48` | skip `_gps.launch` |
| `OM_USE_NTRIP` | required (hardware path) | `_gps.launch:7` | include `_ntrip_client.launch` |
| `OM_RADIO_MODE` | required (hardware path) | `_gps.launch:12` | selects `<mode>_gps_params.yaml` |
| `PARAMS_PATH` | required when any `OM_EXT_*` is set | `_comms.launch:10`, `_gps.launch:11`, `_move_base.launch:4`, `_localization.launch:9` | directory for out-of-tree param files |
| `OM_EXT_COMMS_PARAMS`, `OM_EXT_GPS_PARAMS`, `OM_EXT_RADIO_PARAMS`, `OM_EXT_URDF`, `OM_EXT_LOCALIZATION`, `OM_EXT_GAMEPAD_PARAMS` | `''` | `_comms.launch:10`, `_gps.launch:11,37`, `_move_base.launch:4`, `_localization.launch:9`, `_teleop.launch:27` | replace an in-tree param file with one under `PARAMS_PATH` |
| `RECORDINGS_PATH` | required only when a recorder runs | `_record.launch:14,17` | bag output directory |
| `OM_MQTT_ENABLE` | `False` | `launch/open_mower.launch:92` | MQTT off means no remote, no app |
| `OM_MQTT_HOSTNAME` / `_PORT` / `_USER` / `_PASSWORD` / `_TOPIC_PREFIX` | `''` | `launch/open_mower.launch:93-97` | broker address and topic prefix |
| `OM_HEATMAP_SENSOR_IDS` | `UNSET` | `launch/open_mower.launch:102` | `heatmap_generator` starts only when set |
| `OM_AUTOMATIC_MODE` | `0` | `launch/open_mower.launch:29` | `mower_logic` automatic mode |

## The other launch files in this package

| file | what it is | starts rviz? | headless? |
|---|---|---|---|
| `open_mower.launch` | the product | no | **yes**, with `OM_HW_SIMULATION=True OM_TELEOP_ENABLED=False` |
| `move_around.launch:5-7` | `_comms` + `_move_base` + `_localization`, drive around the map from rviz | no (rviz is expected separately) | no — `_comms.launch` is unconditional, so it needs the real board |
| `gamepad_remote_control.launch:5-7` | comms + localization + `_teleop` + map service | no | no — `_teleop` is unconditional here |
| `gamepad_and_gps.launch:8-19` | comms + localization + record, with `joy`/`joy_teleop` written out inline instead of including `_teleop.launch` | no | no |
| `remote_gamepad_control.launch:3,11` | the **PC-side** gamepad (`remote_joy`, `required="true"` in both branches) | no | no |
| `remote_rviz.launch:2` | rviz + rqt_reconfigure only | yes, `required` | no |
| `sim_mower_logic.launch:6,8,13` | `mower_simulation` + `_move_base` + `_teleop` + rviz — record areas in the simulator | yes, `required` | no |
| `sim_navigation.launch:5-9` | same shape, navigation test config | yes, `required` | no |
| `test_playback.launch:7-8` | replay a bag through the real stack | yes, `required` | no |
| `uss_slowdown_sim.launch:103` | replay a bag against `uss_costmap` + `uss_slowdown_costmap` | yes, `required`, but `rviz:=false` is an arg | with `rviz:=false` |
| `debug/mbf.launch:6`, `debug/positioning.launch:9`, `debug/slip.launch:9` | one subsystem against a bag | commented out | yes |

## Change hazards

- **Do not fork `open_mower.launch` into a headless copy.** Make a test switch instead, in the style of
  `:6-7` and `:14-16`. A second launch file drifts from the product path within days, and then the test
  is testing something the robot does not run.
- **Every switch must default to today's behaviour.** `$(optenv X True)` for something that runs today,
  `$(optenv X False)` for something new. The hardware path has to stay provably unchanged.
- **`required="true"` is a global kill switch.** See the table above; adding it to a node that can fail
  in a container makes the whole stack unstartable there.
- **Node names are contracts.** `_comms_sim.launch:8` deliberately keeps the name `mower_comms` so
  everything downstream (`mower_logic`, rviz configs, remaps) is identical in sim. Renaming it in one
  branch silently splits the two paths.
- **`$(env X)` aborts before anything starts.** A variable used only inside a skipped branch still has
  to be set unless the whole include is skipped — that is exactly why `OM_TELEOP_ENABLED=False` also
  removes the `OM_GAMEPAD` requirement.
- **A selected `<rosparam file=…>` must exist at load time**, or roslaunch aborts before any node starts
  (observed at `_gps.launch:37` with `OM_EXT_RADIO_PARAMS` pointing at a file that was not present).
- `package.xml:25-27` declares `joy`, `joy_teleop`, `teleop_twist_joy` as `exec_depend`. Skipping the
  include at run time does not make those dependencies wrong; leave them.

## Open questions

- `striga-container/striga.env:82` sets `OM_EXT_RADIO_PARAMS=radio_params.yaml`, but that file is not in
  `striga-container/mower_params/` — the hardware graph therefore aborts at `_gps.launch:37` on this
  machine, while the in-tree `params/hardware_specific/STRIGA/radio_params.yaml` exists. Pre-existing,
  not touched here; the sim path never reaches it.
- `docker run --env-file` does **not** strip quotes: `striga.env:75` (`OM_BODY="STRIGA"`) arrives as the
  literal `"STRIGA"` and the launch aborts on `params/hardware_specific/"STRIGA"/urdf.xml`. A container
  started with `--env-file` must override those values with `-e`.
- `striga-container/striga.env:255` sets `OM_MQTT_PORT="11883"` while the broker this project runs
  listens on `1883`. Which one is right on the real machine is unresolved.
- `gamepad_and_gps.launch:8-19` duplicates the `joy` / `joy_teleop` block that `_teleop.launch` already
  owns. It has already drifted (it uses `teleop_twist_joy` unconditionally). Should it include
  `_teleop.launch` instead?
