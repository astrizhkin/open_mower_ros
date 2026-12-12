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
| [`params/`](params/README.md) | costmap, planner, twist_mux, gamepad and per-body hardware parameters — **the page owns which file is loaded by which include, which are dead, and which are set twice**, and the two rules a cross-node parameter read has to obey |
| `rviz/` | display configs. No launch file in the product path starts rviz |
| `config/mower_config.sh.example` | a dead pointer — one commented line saying the config moved elsewhere, no variables in it. The live env file lives on the machine, not in the repo |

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

Declared inline in the same file. These are the era file's line numbers **as it stood on epic-0's
T1.0 branch**: `git show d263f89:src/open_mower/launch/open_mower.launch` — that commit is an
ancestor of this tip, and the XML itself is gone from this tree. The same nodes sit at other lines
on other era refs (`heatmap_generator`/`xbot_remote` at `:97`/`:101` on `HW_0.1.X` and
`HW_0.1.X_FLAT`, at `:106`/`:110` on the later `HW_0.1.X_ROS2` tip): a bare era number is only a
fact next to its ref. With the ref named: `map_service` `:18`, `mower_logic` `:28`,
`slic3r_coverage_planner` `:83`, `twist_mux` `:85`, `xbot_monitoring` `:91`, `heatmap_generator`
`:102` (only when `OM_HEATMAP_SENSOR_IDS` is set), `xbot_remote` `:106`, `monitoring` `:110`.

## The two switches that change what starts

### `OM_HW_SIMULATION` — default `False` (`launch/open_mower.launch:6-7`)

Picks `_comms.launch` (the real board) or `_comms_sim.launch`. The sim branch runs
`pkg="mower_simulation" type="mower_comms_sim"` **under the node name `mower_comms`**
(`_comms_sim.launch:8`) and seeds a fixed starting pose (`:18-21`); it does not start GPS
(`:24`, commented out). Node names and topics are otherwise the same as on the robot, which is what
makes a sim run mean something. The consequence for anyone writing a readiness gate: in simulation
`rosnode list` shows **`/mower_comms`** and never `mower_comms_sim` — the executable name never reaches
the graph (`team/acceptance/T1.0/runA_nodes_t60.txt`).

### `OM_TELEOP_ENABLED` — default `True` (`launch/open_mower.launch:14-16`)

**Why it exists — and what it is not.** `_teleop.launch` starts `joy` and `joy_teleop` with
`required="true"` in *both* of its gamepad branches (`_teleop.launch:3,8` when `OM_GAMEPAD=xbox360`,
`:20,29` otherwise), and `joy_node` wants a device under `/dev/input` that a container will never have.
The claim that used to sit in this section — that `joy_node` exits without the device and, being
`required`, takes roslaunch down with it — **was a misdiagnosis, and nobody had run it.** Run with the
switch **unset**, `joy_node` starts, logs `Couldn't open joystick /dev/input/js0. Will retry every
second.` (`team/acceptance/T1.0/runB.log:273`), retries for the whole 170 s of the run and **never
exits**; the stack stayed up the entire time (`team/acceptance/T1.0/run.md` §4). The owner has since
confirmed it retries on the real mower too. So `required="true"` on `joy_node` is a hazard that has never
fired, and the headless acceptance path never needed this switch in order to come up.

The switch is a **cleanliness and determinism** switch, not an unblocker. It buys three things: no node
crash-looping forever on a device that will never exist; no hard `OM_GAMEPAD` dependency (below); and a
graph that is provably identical to the product's when the switch is left alone. The history stays on the
page deliberately: this is what an unrun mechanism claim looks like in a doc, and the acceptance run is
what caught it.

The switch is **opt-out**: unset or `True` keeps the robot exactly as it was; a test sets `False`.

- **The statement to rely on, because it does not depend on the environment:** `False` removes exactly
  two nodes — `joy (joy/joy_node)` and `joy_teleop (joy_teleop/joy_teleop.py)` — and exactly two
  `required` nodes, and adds nothing else, on both the sim and the hardware path. With the switch unset
  or `True`, the resolved graph is identical to the pre-change file: same nodes, params, `<rosparam>`
  files, remaps and namespaces. The `<group>` wrapper adds no namespace. **The default is provably
  unchanged.**
- **Absolute counts are only facts next to their env.** The recorder (`OM_ENABLE_RECORDING`,
  `_record.launch:13`), `heatmap_generator` (the `optenv('OM_HEATMAP_SENSOR_IDS', 'UNSET')`
  `unless`-guard on its node — `launch/open_mower.launch:102` on epic-0's T1.0 branch, the ref the
  list above names; `:106` is where the guard sits only after later edits on `HW_0.1.X_ROS2`)
  and the radio pair (`OM_RADIO_MODE=split` at `_gps.launch:32` starts `xbot_radio` `:35` and
  `radio_bridge` `:49`) each add nodes. Resolved with
  roslaunch's own `XmlLoader` under the env this machine actually uses — `striga-container/striga.env`
  with the quotes stripped, `PARAMS_PATH` at `striga-container/mower_params/`, `OM_EXT_RADIO_PARAMS`
  unset (otherwise the hardware graph aborts — see Open questions), `OM_ENABLE_RECORDING=True` as that
  file sets it — the sim path is **17 nodes / 4 `required`** and the hardware path **24 / 4**; with
  `OM_TELEOP_ENABLED=False` they are **15 / 2** and **22 / 2**. QA's live `rosnode list` on the sim path
  gave the same 17 with teleop and 15 without (`team/acceptance/T1.0/run.md` §3-4). Set
  `OM_ENABLE_RECORDING=False` and the sim path becomes 16 / 14 — which is why a bare number with no env
  named beside it is not a fact.

Side effect worth knowing: with `False`, **`OM_GAMEPAD` stops being required**. `_teleop.launch:2,19,26`
read it with `$(env …)`, which aborts roslaunch before any node starts, and those lines are never
reached.

## `required="true"` — one dead node ends the run

The product graph has exactly four `required="true"` nodes:

| node | where | how it dies |
|---|---|---|
| `joy` | `_teleop.launch:3` (xbox360) and `:20` (all other gamepads) | on a missing `/dev/input` device it does **not** die — it retries every second, on the real mower as well as in a container (`team/acceptance/T1.0/runB.log:273`), so this `required` never fires the way this page once claimed |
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
        → twist_mux priority 100 (params/twist_mux_topics.yaml, the `logic` entry under `topics:`)
        → /cmd_vel (launch/open_mower.launch:86)
```

`joy_vel` is **not** a twist_mux input (the entries under `topics:` in
`params/twist_mux_topics.yaml` — `navigation` on `nav_vel` priority 10, `antislip` 50, `uss` 70,
`logic` 100): a gamepad moves the robot only because `mower_logic` forwards it.

**Everything on that path carries plain `geometry_msgs/msg/Twist`, and that is a setting, not a property of
the code on the path**: `twist_mux.ros__parameters.use_stamped` in the mux file, together with
`controller_server.ros__parameters.enable_stamped_cmd_vel` in `params/nav2_controller_server.yaml` — which
this tree does not set. The coupling, and what the graph looks like when the two disagree, is written on
[the parameter-surface page](params/README.md).

**For every gamepad except `xbox360`, the graph name of the joystick node is `/teleop_joy`, not
`/joy`.** The `<remap from="/joy" to="/teleop_joy"/>` at `_teleop.launch:21` is a *global* rule (no `~`),
and a global remap renames the node as well as the topic — `rosnode list` in the acceptance run shows
`/teleop_joy` and `/joy_teleop` (`team/acceptance/T1.0/runB2_nodes_t90.txt`). A readiness gate that
greps for `/joy` gets a false negative.

Turning teleop off does **not** disable remote driving. `xbot_monitoring` remaps `remote_cmd_vel` →
`/joy_vel` (`launch/open_mower.launch:103`) and `xbot_remote` remaps `cmd_vel` → `/joy_vel` (`:111`), so
the app and the web remote feed the same path with `OM_TELEOP_ENABLED=False`. The switch removes the
physical gamepad and nothing else.

## Runs in simulation?

**Yes — this is the headless acceptance path**: `OM_HW_SIMULATION=True OM_TELEOP_ENABLED=False roslaunch
open_mower open_mower.launch`. `OM_HW_SIMULATION` is what makes it run without a board; the teleop
switch only keeps a gamepad node out of the graph (see above). It starts no rviz (rviz appears only in
`sim_mower_logic.launch:13`,
`sim_navigation.launch:9`, `test_playback.launch:8`, `remote_rviz.launch:2` and
`uss_slowdown_sim.launch:103`). What is stubbed: the low-level board is the `mower_comms_sim`
executable, on the graph as `/mower_comms` (see above), and GPS is absent, so pose is dead reckoning
from `/imu/data_raw` + `/mower/measured_vel` through `xbot_positioning`. Measured on this branch:
**146 s up, 15 nodes, 0 `required`-node deaths** (`team/acceptance/T1.0/run.md` §3).

## Environment variables read by the product graph

This table is the **summary for the product graph only**. The include-by-include matrix, the full census across all
24 launch files, and the variables that name files rather than hold values are owned by
[the launch-tree page](launch/README.md) — read that before changing a switch, and do not extend this table.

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
| `OM_BODY` | required | `_comms.launch:9`, `_comms_sim.launch:9`, `_gps.launch:12,38`, `_move_base.launch:3`, `_odrive_can4x4.launch:2` / `_hoverboard4x4.launch:2` | selects `params/hardware_specific/<OM_BODY>/` |
| `OM_GAMEPAD` | required **only when teleop is on** | `_teleop.launch:2,19,26,27` | selects `params/gamepads/<OM_GAMEPAD>.yaml`, and the xbox360 branch |
| `OM_DRIVE_ESC_TYPE` | required (hardware path) | `_comms.launch:46` | selects the ESC driver include |
| `OM_NO_COMMS` | `False` | `_comms.launch:8`, `_comms_sim.launch:8` | skip the comms node |
| `OM_NO_GPS` | `False` | `_comms.launch:48` | skip `_gps.launch` |
| `OM_USE_NTRIP` | required (hardware path) | `_gps.launch:7` | include `_ntrip_client.launch` |
| `OM_RADIO_MODE` | required (hardware path) | `_gps.launch:12,32` | selects `<mode>_gps_params.yaml`, and the `split` radio pair |
| `PARAMS_PATH` | required when any `OM_EXT_*` is set | `_comms.launch:10`, `_gps.launch:11,37`, `_teleop.launch:27`, `_move_base.launch:4`, `_localization.launch:9` | directory for out-of-tree param files |
| `OM_EXT_COMMS_PARAMS`, `OM_EXT_GPS_PARAMS`, `OM_EXT_RADIO_PARAMS`, `OM_EXT_URDF`, `OM_EXT_LOCALIZATION`, `OM_EXT_GAMEPAD_PARAMS` | `''` | `_comms.launch:10`, `_gps.launch:11,37`, `_move_base.launch:4`, `_localization.launch:9`, `_teleop.launch:27` | replace an in-tree param file with one under `PARAMS_PATH` |
| `RECORDINGS_PATH` | required only when a recorder runs | `_record.launch:14,17` | bag output directory |
| `OM_MQTT_ENABLE` | `False` | `launch/open_mower.launch:92` | MQTT off means no remote, no app |
| `OM_MQTT_HOSTNAME` / `_PORT` / `_USER` / `_PASSWORD` / `_TOPIC_PREFIX` | `''` | `launch/open_mower.launch:93-97` | broker address and topic prefix |
| `OM_MQTT_PUBLISH_JSON` | `False` | `launch/open_mower.launch:101` | also publishes `<topic>/json` beside the BSON product — test/observability only, never a contract; see `MQTT.md` rule 1 |
| `OM_HEATMAP_SENSOR_IDS` | `UNSET` | the `om_env.defaulted("OM_HEATMAP_SENSOR_IDS", "UNSET")` guard wrapping the `heatmap_generator` Node in `launch/open_mower.launch.py` | `heatmap_generator` starts only when set, and the **node owns the archive**: its `save()` writes `<mapName>_<sensor>.bag.tmp` and moves it into the fixed name, so the archive on disk is replaced at every save and the next boot's `load()` reads the history that save wrote — including when the fixed name holds an era rosbag1 single FILE or a half-written directory, both of which that same swap moves aside (`acceptance/T119/`, `acceptance/T118/`). A launch-level rotation of those outputs (`heatmap_archive.py`, task-117) once ran inside this same guard, immediately before the node; it is **removed by board task-119**, because renaming — before the node started — the archive `load()` reads reset the heatmap history at every boot. Behaviour: `launch/README.md`, `src/lib/xbot_monitoring/README.md` |
| `OM_AUTOMATIC_MODE` | `0` | `launch/open_mower.launch:29` | `mower_logic` automatic mode |

`OM_MQTT_PUBLISH_JSON` is the exception that proves the `$(env X)` rule above: it is `False` by default and
production leaves it `False`, so the JSON topics do not exist on a real mower. `botctrl` is the one consumer
that needs `True`, because it reads JSON and deliberately does not decode BSON (the tool lives in the sibling
`striga_cli` repo, `ros/botctrl.py`). It is **not** one of the two switches that change what starts — it
changes what is published.

## The other launch files in this package

| file | what it is | starts rviz? | headless? |
|---|---|---|---|
| `open_mower.launch` | the product | no | **yes**, with `OM_HW_SIMULATION=True OM_TELEOP_ENABLED=False` |
| `move_around.launch:5-7` | `_comms` + `_move_base` + `_localization`, drive around the map from rviz | no (rviz is expected separately) | no — `_comms.launch` is unconditional, so it needs the real board |
| `gamepad_remote_control.launch:5-7` | comms + localization + `_teleop` + map service | no | no — `_teleop` is unconditional here |
| `gamepad_and_gps.launch:8-19` | comms + localization + record, with `joy`/`joy_teleop` written out inline instead of including `_teleop.launch` | no | no |
| `remote_gamepad_control.launch:3,11` | the **PC-side** gamepad (`remote_joy`, `required="true"` in both branches) | no | no |
| `remote_rviz.launch:2` | rviz + rqt_reconfigure only | yes, `required` | no |
| `sim_mower_logic.launch:6,7,8,13` | `mower_simulation` (`:6`) + `_move_base` (`:7`) + `_teleop` (`:8`) + rviz (`:13`) — record areas in the simulator | yes, `required` | no |
| `sim_navigation.launch:5-9` | same shape, navigation test config | yes, `required` | no |
| `test_playback.launch:7-8` | replay a bag through the real stack | yes, `required` | no |
| `uss_slowdown_sim.launch:103` | replay a bag against `uss_costmap` + `uss_slowdown_costmap` | yes, `required`, but `rviz:=false` is an arg | with `rviz:=false` |
| `debug/mbf.launch:6`, `debug/positioning.launch:9`, `debug/slip.launch:9` | one subsystem against a bag | rviz commented out at `mbf.launch:4` and `positioning.launch:8`; `slip.launch` has no rviz line at all | yes |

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
  literal `"STRIGA"`, and the first thing that aborts is a path built from it — on the hardware path
  `params/hardware_specific/"STRIGA"/drive4x4.yaml` (the `<rosparam>` at `_odrive_can4x4.launch:2`,
  reached through `_comms.launch:46`); on the sim path `…/"STRIGA"/urdf.xml` (`_move_base.launch:3`,
  pulled in later at `launch/open_mower.launch:9`), because the sim branch never includes the ESC
  driver. A container started with `--env-file` must re-declare every quoted value with `-e` (the last
  one wins). The same hazard is quieter for `OM_HEATMAP_SENSOR_IDS` (`striga.env:269`): the quotes
  survive into a Graph Resource Name, so `heatmap_generator` crash-loops with
  `ros::InvalidNameException` rather than aborting bring-up
  (`team/acceptance/T1.0/run.md` §5.1).
- `striga-container/striga.env:255` sets `OM_MQTT_PORT="11883"` while the broker this project runs
  listens on `1883`. Which one is right on the real machine is unresolved.
- `gamepad_and_gps.launch:8-19` duplicates the `joy` / `joy_teleop` block that `_teleop.launch` already
  owns. It has already drifted (it uses `teleop_twist_joy` unconditionally). Should it include
  `_teleop.launch` instead?
