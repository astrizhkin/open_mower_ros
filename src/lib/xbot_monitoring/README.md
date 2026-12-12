# xbot_monitoring

**TIER: contract.** This package *is* the product surface: everything the mobile app, the web UI and the
radio remote see of this robot is produced here. It is the highest-risk package in the ROS 2 migration for
that reason — not because the code is complex, but because a change here is visible to customers.

The **MQTT topic and payload contract lives in [`MQTT.md`](../../../MQTT.md)** at the repo root. This page
covers the other half: the **ROS side** of the bridge, which `MQTT.md` links into but does not document.
Read them together — the retained/non-retained table, the BSON-only default and the app's fixed topic names
are stated there once, and are not repeated here.

## What it is

A three-way bridge. One process speaks three protocols at once:

```
   ROS topics/services  ◄─── xbot_monitoring ───►  MQTT (BSON, Paho)
        │                          │
   mower_logic, mower_map,    radio remote (E3KV)
   FTC global_plan, sensors        │
                          /radio_bridge/schedule_e3kv  +  /xbot_radio/rx_e3kv
```

There is no upstream ROS 2 equivalent. Nobody will port this for us.

## Executables

| executable | built at | launched? | what it is |
|---|---|---|---|
| `xbot_monitoring` | [`CMakeLists.txt:55`](CMakeLists.txt#L55) | **yes**, `respawn="true" respawn_delay="10"` — [`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py) | the bridge |
| `heatmap_generator` | [`CMakeLists.txt:65`](CMakeLists.txt#L65) | **only if `OM_HEATMAP_SENSOR_IDS` is set** — [`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py) | per-sensor occupancy grid built with `grid_map` (see below) |
| `xbot_sensor_example` | [`CMakeLists.txt:60`](CMakeLists.txt#L60) | never | reference implementation of the sensor protocol; the only executable documentation of how a sensor gets onto the wire |

`respawn="true"` matters: every crash-restart re-publishes the retained payloads (`version`, `actions`,
`sensor_infos`, `map`) and re-subscribes. A crash loop is visible to the app as repeated fresh state.

## ROS surface of `xbot_monitoring`

**Subscribes** ([`main`](src/xbot_monitoring.cpp#L802)):

| topic | handler | note |
|---|---|---|
| `xbot_monitoring/robot_state` | [`:565`](src/xbot_monitoring.cpp#L565) | → MQTT `robot_state/bson` (**not retained**, [`:590`](src/xbot_monitoring.cpp#L590)) **and** E3 telemetry ([`:591`](src/xbot_monitoring.cpp#L591)) |
| `xbot_monitoring/map` | [`:637`](src/xbot_monitoring.cpp#L637) | published **latched** by `mower_map_service` ([`mower_map_service.cpp:1364`](../../mower_map/src/mower_map_service.cpp#L1364)) |
| `xbot_monitoring/map_overlay` | [`:708`](src/xbot_monitoring.cpp#L708) | from area recording ([`AreaRecordingBehavior.cpp:139`](../../mower_logic/src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L139)) |
| `FTCPlanner/global_plan`, `DockingFTCPlanner/global_plan` — port-era plugin-instance topics; the ROS 1-era names were `move_base_flex/FTCPlanner/global_plan`, `move_base_flex/DockingFTCPlanner/global_plan` and the `move_base_flex/` prefix was the navigation host node's name (re-derived in task-107) | [`plan_callback`](src/xbot_monitoring.cpp) | a `nav_msgs/Path` is converted into a `MapOverlay` and pushed to the app as `map_overlay` — the **current followed path**; published **latched** by the planner: `global_plan_pub_` at `QoS(1).transient_local()`, topic `name_ + "/global_plan"` with `name_` the plugin-instance id ([`ftc_planner.cpp`](../ftc_local_planner/src/ftc_planner.cpp) `configure()`) |
| `move_base_flex/current_goal` | [`goal_callback`](src/xbot_monitoring.cpp) | **not implemented** — the handler only logs a warning. The name is ROS 1-era and has subscribed to a dead name since the port, and the port graph carries NO current_goal producer at all (before-capture at c8af393: pub=0 on this name, `/controller_server/current_goal` answered `Unknown topic`); reported drifted, not repaired — acceptance/T107 FINDINGS |
| `/xbot_monitoring/sensors/<id>/info` and `…/data` | discovered at runtime | see the discovery loop below |
| `/xbot_radio/rx_e3kv` | [`:761`](src/xbot_monitoring.cpp#L761) | inbound radio commands |

**Publishes**:

| topic | type | line | consumer |
|---|---|---|---|
| `xbot_monitoring/remote_cmd_vel` | `Twist` | [`:853`](src/xbot_monitoring.cpp#L853) | **remapped to `/joy_vel`** ([`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py)) → `mower_logic` ([`mower_logic.cpp:1022`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1022)) |
| `xbot/action` | `std_msgs/String` | [`:854`](src/xbot_monitoring.cpp#L854) | `mower_logic` ([`mower_logic.cpp:1025`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1025)) |
| `xbot/action_ext` | `xbot_msgs/ActionData` | [`:855`](src/xbot_monitoring.cpp#L855) | `mower_logic` ([`mower_logic.cpp:1026`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1026)) |

**Service server**: `xbot/register_actions` ([`:837`](src/xbot_monitoring.cpp#L837)), called by `mower_logic`
([`mower_logic.cpp:1001`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1001), invoked at
[`:204`](../../mower_logic/src/mower_logic/mower_logic.cpp#L204)).

That last row closes the loop with the `mower_comms` page: app teleop arrives as MQTT `teleop` →
`remote_cmd_vel` → `/joy_vel` → `mower_logic` → `cmd_vel` → twist_mux → `/cmd_vel` → `mower_comms` →
`cmd_vel_safe` → wheels. **Nothing on this side bypasses the safety gate**, and it must stay that way.

### The last-writer-wins defect in `actions`

`registerActions` stores per-node actions in `registered_actions` ([`:781`](src/xbot_monitoring.cpp#L781)) but
`publish_actions` publishes **only the last node that registered** — `last_registered_actions` /
`last_actions_node` ([`:611-617`](src/xbot_monitoring.cpp#L611)); the loop that would publish every node is
commented out at [`:602-610`](src/xbot_monitoring.cpp#L602). Today only `mower_logic` registers, so it is
invisible. The moment a second package registers actions, the first one's actions disappear from the app
with no error. The E3 key map, by contrast, **is** rebuilt from all nodes
([`:786-793`](src/xbot_monitoring.cpp#L786)) — so the radio can see actions the app cannot.

## The sensor discovery loop — undocumented anywhere else

This is how any package gets a sensor onto the app's screen, and it is not in any README.

`main` runs a 10 Hz poll of the ROS master's topic list
([`:865-908`](src/xbot_monitoring.cpp#L865)) matching the regex
`/xbot_monitoring/sensors/.*/info` ([`:867`](src/xbot_monitoring.cpp#L867)). For each new match it
subscribes to `SensorInfo`; on the first (or changed) info it stores it, subscribes to the matching
`…/data` topic ([`:507-563`](src/xbot_monitoring.cpp#L507)) and re-publishes the whole sensor list as MQTT
`sensor_infos` (retained, [`:504`](src/xbot_monitoring.cpp#L504)).

To add a sensor, a node only has to **latch** an `xbot_msgs/SensorInfo` on
`xbot_monitoring/sensors/<id>/info` and publish data on `…/data` — see
[`xbot_sensor_example.cpp:38-40`](src/xbot_sensor_example.cpp#L38), which is the only worked example in the
tree. The `info` subscription is deliberately kept alive so threshold changes propagate
([`:894-895`](src/xbot_monitoring.cpp#L894)).

Payload keys are fixed by the message definition: `sensor_id`, `sensor_name`, `value_type`
(`STRING`/`DOUBLE`/`UNKNOWN`), `value_description` (nine values, note `VALUE_DESCRIPTION_RPM` is published as
`REVOLUTIONS`, [`:475-478`](src/xbot_monitoring.cpp#L475)), `unit`, `has_min_max`, `min_value`, `max_value`,
`has_critical_low`, `lower_critical_value`, `has_critical_high`, `upper_critical_value`, and **`e3_key`**
([`:430-501`](src/xbot_monitoring.cpp#L430)). A non-zero `e3_key` also puts the reading on the radio
([`:528-538`](src/xbot_monitoring.cpp#L528)).

## The third writer of `mower_logic`'s config

`xbot_monitoring` is a `dynamic_reconfigure` **client** of `/mower_logic`
([`:860`](src/xbot_monitoring.cpp#L860)) and keeps a mirror of the whole config
([`:72-74`](src/xbot_monitoring.cpp#L72)). Over MQTT `actionJson` it implements two actions:

- **`setParameter`** ([`:307-323`](src/xbot_monitoring.cpp#L307)): copies the mirrored config, applies up to
  four fields (`mower_power`, `sensor_behavior`, `perimeter_dry_run`, `dock_station_at_home`), then calls
  `setConfiguration` with the **entire blob** ([`:322`](src/xbot_monitoring.cpp#L322)).
- **`getParameter`** ([`:324-336`](src/xbot_monitoring.cpp#L324)): answers from the mirror, published as
  retained MQTT `parameterState`.

So there are three writers of the same 61-parameter config: `mower_logic` itself, `mower_comms`
(`mower_comms.cpp:976`) and here (`:322`) — each writing the whole blob from its own mirror. The arbitration
rule is "last whole-blob writer wins", with no audit trail. This is the concrete evidence for the config
arbitration decision (migration plan §4, board task `M3.0`); it is an owner decision, not an implementation
detail.

## The E3 radio bridge

Outbound: the `e3_schedule_client` service client on `/radio_bridge/schedule_e3kv`
([`:857`](src/xbot_monitoring.cpp#L857)). Inbound: `/xbot_radio/rx_e3kv`
([`:858`](src/xbot_monitoring.cpp#L858)). The protocol — frame preamble `0xE3`, max payload 1023 bytes,
CRC-24Q, `cmd_type` and `data_unit` enums, and the key table — is written down in
[`e3_keys.json`](e3_keys.json) (511 lines, 54 keys).

Telemetry keys are hard-coded in [`src/xbot_monitoring.cpp:144-154`](src/xbot_monitoring.cpp#L144) and sent
on every `robot_state` ([`:156-256`](src/xbot_monitoring.cpp#L156)): `0x0800` position, `0x0801`
orientation, `0x0802` battery %, `0x0803` GPS %, `0x0804` charging, `0x0805` emergency bitmask
(high-level << 16 | low-level), `0x0806` action progress, `0x0807` state, `0x0808` current job.
`0x0100` carries the list of currently available action keys
([`:737-759`](src/xbot_monitoring.cpp#L737)).

**`e3_keys.json` is read by nothing in the code** (searched the tree). It is a contract artifact, and the
same numbers are hand-copied into C++ here and in `mower_logic`. Two copies of a wire contract, no test
tying them together. The codec side — the frame format, the two disagreeing key maps, and the 31-vs-30 key
count — is stated once on the [`e3_lib` module page](../e3_lib/README.md).

**Range mismatch worth an owner's attention.** Inbound dispatch only accepts keys `0x0200-0x02FF`
([`:763`](src/xbot_monitoring.cpp#L763)) and looks them up in `e3_key_to_action`, which is built from
registered actions ([`:786-793`](src/xbot_monitoring.cpp#L786)). But every registered action key is
`0x03xx` — `mower_logic` assigns `0x0340`-`0x034B`, `0x0360`, `0x03E0`, `0x03E1`
([`AreaRecordingBehavior.cpp:504-514`](../../mower_logic/src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L504),
[`mower_logic.cpp:959,966`](../../mower_logic/src/mower_logic/mower_logic.cpp#L959)) — and `e3_keys.json`
defines **no** `0x02xx` keys at all, while [`ActionInfo.msg:4`](../xbot_msgs/msg/ActionInfo.msg#L4) documents
the field as "E3 command key (0x02xx)". The two sets are disjoint, so as written no registered action can be
triggered from the radio — and when the range guard fails there is **no log line at all**, so it fails
silently. Either the guard, the key assignment, or the message comment is wrong; nothing in this repo
resolves which. Do not "fix" it by widening the guard without checking the firmware side.

## grid_map: exactly what it does for us

The owner's open question is whether `grid_map` (released for Jazzy, **not** for Lyrical) is worth a source
build. Here is precisely what `heatmap_generator` uses it for — five responsibilities, not "it uses a grid":

1. **Cell storage with three named layers per sensor**: `intensity`, `elevation`, `count`, frame `map`
   ([`:210-214`](src/heatmap_generator.cpp#L210)). One `grid_map::GridMap` per sensor id, keyed in
   `pubsub_map` ([`:25`](src/heatmap_generator.cpp#L25)).
2. **Geometry management**: `setGeometry(width, height, resolution, center)` driven entirely by
   `xbot_msgs/Map` ([`:98-99`](src/heatmap_generator.cpp#L98)); resolution is per sensor, parsed from the
   `sensor_ids` list as `sensor_id=resolution` with a 0.2 m default
   ([`:192-204`](src/heatmap_generator.cpp#L192)).
3. **Random access by world position**: `atPosition(layer, pos)` — the whole update rule is a running mean
   per cell: `new = (old*count + value)/(count+1)`, then `count++`
   ([`:136-144`](src/heatmap_generator.cpp#L136)). The `elevation` layer mirrors `intensity` **only** for the
   sensor id `om_height` ([`:143`](src/heatmap_generator.cpp#L143)); for every other sensor it stays 0.
4. **Persistence to rosbag** — rewritten on task-117, and rewritten again by the save-side fix that
   lands here (board **task-116**; the save-side commit's subject says `task-118`, which is the epic
   label `T118` and not a second task). Each
   earlier version of this row was true of its own tree, and per the rule that a page keeps one
   version the superseded sentences are deleted here rather than annotated. What ships on this branch:
   `GridMapRosConverter::saveToBag` / `loadFromBag` on topic `gridmap`, archive
   `<mapName>_<sensor_id>.bag` — a **relative** name resolved against the node's CWD, which the
   product profiles set to the map home (`save()`
   [`:83`](src/heatmap_generator.cpp#L83), `load()`
   [`:181`](src/heatmap_generator.cpp#L181)). A save is **attempted** every **600 s** — that is an
   attempt cadence, not a write guarantee (`last_save + 600.0` gate
   [`:286-288`](src/heatmap_generator.cpp#L286); `kZeroSaveTime` [`:81`](src/heatmap_generator.cpp#L81)
   makes the first sensor sample after the map arrive save immediately), and a reload happens on each
   latched `xbot_monitoring/map` arrival ([`:323-324`](src/heatmap_generator.cpp#L323), `load()` called
   at [`:231`](src/heatmap_generator.cpp#L231)).

   **The archive is replaced at every save — that is era parity, measured.** Era rosbag1 opened the
   fixed name with `bagmode::Write`, which **truncates** (the rejected alternative is kept commented
   at [`:174`](src/heatmap_generator.cpp#L174); two rosbag1 opens of one name leave **1** message —
   `acceptance/T118/raw/06-era-rosbag1-write-mode.txt`), while Jazzy's rosbag2 **refuses an existing
   output** and grid_map_ros 2.2.2 gives no way round it: `saveToBag` takes no storage options and
   `rosbag2_cpp::Writer::open` is documented "The bagfile must not exist". So before this branch a boot
   over an existing map home loaded the stale archive, threw `Bag directory already exists` on every
   save after its first, and froze the archive for the machine's lifetime
   (`acceptance/T117/raw/12-13`). The era behaviour is restored **around** that call rather than inside
   it: `save()` writes `<mapName>_<sensor_id>.bag.tmp` in the same directory, moves whatever sits at
   the fixed name to `<mapName>_<sensor_id>.bag.old`, renames the temp into the fixed name, and deletes
   `.old` only once that succeeded (`bagName` / `tmpName` / `oldName` and the two `rename`s in `save()`
   [`:100-159`](src/heatmap_generator.cpp#L100)). One `rename` cannot move a directory onto a
   **non-empty** directory (measured `error_code 39`, `Directory not empty`), hence the old output goes
   aside first and is deleted last: every handled failure path leaves an archive at the fixed name that
   `load()` can read, which the era's truncate-first order did not offer. Measured write size is
   5,292,032 B per save per sensor (`acceptance/T118/FINDINGS.md` §8).

   **`.bag.tmp` and `.bag.old` are the node's own names.** They are **fixed, not timestamped**, and
   both are dealt with at the start of every save, so an interrupted save cannot accumulate litter
   across a 600 s cadence — but **dealt with** is not the same as **swept**: the temp is swept; a
   `.bag.old` whose fixed name is also present is the superseded copy and is swept; and a **lone**
   `.old` — the shape a kill between the two `rename`s leaves, fixed name empty and a complete
   archive at `.old` — is renamed **back to the fixed name** before anything is deleted (board
   **task-120**; before it that sweep destroyed the last archive — the case R118 finding 2 named,
   boot proof `acceptance/T120/raw/oldB-window.txt`: `Restoring heatmap archive …` printed, the
   sweep line never — and the next boot reads the archive back, `oldC-window.txt`). They also fell
   outside the `_<sensor>.bag` shape task-117's launch rotation matched — that module is deleted by
   board **task-119**, so nothing in the launch tree touches these names — and a
   prune by the `map_om_*.bag` shape does not reach them — which is why the sweep lives here and not in
   a runbook. The same move repairs the two shapes an upgraded machine carries at the fixed name — the
   era rosbag1 **single FILE** and a **half-written directory** — so saving recovers from both on its
   own: at library level (`acceptance/T118/harness/save_cycle_probe.cpp` checks 6b/7b), at **product** level
   on boots whose map home was seeded with each shape (`acceptance/T119/raw/eraA-window.txt` with
   `eraB-window.txt` for a real era rosbag1 FILE, `dirA-window.txt` with `dirB-window.txt` for a half-written
   directory), and on a live upgraded-machine archive (`acceptance/T118/raw/afterA-window.txt`). Both
   repairs now **name themselves** in the log: the era FILE by the `Replacing non-directory heatmap
   archive …` WARN, and the half-written directory by the symmetric `Replacing heatmap archive directory
   … without rosbag2 metadata …` WARN that board **task-120** added — until it, the directory repair
   passed in silence (`acceptance/R119/REVIEW.md` finding 2). The line prints exactly once on a boot
   seeded with a real half-dir (`acceptance/T120/raw/dirA-window.txt`) and never for a complete archive
   (`acceptance/T120/raw/dirB-window.txt`, which also reads the repaired archive back: `Copying 3 layers`). One
   cosmetic detail, so an operator does not read it as a leftover: after the swap the directory carries the fixed name while the db3 inside keeps the temp
   stem — `map_om_height.bag/map_om_height.bag.tmp_0.db3` — and both `ros2 bag info` (`Files:
   map_om_height.bag.tmp_0.db3  Messages: 1  Topic: gridmap | Count: 1`) and `load()` read it
   (`Opened database … for READ_ONLY` → `Copying 3 layers`,
   `acceptance/T118/raw/afterA-window.txt`, `afterB-window.txt`).

   **In-session parity and cross-boot survival are both measured here.** The second save *inside* a session
   (600 s later) **lands** — `refusals 0` in both boots at the tip against `refusals 2` at base; task-117's row
   saying it still refuses over the archive the boot itself just wrote (`acceptance/T117/raw/28`) is no longer
   true. The other half is true now too, and it was not: task-117's launch rotation renamed
   `<mapName>_<sensor>.bag` → `<name>_prev_<UTC>` (kept on disk, never deleted) **before this node started**, so
   it renamed the very archive `load()` reads and the loaded history **reset at every boot** — `Unable to load
   heatmap` ×3, `load-ok 0`, published `count` back to **191** where the same binary without the rotation reached
   **1249**, at ≈10.2 MB per boot of `_prev_` that nothing pruned (`acceptance/T118/raw/tip1-window.txt`,
   `tip2-window.txt`). Board **task-119 deleted that rotation**, which leaves this node as the only thing in the
   product that touches the fixed name, and that removal is where the two shapes above stopped being a library
   result: a boot over a map home seeded with a real era rosbag1 single FILE, and one seeded with a half-written
   directory, each saved with the seed moved to `.bag.old` and deleted and no `.bag.tmp`/`.bag.old` left behind,
   and the boot after it read that archive back — `Copying 3 layers`, and the sampled cell count
   **continuing** from the archive the previous boot wrote rather than restarting
   (`acceptance/T119/raw/eraA-window.txt`, `eraB-window.txt`, `dirA-window.txt`, `dirB-window.txt`).
5. **Rendering**: `GridMapRosConverter::toPointCloud(map, layers, "elevation", msg)` → latched
   `sensor_msgs/PointCloud2` on `heatmap/<sensor_id>` ([`:153-154`](src/heatmap_generator.cpp#L153),
   [`:216`](src/heatmap_generator.cpp#L216)). Because `elevation` is the height source and is zero for
   sensors other than `om_height`, those clouds are flat and the value travels in the other channels.

If `grid_map` were dropped, all five have to be reimplemented — including the bag round-trip, whose error
handling is already hardened against `BagException` subclasses and against empty-but-valid bags
([`:37-45`](src/heatmap_generator.cpp#L37), [`:61-70`](src/heatmap_generator.cpp#L61)). The other `grid_map`
consumer in this tree is `mower_map`; those two are the only ones. Note also that exceptions are caught
inside ROS callbacks here precisely because "an exception escaping a ROS callback calls `std::terminate`"
([`:119-121`](src/heatmap_generator.cpp#L119)) — a crash in this node takes the app's whole view of the robot
with it.

Recording cost is a separate, real fact: `/heatmap/*` is about 74 % of a recorded bag and is excluded by the
record launch (`../../open_mower/launch/include/_record.launch:8,14`). That is an argument about *recording*,
not about the feature.

## Parameter surface (`~`)

| parameter | default | set from |
|---|---|---|
| `software_version` | `"UNKNOWN VERSION"` if empty | `OM_SOFTWARE_VERSION` ([`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py)) |
| `external_mqtt_enable` | `false` | `OM_MQTT_ENABLE` (`:92`) |
| `external_mqtt_hostname` / `_port` / `_username` / `_password` / `_topic_prefix` | `""`, port defaults to `1883` | `OM_MQTT_*` (`:93-97`) |
| `publish_json` | `false` | `OM_MQTT_PUBLISH_JSON` — **only on `task/T1.1-mqtt-tooling`**, not on this branch |
| `e3kv_enabled` | `true` (bool; the node default is hardware behavior) | **launch-derived, not an env name**: `(not truthy(OM_HW_SIMULATION)) and (OM_RADIO_MODE == 'split')` in [`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py) — true only on split-radio hardware, false in simulation and on `direct`. False is not a failed attempt: the `call_schedule_e3kv` choke point returns `DISABLED`, so no `/radio_bridge/schedule_e3kv` call is made and no WARN is printed — silent by design (task-93 owner rule) |
| `sensor_ids` (heatmap_generator) | **required**, node exits without it | `OM_HEATMAP_SENSOR_IDS` (`:103`) |

When `external_mqtt_enable` is false the broker URI is **hard-coded** to `tcp://127.0.0.1:1883`
([`:394-397`](src/xbot_monitoring.cpp#L394)). If the broker is unreachable the node calls
`exit(EXIT_FAILURE)` ([`:407-409`](src/xbot_monitoring.cpp#L407)) — with `respawn="true"` that is a 10-second
restart loop, not a degraded start. `setupMqttClient()` runs **before** the ROS publishers are advertised
([`:835`](src/xbot_monitoring.cpp#L835) vs [`:853-855`](src/xbot_monitoring.cpp#L853)), so a broker failure
means no ROS side either.

The topic prefix is normalised to end in `/` ([`:820-823`](src/xbot_monitoring.cpp#L820)); outbound topics
are `<prefix><name>/bson` and, only when `publish_json` is true, `<prefix><name>/json`
([`try_publish_all`, `:120-128`](src/xbot_monitoring.cpp#L120)). Retained payloads are published at QoS 1,
non-retained at the Paho default (QoS 0) — [`:107-118`](src/xbot_monitoring.cpp#L107). See
[`MQTT.md`](../../../MQTT.md) for the retained/non-retained table as contract. **Payload types are contract
too:** the eight msg-bool keys — `emergency`, `is_charging`, `pose.heading_valid`, `actions` `enabled`,
`map_overlay` `is_closed`, `sensor_infos` `has_min_max`/`has_critical_low`/`has_critical_high` — serialize as
JSON numbers / BSON int32, cast at the JSON build sites (`43ab478`, task-97) and **never** by changing the
`xbot_msgs` field type, while `parameterState`'s `perimeter_dry_run`/`dock_station_at_home` stay
`true`/`false`; the rule and its mechanism are stated once in [`MQTT.md`](../../../MQTT.md).

## Change hazards

1. **Deprecated MQTT subscriptions are still live.** The callback subscribes to both
   `<prefix>/teleop`, `<prefix>/command`, `<prefix>/action` (leading slash, [`:270-272`](src/xbot_monitoring.cpp#L270))
   and `<prefix>teleop`, `<prefix>command`, `<prefix>action`, `<prefix>actionJson`
   ([`:275-278`](src/xbot_monitoring.cpp#L275)). Only `teleop`, `action`, `actionJson` and the deprecated
   `/action` have handlers in `message_arrived` ([`:287-358`](src/xbot_monitoring.cpp#L287)) —
   **`command` is subscribed on both spellings and never handled**, so anything published there is silently
   dropped.
2. **`SEND_VEL_COMD` is off.** The define is commented out ([`:31`](src/xbot_monitoring.cpp#L31)), so the
   `cmd_vel` block inside `robot_state` ([`:585-588`](src/xbot_monitoring.cpp#L585)) and its subscriber
   ([`:841-843`](src/xbot_monitoring.cpp#L841)) do not exist in the binary. Do not document `cmd_vel` as part
   of the `robot_state` payload.
3. **Build needs network at configure time.** [`CMakeLists.txt:43`](CMakeLists.txt#L43) downloads
   nlohmann/json **3.11.3** from GitHub via `FetchContent`. An offline or air-gapped image build fails at
   CMake configure, not at compile.
4. **Paho is a system library, not a workspace package.** `find_package(PahoMqttCpp REQUIRED)`
   ([`CMakeLists.txt:30`](CMakeLists.txt#L30)) and `catkin_package(DEPENDS PahoMqttCpp)`
   ([`:38`](CMakeLists.txt#L38)); `package.xml` declares `<depend>paho-mqtt-cpp</depend>`
   ([`package.xml:19`](package.xml#L19)) but there is no such package in this tree. The ROS 2 port has to
   re-source it.
5. **C++17 is set explicitly** ([`CMakeLists.txt:6`](CMakeLists.txt#L6)). A Lyrical-based build raises the
   floor to C++20; this package is one of the ones that will notice.
6. **`grid_map` is declared four ways** — `grid_map`, `grid_map_core`, `grid_map_ros`, `grid_map_msgs`
   ([`package.xml:22-25`](package.xml#L22)) — and is not released for the migration target distro. See the
   grid_map section above for what that actually costs.
7. **Stale arrivals are the norm here, not the exception.** Three of this node's inputs are latched
   (`xbot_monitoring/map`, the two `global_plan` topics) and four of its MQTT outputs are retained. A fresh
   subscriber on either side sees old data that looks live. Treat "message arrived" as no evidence of current
   activity — QA has already been bitten by a tool acting on a stale snapshot.

## Open questions

- Which side owns the E3 key ranges — the firmware or `mower_logic`? The `0x02xx` / `0x03xx` mismatch above
  cannot be resolved inside this repository.
- Should `e3_keys.json` be generated from, or validated against, the C++ constants? Today they drift freely.
- Is `xbot_sensor_example` worth keeping? It is the only documentation of the sensor protocol, and it is not
  launched anywhere.
- `move_base_flex/current_goal` has a warning-only handler ([`:733-735`](src/xbot_monitoring.cpp#L733)). Is
  the goal display coming, or should the subscription go?
