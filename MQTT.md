# The MQTT interface

**Tier: contract.** This is the only seam between three repositories — `open_mower_ros` (this repo),
`OpenMowerApp` (the Flutter app, a sibling checkout at `../OpenMowerApp`) and `striga_cli`/`botctrl` (the
test harness). Nothing in any of them enforces it: there is no shared schema, no generated client, no
compile-time check. A topic name or a payload key here is a public interface, and **changing one is a
breaking change that needs the owner** — the other side will not fail loudly, it will just stop seeing
data.

Producer side, everything below: [`src/lib/xbot_monitoring/src/xbot_monitoring.cpp`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp)
(node name `xbot_monitoring`, `:803`; started at `src/open_mower/launch/open_mower.launch:91-104` with
`respawn="true"`).
Consumer side: `../OpenMowerApp/lib/io/mqtt_connection.dart` (all line numbers below are that file).

---

## Three rules that decide everything

**1. BSON is the product; JSON is a test affordance.** Every outbound topic is published as BSON at
`<topic>/bson`, wrapped as `{"d": <object>}` by `try_publish_all`
([`xbot_monitoring.cpp:120-128`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L120)). The JSON twin
`<topic>/json` is emitted only through `try_publish`
([`:92-105`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L92)), which is gated on `publish_json` —
default `false` ([`:80`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L80), read from the parameter at
[`:816`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L816)). `publish_json` is exposed as
`OM_MQTT_PUBLISH_JSON` in `open_mower.launch:101` with default `False`, and is set in **no env file and no
yaml we ship** — so `<topic>/json` exists **only when a developer sets that variable on purpose.** The
headline is unchanged: **BSON is the contract, JSON is a test/observability affordance.** Nothing in the app
or the firmware may depend on a `/json` topic. The app decodes BSON everywhere
(`mqtt_connection.dart:219,:225,:231,:237,:243,:249,:293`) and never parses JSON inbound. Design against
`*/bson`; treat `/json` as something a developer turns on by hand while debugging.

**The tool that exercises this contract from a terminal is not in this repo.** `botctrl` lives in the sibling
checkout `../striga_cli`, at `ros/botctrl.py` — a different repository on a different forge (Gitea,
`mower.org`) — because it is a client of this interface, not a ROS node. It reads the JSON twin, which is the
only reason `OM_MQTT_PUBLISH_JSON` exists. References to it in this page are by **repo and path, never by
line number**: a cross-repo line number rots the moment either repo moves.

**One rule, two copies — this page is the authoritative one.** `striga_cli/ros/README.md` restates the
BSON/JSON rule because its reader does not have this file next to them. That text is a **copy**: when rule 1
changes, the copy changes in the same change, not later. If the two ever disagree, **this page wins** and the
other is a bug. The rule runs both ways — a copy must not cite line numbers from the other repo either, and as
of this writing `striga_cli/ros/README.md:108` does exactly that (`xbot_monitoring.cpp:816,92,120`); convert
it to a repo-and-path reference the next time that file is touched.

**2. The prefix is empty here, and the app does not know about prefixes at all.** The mower prepends
`external_mqtt_topic_prefix` to every publish and every subscribe
([`:97,:99,:111,:113,:270-278`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L97)), and appends a
trailing `/` if you set one without it ([`:819-823`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L819)).
It comes from `OM_MQTT_TOPIC_PREFIX` (`open_mower.launch:97`), which is **commented out** in
`striga-container/striga.env:258` → the prefix is empty, so `robot_state/bson` is literally
`robot_state/bson` and the inbound action topic is literally `actionJson`.
The app subscribes to fixed, unprefixed names (`mqtt_connection.dart:306-312`) and publishes to
`action` / `actionJson` (`../OpenMowerApp/lib/controllers/remote_controller.dart:130,:139`). **Setting a
non-empty prefix silently breaks every app subscription** — the mower keeps publishing into the prefixed
tree and the app keeps listening on the bare one.

**3. QoS and retain are not uniform, and they are load-bearing.** Retained publishes go out at QoS 1
([`:109-111`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L109)); non-retained ones use the Paho
default, QoS 0 ([`:113`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L113)). The app subscribes at
`exactlyOnce` for `actions` and `sensor_infos`, `atLeastOnce` for `map`, and `atMostOnce` for
`robot_state`, `map_overlay`, `sensors/+/bson` and `parameterState` (`mqtt_connection.dart:306-312`) —
QoS is negotiated down to the producer's level, so the effective QoS on the wire is the mower's. Inbound,
the app publishes actions at `exactlyOnce` (`mqtt_connection.dart:383-387`).

Retained means "a client that connects later still gets the last value": `version`, `sensor_infos`,
`actions`, `map`, `parameterState` are retained
([`:418,:504,:619,:625,:336`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L418)). `robot_state`,
`map_overlay` and `sensors/<id>/bson` are **not** ([`:590,:634,:525`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L590))
— a late subscriber sees nothing until the next sample, which for `robot_state` is under a second
(`monitoring` republishes on every `/mower/status` and every `mower_logic/current_state`,
[`src/mower_logic/src/monitoring/monitoring.cpp:124,:139`](src/mower_logic/src/monitoring/monitoring.cpp#L124)).

---

## Where the broker is

`xbot_monitoring` connects to `tcp://<external_mqtt_hostname>:<external_mqtt_port>` only when
`external_mqtt_enable` is true; otherwise it hard-codes **`tcp://127.0.0.1:1883`** and ignores the
hostname and port parameters entirely
([`:386-397`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L386)). Client id `xbot_monitoring`
([`:400-401`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L400)), automatic reconnect on, clean
session on ([`:379-382`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L379)). If the broker is
unreachable at start, the node **exits** (`exit(EXIT_FAILURE)`,
[`:407-409`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L407)) — and it is `respawn="true"`, so it
loops.

Deployment: the real machine runs `eclipse-mosquitto` in its own container publishing **1883** and **9001
(websocket)** (`src/striga-os_rpi-gen/stage-striga/40-striga/files/home_ros/docker-compose.yaml:2-12`,
config `.../files/home_ros/mosquitto/mosquitto.conf:2,:6`), and the ROS container is host-networked
(`docker-compose.yaml:63`) reading `./striga.env` (`:74-75`). The app connects to port **9001** by
default (`../OpenMowerApp/lib/controllers/settings_controller.dart:24`) over a websocket
(`mqtt_connection.dart:334`).

---

## Outbound topics (mower → broker)

All produced by `xbot_monitoring.cpp`. "Topic" column is the name **as it exists in this deployment**
(empty prefix); with a prefix `p`, every name becomes `p/<topic>`.

| Topic | Encoding | Retained / QoS | Producer | Payload |
|---|---|---|---|---|
| `robot_state/bson` | BSON `{"d": {…}}` | no / 0 | `:565-590` | field list below |
| `actions/bson` | BSON `{"d": [ … ]}` | yes / 1 | `:600-619` | `d[]`: `action_id` (`<prefix>/<id>`), `action_name`, `enabled` |
| `map/bson` | BSON `{"d": {…}}` | yes / 1 | `:622-625`, built `:637-675` | `d.meta.mapWidth/mapHeight/mapCenterX/mapCenterY` (`:645-648`), `d.docking_pose{x,y,heading}` (`:641-643`), `d.areas[]` with `name`, `area_type`, `outline[{x,y}]` (`:651-669`) |
| `map_overlay/bson` | BSON `{"d": {polygons:[…]}}` | no / 0 | `publish_map_overlay()` (retain=false), built `convert_to_json_and_publish_map_overlay()`; two ROS-side feeds: `xbot_monitoring/map_overlay` (`map_overlay_callback`) and the **current followed path** (`plan_callback`, fed from ROS `FTCPlanner/global_plan` + `DockingFTCPlanner/global_plan` — task-107) | `polygons[]`: `poly[{x,y}]`, `is_closed`, `line_width`, `color` |
| `sensor_infos/bson` | BSON `{"d": [ … ]}` | yes / 1 | `:421-504` | `d[]`: `sensor_id`, `sensor_name` (`:430-431`), `value_type` (`DOUBLE`/`STRING`/`UNKNOWN`), `value_description` (`TEMPERATURE`, `VOLTAGE`, `CURRENT`, `PERCENT`, `RPM`-as-`REVOLUTIONS`, `DEGREE`, `SIGNAL`, …), `unit`, `has_min_max`, `min_value`, `max_value`, `has_critical_low`, `lower_critical_value`, `has_critical_high`, `upper_critical_value`, `e3_key` (`:493-501`) |
| `sensors/<id>/bson` | BSON `{"d": <scalar>}` | no / 0 | `:525` (double), `:554` (string) | the value itself |
| `parameterState/bson` | BSON `{"d": {"node","config"}}` | yes / 1 | `:336` | `config`: only `mower_power`, `sensor_behavior`, `perimeter_dry_run`, `dock_station_at_home` (`:331-334`) |
| `version/bson` | BSON `{"d": {"version": …}}` | yes / 1 | `:414-418` | from the `software_version` param (`:811`, `open_mower.launch:102`) |
| `<any of the above>/json` | JSON, **unwrapped** for sensors (`:519,:548`) | varies | `:92-105` | **absent unless `OM_MQTT_PUBLISH_JSON=True`** (`open_mower.launch:101`) — rule 1 |

**The msg-bool payload keys are numbers, not booleans.** The Payload column above names keys, not types, so
the type rule for every payload key that comes from a `bool` field of an `xbot_msgs` message is written here
once: there are **eight**, on four topics, and all eight are on the wire as a JSON number / BSON int32
(`0x10`) — because that is what the ROS 1 wire carried, which is what the app was built against.

| Topic | key(s) | `xbot_msgs` field |
|---|---|---|
| `robot_state` | `emergency`, `is_charging`, `pose.heading_valid` | `RobotState.emergency`, `RobotState.is_charging`, `AbsolutePose.orientation_valid` |
| `actions` | `enabled` | `ActionInfo.enabled` |
| `map_overlay` | `is_closed` | `MapOverlayPolygon.closed` |
| `sensor_infos` | `has_min_max`, `has_critical_low`, `has_critical_high` | `SensorInfo.has_min_max`, `SensorInfo.has_critical_low`, `SensorInfo.has_critical_high` |

**Why the type moved.** The `.msg` definitions are byte-identical in the ROS 1 and ROS 2 trees; only the
generated C++ type moved. roscpp generated a msg `bool` as `uint8_t` → JSON number, BSON int32; rclcpp
generates `bool` → JSON `true`/`false`, BSON boolean (`0x08`). The app compares the `robot_state`,
`actions` and `map_overlay` keys with `> 0` (`mqtt_connection.dart`), and a Dart `bool` has no `>`; the three
`sensor_infos` flags have no reader in the shipped app (not named anywhere in `../OpenMowerApp/lib/`), which
is why the type break was silent on that payload.
`43ab478` (task-97, merged into `ros2_dev` at `e9666d0`) restored the ROS 1 types with `static_cast<int>` at
the JSON build sites in [`xbot_monitoring.cpp`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp) — the task-97
comment block above `robot_state_callback` carries the capture provenance and the codegen mechanism in the
tree. Evidence: the epic's `team/epic/epic-1-ros2/acceptance/T97` captures, re-verified in
`team/epic/epic-1-ros2/acceptance/R97`, whose byte comparison puts the `robot_state` BSON twin back
byte-identical to the ROS 1 capture. The bson call sites were **not** touched: `try_publish_all` serializes
both twins from one object, so one cast at the JSON build site is what puts ints on `*/bson` — the twin the app
subscribes to — exactly as the single C++ type did in the ROS 1 era.

**RULE: never change a msg field type to repair a wire type.** `xbot_msgs` is shared with the ROS 1 line and
with every in-tree consumer of those fields; a type edit there moves the DDS interface and the app never
sees the reason. Cast at the serialization layer — the JSON build site — and both twins follow while the DDS
side stays as it is. Three msg-bools in the same message files are **not** serialized by this node today
(`AbsolutePose.motion_vector_valid`, `pose_valid`, `position_accuracy_valid`); if a future payload adds one,
it inherits this rule and is a contract change needing the owner.

**Deliberate exception — `parameterState` stays boolean.** Its `perimeter_dry_run` and `dock_station_at_home`
were a native C++ `bool` in **both** eras (a `dynamic_reconfigure` struct field then — the T97 record's
in-image `MowerLogicConfig.h` probe; an rclcpp parameter now — `coerceBool` feeding `response_config`), so ROS
1 emitted `true`/`false` there, and the app reads both as bool (`as bool` in
`../OpenMowerApp/lib/controllers/mower_settings_controller.dart`). They are not msg-bools; casting them would
break parity in the opposite direction — **do not "fix" them.**

The sensor set is discovered, not configured: `xbot_monitoring` polls the ROS topic list at 10 Hz for
`/xbot_monitoring/sensors/<id>/info` and subscribes to the matching `/data`
([`:865-907`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L865), note the leading slash in the regex
at `:867`). The producer of those is `monitoring`
([`src/mower_logic/src/monitoring/monitoring.cpp:287-290`](src/mower_logic/src/monitoring/monitoring.cpp#L287)),
which publishes 15 sensors (`om_v_charge`, `om_v_battery`, `om_battery_soc`, `om_battery_current`,
`om_battery_temperature`, `om_rear_esc_temp`, `om_front_esc_temp`, `om_mow_esc_temp`, `om_mow_motor_temp`,
`om_mow_motor_current`, `om_mow_motor_rpm`, `om_gps_accuracy`, `om_rssi`, `om_surface_angle`, `om_height`
— `monitoring.cpp:82-100`). Renaming a sensor id changes the MQTT topic name.

### `robot_state` field by field

Built at [`:569-588`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L569) from
`xbot_msgs/RobotState`, which `monitoring` assembles from three ROS topics
([`monitoring.cpp:127-140`](src/mower_logic/src/monitoring/monitoring.cpp#L127),
`:152`, `:175`). This payload is simultaneously the app dashboard and QA's proof that the robot moved —
it is what `botctrl`'s state log renders.

| JSON key | From | App reads |
|---|---|---|
| `battery_percentage` | `mower_logic/current_state.battery_percent` (`mower_logic.cpp:728-734`) | `:165` |
| `gps_percentage` | `current_state.gps_quality_percent` (`mower_logic.cpp:668-685`) | `:164` |
| `current_action_progress` | **never written by any producer** — declared `src/lib/xbot_msgs/msg/RobotState.msg:6`, read at `:571` and `:231`, assigned nowhere | `:166` (always 0) |
| `current_state` | `current_state.state_name` — `IDLE` / `MOWING` / `PAUSED` / `DOCKING` / `UNDOCKING` / `MANUAL` / `AREA_RECORDING` / `DEBUG` / `NULL` | `:160` |
| `current_sub_state` | `sub_state_name` (the area name while mowing) | `:161` |
| `current_area`, `current_path`, `current_pose_index` | only meaningful in `MOWING`; `-1` otherwise (`mower_logic.cpp:442-446`) | not read by the app |
| `emergency` | `current_state.emergency` (`mower_logic.cpp:492`) | `:158` |
| `is_charging` | `current_state.is_charging` (`mower_logic.cpp:493`) | `:159` |
| `pose{x,y,heading,pos_accuracy,heading_accuracy,heading_valid}` | `xbot_positioning/xb_pose` via `monitoring.cpp:175` | `:152-157` |
| `cmd_vel{x,rz}` | **only under `#ifdef SEND_VEL_COMD`** (`:585-588`); the define is commented out at `:31`, so these keys do not exist today | not read |

The app **negates every y coordinate** it reads (`:86,:89,:104,:106,:129,:138,:154,:296`) — screen y points down,
map y points up. That convention is part of the contract: a producer that pre-negates will make the app
draw the map upside down.

### `map_overlay` carries the current followed path (task-107)

While a plan is being followed, `plan_callback` re-publishes the planner's live global plan on
`map_overlay` as a polyline: one `polygons[]` entry with `color: "blue"`, `line_width: 0.1`
(double), `is_closed: 0` (int — the msg-bool rule above), and `poly[{x,y}]` in map-frame metres
(`Point32` float widened to double by the json build; the app negates `y` per its own rule and
draws it). On the ROS side the node subscribes `FTCPlanner/global_plan` and
`DockingFTCPlanner/global_plan` — the nav2 `controller_server` **plugin-instance** topics
(`ftc_planner.cpp` creates `name_ + "/global_plan"` with `name_` = the id in
`params/nav2_controller_server.yaml controller_plugins`; `controller_server` runs in the root
namespace). In the ROS 1-era graph the same feature subscribed `move_base_flex/<plugin>/global_plan`,
where `move_base_flex/` was the navigation host node's name — a name this tree no longer has
(the repository-root `AGENTS.md` wire-name rule). The plan publisher is `transient_local`-latched and
the subscription matches that durability, so a restarting `xbot_monitoring` receives the last plan
immediately — the app keeps showing the last plan in `IDLE`, exactly as the latched ROS 1 planner
behaved. MQTT retention is false (`publish_map_overlay()`'s area-recording flood comment is why) and
the overlay republishes on every setPlan. The app subscribes `map_overlay/bson` atMostOnce
(`mqtt_connection.dart:308`) and parses it (`:123-141`) — the bench webui is the same bundle.
Drift and fix evidence: the epic's `team/epic/epic-1-ros2/acceptance/T107/` (before: `map_overlay`
absent from the wildcard capture during a moving MOWING session while the ROS plan carried 129
poses; after: polygon present, replay green).

---

## Inbound topics (broker → mower)

Subscribed on every MQTT connect ([`:270-278`](src/lib/xbot_monitoring/src/xbot_monitoring.cpp#L270)),
all at QoS 0.

| Topic | Payload | Handler | Effect |
|---|---|---|---|
| `actionJson` | JSON `{"action": "<id>", "parameters": "<string>"}` (`parameters` optional, `:341-343`; `action` required, `:301-304`) | `:298-345` | `action == "setParameter"` → writes `mower_power`, `sensor_behavior`, `perimeter_dry_run`, `dock_station_at_home` onto the `mower_logic` reconfigure server (`:307-323`); `action == "getParameter"` → republishes `parameterState/bson` (`:324-336`); **anything else** → `xbot_msgs/ActionData` on ROS `xbot/action_ext` (`:337-344`) |
| `action` | plain action-id string | `:346-350` | `std_msgs/String` on ROS `xbot/action` |
| `teleop` | BSON `{"vx": …, "vz": …}` | `:288-297` | ROS `xbot_monitoring/remote_cmd_vel`, remapped to **`/joy_vel`** (`open_mower.launch:103`) |
| `command` | — | **none** | subscribed at `:276` and matched by no branch in `message_arrived`. **A dead topic — do not use it.** |
| `/teleop`, `/command`, `/action` (leading slash) | — | only `/action` (`:351-357`, logs a deprecation warning) | deprecated; `/teleop` and `/command` are subscribed at `:270-271` and silently dropped |

The app's side: `callAction(id)` publishes the bare id to **`action`** and
`callActionJson(id, [parameters])` publishes `{"action": id, "parameters": …}` to **`actionJson`**, both
at `exactlyOnce` (`../OpenMowerApp/lib/controllers/remote_controller.dart:129-139` →
`mqtt_connection.dart:383-391`). Every action button in the app is one of these two
(`../OpenMowerApp/lib/screens/dashboard.dart:65-460`, `engineering.dart:30,:40`).

### The action-id namespace, and why the mower must be idle

The ids are not invented by the app. Each behaviour registers its own with a prefix, and
`handle_action` compares the **full namespaced string**: `mower_logic:idle/start_mowing` is declared at
[`src/mower_logic/src/mower_logic/behaviors/IdleBehavior.cpp:198`](src/mower_logic/src/mower_logic/behaviors/IdleBehavior.cpp#L198)
and matched at [`:204-209`](src/mower_logic/src/mower_logic/behaviors/IdleBehavior.cpp#L204). The full set is in `src/mower_logic/README.md`
(which lands from branch `task/D-mower_logic-doc`).

`mower_logic` dispatches an action to **the behaviour that is running right now**
([`mower_logic.cpp:901-903`](src/mower_logic/src/mower_logic/mower_logic.cpp#L901),
[`mower_logic.cpp:918-920`](src/mower_logic/src/mower_logic/mower_logic.cpp#L918)), with two ids handled before
dispatch: `mower_logic/reset_emergency` (`:907-911`) and `mower_logic/new_map` (`:913-916`). An id that
matches nothing in the current behaviour is dropped **without any log line**. So:

> **Publish an action only when `robot_state.current_state == "IDLE"`, or it is a no-op.**
> `mower_logic:idle/start_mowing` sent during `MOWING` disappears. This is exactly why `botctrl` waits
> for `IDLE` before publishing, and it is the single most common way to write a test that "does nothing".

The `parameters` field is not decoration: `start_mowing` with `parameters` selects which mowing areas to
run (`IdleBehavior.cpp:207-209` → `MowingBehavior.cpp:65-79`, a comma-separated list of area names, or
`*` for all). The app uses it (`../OpenMowerApp/lib/screens/dashboard.dart:460`).

---

## What breaks if you rename something

| Change | Breaks |
|---|---|
| `robot_state` (MQTT topic) | the app dashboard and every screen that shows state (`mqtt_connection.dart:310,:150-168`); `botctrl`'s motion proof and state log; anything else subscribed to the broker. The ROS side is unaffected, so the mower looks fine and the app goes blank |
| `actions` | the app's button list — it builds the enabled-action set from this topic only (`:306,:194-205`), and it is retained, so a rename leaves stale ids on the broker until the broker is cleared |
| `sensors/<id>/bson` | the app's sensor widgets via the regex `sensors/(.*)/bson` (`:45,:287-301`); the `<id>` also appears in `sensor_infos` and in the E3 radio key table (`xbot_monitoring.cpp:528-538`) |
| `actionJson` / `action` | every action the app and `botctrl` send. Both directions must change together, and the deprecated slash-prefixed twins must not be revived |
| `xbot_monitoring/robot_state` (ROS) | the MQTT bridge stops feeding: `xbot_monitoring.cpp:839` is the only subscriber |
| `FTCPlanner/global_plan`, `DockingFTCPlanner/global_plan` (ROS) | the current followed path silently disappears from the app — `plan1_sub`/`plan2_sub` in `xbot_monitoring` `main()` are the only subscribers, and the plugin's publish name is derived from the plugin-instance id in `params/nav2_controller_server.yaml` `controller_plugins`, so renaming an instance there silently breaks the consumer literal (task-107) |
| `mower_logic/current_state` (ROS) | five consumers, none of them the app directly — see `src/mower_logic/README.md` |
| a `MowerLogic.cfg` field | four packages, and the app's parameter screen (`xbot_monitoring.cpp:316-334`) |

---

## Open questions

- **Is the app the only consumer of the broker?** The shipped app is the only consumer we have read
  (`../OpenMowerApp/lib/io/mqtt_connection.dart:306-312`). The deployed stack also runs `striga_webui`
  and `striga_gonetman` next to the broker
  (`src/striga-os_rpi-gen/stage-striga/40-striga/files/home_ros/docker-compose.yaml:14-35`), and mosquitto
  allows anonymous access (`mosquitto/mosquitto.conf:3,:9`). Nobody has enumerated their subscriptions, so
  "the app is the only consumer" is **assumed, not verified**.
- **`OM_MQTT_PORT="11883"` (`striga-container/striga.env:255`) does not match the deployed broker**, which
  listens on 1883 (`.../40-striga/files/home_ros/docker-compose.yaml:7`,
  `.../mosquitto/mosquitto.conf:2`). The ROS container is host-networked, so nothing maps 11883. Either
  the real machine runs a second listener or this setting is wrong; it needs the owner's machine to
  settle. Note that with `OM_MQTT_ENABLE=False` (the launch default, `open_mower.launch:92`) the port is
  ignored entirely and 1883 is used (`xbot_monitoring.cpp:394-397`).
- **The mosquitto config mount points at a file that does not exist**: the compose mounts
  `./mosquitto/mosquitto.config` (`docker-compose.yaml:10`) while the staged file is
  `mosquitto/mosquitto.conf`. Docker would create a directory. Devops owns this (rule 16), but it is
  reported.
- **The MQTT `/teleop` route is broken in the app and unused.** The app's `sendJoystick` publishes BSON
  to **`/teleop`** with a leading slash (`mqtt_connection.dart:66-78`); the mower handles only
  `prefix + "teleop"` (`:288`) and drops `/teleop` (`:270`). `sendJoystick` has no callers anywhere in
  the app, so nothing hits this today — the live joystick goes over a websocket to port 9002
  (`../OpenMowerApp/lib/controllers/remote_controller.dart:103,:106` → `xbot_remote`,
  `src/lib/xbot_remote/src/xbot_remote.cpp:69-70`, remapped to `/joy_vel` at `open_mower.launch:111`).
  Delete the MQTT path or fix the topic; do not "fix" it by assuming it works.
- **`current_action_progress` is always 0.** It is in the message
  (`src/lib/xbot_msgs/msg/RobotState.msg:6`), copied into the payload (`xbot_monitoring.cpp:571`) and
  sent to the radio (`:231`), and no producer ever assigns it. The app's progress display
  (`mqtt_connection.dart:166`) therefore has nothing to show.
- **`actions` is last-writer-wins.** `publish_actions()` publishes only `last_registered_actions` /
  `last_actions_node` (`:611-617`); the loop over all registered nodes is commented out (`:602-610`).
  That is fine while `mower_logic` is the only registrant, and wrong the moment a second package calls
  `xbot/register_actions` (`:837`) — the app would then lose the mower's buttons.
- **`version/bson` has no consumer in the app** — it is published retained (`:418`) and never subscribed.
- **Startup race:** `setupMqttClient()` runs at `:835`, before the ROS publishers exist (`:853-855`). An
  inbound action or teleop message arriving in that window publishes through a default-constructed
  `ros::Publisher`. Not observed, but the ordering is wrong.
