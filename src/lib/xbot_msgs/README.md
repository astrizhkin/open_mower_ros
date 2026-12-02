# xbot_msgs — the app-facing and radio-facing vocabulary

**Tier: contract.** This package is the vocabulary on the **outside** of the system: what the app sees, what the
base station is told, and how position is described between the GPS driver, the sensor-fusion node and everyone
else. The previous `README.md` was a single heading line (`# xbot_msgs`) — this page replaces it.

## What is here

| group | types |
|---|---|
| position | [`AbsolutePose.msg`](msg/AbsolutePose.msg) |
| GNSS diagnostics | [`GNSSInfo.msg`](msg/GNSSInfo.msg) |
| app state | [`RobotState.msg`](msg/RobotState.msg) |
| sensors | [`SensorInfo.msg`](msg/SensorInfo.msg), [`SensorDataString.msg`](msg/SensorDataString.msg), [`SensorDataDouble.msg`](msg/SensorDataDouble.msg) |
| maps | [`Map.msg`](msg/Map.msg), [`MapArea.msg`](msg/MapArea.msg), [`MapOverlay.msg`](msg/MapOverlay.msg), [`MapOverlayPolygon.msg`](msg/MapOverlayPolygon.msg) |
| actions | [`ActionInfo.msg`](msg/ActionInfo.msg), [`ActionData.msg`](msg/ActionData.msg), [`ActionRequest.msg`](msg/ActionRequest.msg), [`ActionResponse.msg`](msg/ActionResponse.msg) |
| service | [`RegisterActionsSrv.srv`](srv/RegisterActionsSrv.srv) |

Built with `std_msgs`, `geometry_msgs`, `nav_msgs` as message dependencies
([`CMakeLists.txt:4-40`](CMakeLists.txt#L4)). Licence **MIT**, and — unlike its sibling — this package **does ship
a `LICENSE` file** ([`package.xml:9`](package.xml#L9)); the contrast with `mower_msgs` is recorded on
[that page](../../mower_msgs/README.md) and not argued here.

## Who produces and who consumes

| type | producer (as this repo ships it) | consumer |
|---|---|---|
| `AbsolutePose` | GPS driver [`driver_gps_node.cpp:483`](../xbot_driver_gps/src/driver_gps_node.cpp#L483) (`xb_pose`); fusion node [`xbot_positioning.cpp:567`](../xbot_positioning/src/xbot_positioning.cpp#L567) (`xb_pose_out`); simulator [`mower_simulation.cpp:256`](../../mower_simulation/src/mower_simulation.cpp#L256) | `xbot_positioning` (`~xb_pose_in` remapped to `xbot_driver_gps/xb_pose`, [`_localization.launch:5-6`](../../open_mower/launch/include/_localization.launch#L5)), `mower_logic` (the `isGpsGood()` gate, [`mower_logic.cpp:461-469`](../../mower_logic/src/mower_logic/mower_logic.cpp#L461)), `mower_map` |
| `GNSSInfo` | [`driver_gps_node.cpp:485`](../xbot_driver_gps/src/driver_gps_node.cpp#L485) (`gnss_info`) | `mower_logic` ([`:1027`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1027), **queue size 0**) — and the app/MQTT side, which is out of tree |
| `RobotState` | [`monitoring.cpp:319`](../../mower_logic/src/monitoring/monitoring.cpp#L319) (`xbot_monitoring/robot_state`) | [`xbot_monitoring.cpp:839,565`](../xbot_monitoring/src/xbot_monitoring.cpp#L839) → MQTT + E3 telemetry ([`:156`](../xbot_monitoring/src/xbot_monitoring.cpp#L156)) |
| `SensorInfo` / `SensorDataDouble` / `SensorDataString` | [`monitoring.cpp:288,290`](../../mower_logic/src/monitoring/monitoring.cpp#L288); example node [`xbot_sensor_example.cpp:38-39`](../xbot_monitoring/src/xbot_sensor_example.cpp#L38) | [`xbot_monitoring.cpp:516,544,879`](../xbot_monitoring/src/xbot_monitoring.cpp#L516), [`heatmap_generator.cpp:218`](../xbot_monitoring/src/heatmap_generator.cpp#L218) |
| `Map` | [`mower_map_service.cpp:1364`](../../mower_map/src/mower_map_service.cpp#L1364) — **latched** | [`xbot_monitoring.cpp:840`](../xbot_monitoring/src/xbot_monitoring.cpp#L840) → MQTT `map` |
| `MapOverlay` | [`AreaRecordingBehavior.cpp:139`](../../mower_logic/src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L139) | [`xbot_monitoring.cpp:844,708`](../xbot_monitoring/src/xbot_monitoring.cpp#L844) → MQTT `map_overlay` |
| `ActionInfo` (via `RegisterActionsSrv`) | client [`mower_logic.cpp:1001,204`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1001) | server [`xbot_monitoring.cpp:777`](../xbot_monitoring/src/xbot_monitoring.cpp#L777) |
| `ActionData` | [`xbot_monitoring.cpp:855`](../xbot_monitoring/src/xbot_monitoring.cpp#L855) (`xbot/action_ext`) | `mower_logic` behaviours |
| `ActionRequest` / `ActionResponse` | **nobody** — see [Dead types](#dead-types-actionrequest--actionresponse) | **nobody** |

## `AbsolutePose`: one `flags` field, two incompatible flag namespaces

[`msg/AbsolutePose.msg:11-17`](msg/AbsolutePose.msg#L11) defines **two sets of flag constants with overlapping
numeric values** in the same message:

| value | GPS meaning | sensor-fusion meaning |
|---|---|---|
| 1 | `FLAG_GPS_RTK` — corrections applied | `FLAG_SENSOR_FUSION_RECENT_ABSOLUTE_POSE` |
| 2 | `FLAG_GPS_RTK_FIXED` | — |
| 4 | `FLAG_GPS_RTK_FLOAT` | — |
| 8 | `FLAG_GPS_DEAD_RECKONING` | `FLAG_SENSOR_FUSION_DEAD_RECKONING` |

The `flags` field ([`:24`](msg/AbsolutePose.msg#L24)) is documented as *"Flags specific to the source"*, so the
`source` field ([`:23`](msg/AbsolutePose.msg#L23)) selects the interpretation — but nothing enforces that, and the
two namespaces are not namespaced in any way a consumer can see. The safety-bearing consumer is
`mower_logic::isGpsGood()`, which tests `flags & FLAG_SENSOR_FUSION_RECENT_ABSOLUTE_POSE` — **bit 0** — on the
fused pose ([`mower_logic.cpp:466-468`](../../mower_logic/src/mower_logic/mower_logic.cpp#L466)). A message with
`source = SOURCE_GPS` and `FLAG_GPS_RTK` set would satisfy that test for the wrong reason.

Other conventions:
- `epoch_ms` and `received_stamp` are documented as **0 for `source = sensor fusion`**
  ([`:20-21`](msg/AbsolutePose.msg#L20)) — a zero that means *"not applicable"*, not *"the epoch"*.
- Four separate validity booleans (`orientation_valid`, `motion_vector_valid`, `pose_valid`,
  `position_accuracy_valid`, [`:25-28`](msg/AbsolutePose.msg#L25)) gate different fields, and
  `position_accuracy` is only meaningful when its own boolean is set. `mower_logic` compares
  `position_accuracy < max_position_accuracy` **without checking `position_accuracy_valid`**
  ([`:467`](../../mower_logic/src/mower_logic/mower_logic.cpp#L467)) — a default-constructed `0.0` passes any
  accuracy threshold. **Not verified** whether a fusion message ever arrives with that flag clear; that needs a
  running machine.
- The pose chain is remapped, not renamed: the driver publishes `xb_pose`, the fusion node reads `~xb_pose_in` and
  writes `~xb_pose_out`, and [`_localization.launch:5-6`](../../open_mower/launch/include/_localization.launch#L5)
  maps both onto `xbot_positioning/xb_pose`. The simulator publishes the **absolute** topic
  `/xbot_positioning/xb_pose` directly ([`mower_simulation.cpp:256`](../../mower_simulation/src/mower_simulation.cpp#L256)),
  i.e. it injects at the fusion node's *output*.

## `GNSSInfo`: the age fields, and what a zero means

[`msg/GNSSInfo.msg`](msg/GNSSInfo.msg) is diagnostics for the RTK link. Its most consequential line is the
comment on [`:7`](msg/GNSSInfo.msg#L7):

```
float64  rtcm1005_age_sec    # Seconds since last RTCM 1005 received (0 if never)
```

**`0` means *never received***, and the consumer that decides whether a map can be created tests
`0 < rtcm1005_age_sec < 60` ([`mower_logic.cpp:870-873`](../../mower_logic/src/mower_logic/mower_logic.cpp#L870)).
So the gate is written to exclude the zero — but any consumer that reads the field as an age and sorts or
thresholds it the ordinary way will rank *"never received"* as the freshest possible value. The driver side,
including the fact that `dgnss_age_sec` ([`:21`](msg/GNSSInfo.msg#L21)) is **always 0 in UBX mode**, is stated on
the merged [`xbot_driver_gps` page](../xbot_driver_gps/README.md); this page does not restate it.

The one in-repo consumer handles the zero correctly, and it is worth noticing **how**: `mower_logic` subscribes to
`xbot_driver_gps/gnss_info` with **queue size 0** — unbuffered, callback on the connection thread
([`mower_logic.cpp:1027`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1027)) — stores the whole message in
`last_gnss_info` and sets a **separate `has_gnss_info` flag** ([`:923-925,95-96`](../../mower_logic/src/mower_logic/mower_logic.cpp#L923)).
The gate then reads `!has_gnss_info || age <= 0 || age > 60`
([`:870`](../../mower_logic/src/mower_logic/mower_logic.cpp#L870)). So *"never received"* is distinguished from
*"age 0"* by a flag the consumer keeps itself, not by anything in the message. That is the pattern every other
consumer of this field would need, and none of them get it from the type.

Beyond `mower_logic`, the consumers are out of tree. **Not verified:** what a deployed app subscribes to — that
means looking at the running machine, not at this repository.

## `RobotState`: the packed state byte arrives here, and the comment renames value 3

`RobotState` is what the app is shown. Two things about it are worth more than the field list:

1. **`state` is copied verbatim from the packed `HighLevelStatus.state`.**
   [`monitoring.cpp:137`](../../mower_logic/src/monitoring/monitoring.cpp#L137) does `state.state = msg->state;`,
   and that value was built as `(state & 0b11111) | (sub_state << 6)`
   ([`mower_logic.cpp:450-451`](../../mower_logic/src/mower_logic/mower_logic.cpp#L450)). The packing is the
   authoritative finding on [the `mower_msgs` page](../../mower_msgs/README.md); the consequence **here** is that
   the packed byte is forwarded to the app under a comment that describes it as a plain enum.
2. **The comment disagrees with the enum it is describing.** [`msg/RobotState.msg:14`](msg/RobotState.msg#L14)
   says *"Raw state uint8 (0=NULL, 1=IDLE, 2=AUTONOMOUS, **3=RECORDING**)"*, while
   `mower_msgs/HighLevelStatus` defines `HIGH_LEVEL_STATE_MANUAL=3`. Same number, different name, two packages.
   `current_state` / `current_sub_state` ([`:7-8`](msg/RobotState.msg#L7)) carry the human-readable strings, which
   is why the app renders correctly while the numeric field is both packed and mislabelled.

`RobotState` also forwards **both emergency masks** ([`:15-16`](msg/RobotState.msg#L15), filled at
[`monitoring.cpp:122-123`](../../mower_logic/src/monitoring/monitoring.cpp#L122)) — so the two disagreeing
low-level/high-level bit vocabularies documented on
[the `mower_msgs` page](../../mower_msgs/README.md) reach the app side by side, in one message, with no comment
saying which vocabulary applies to which field.

## `SensorInfo`: the sensor contract, and a copy-paste of the GPS flags

[`msg/SensorInfo.msg`](msg/SensorInfo.msg) is the self-describing-sensor contract: `value_type`,
`value_description`, `unit`, optional min/max and critical bounds, and `e3_key`
([`:26-38`](msg/SensorInfo.msg#L26)). The `has_min_max` / `has_critical_low` / `has_critical_high` booleans are
the right pattern — they say when the numbers beside them mean something.

Two blemishes:
- **Lines 17-24 are the GPS flag constants from `AbsolutePose`, pasted into a sensor message**, under the comment
  *"Some flags to describe the GPS fix better"* ([`:17`](msg/SensorInfo.msg#L17)). No `SensorInfo` field uses
  them; they are dead constants that will be ported to ROS 2 as if they mattered.
- **`e3_key` is documented as `0x04xx`** ([`:38`](msg/SensorInfo.msg#L38)) — and the monitoring table that fills
  it is documented on [the `mower_msgs` page](../../mower_msgs/README.md), where the notable case is
  `om_battery_soc` carrying key `0x0000` rather than a `0x04xx` key.

## `ActionInfo.e3_key`: the comment is the app's only documentation of the radio key

[`msg/ActionInfo.msg:4`](msg/ActionInfo.msg#L4):

```
uint16 e3_key    # E3 command key (0x02xx), 0 if not assigned
```

**Every action key the code registers is `0x03xx`.** The two ranges are disjoint, and this comment is one of the
three places the disagreement lives — the guard, the behaviour registrations, and here. The authoritative
statement of the key-table divergence (including the 31-vs-30 count and the missing `0x03E1`) is the merged
[`e3_lib` page](../e3_lib/README.md); this page does not re-argue it. The consequence specific to this package is
about **transport**: `ActionInfo` is the only way the app learns which actions exist and which radio key each one
maps to, and it travels through `RegisterActionsSrv`
([`srv/RegisterActionsSrv.srv:1-2`](srv/RegisterActionsSrv.srv#L1), server
[`xbot_monitoring.cpp:777`](../xbot_monitoring/src/xbot_monitoring.cpp#L777), client
[`mower_logic.cpp:1001`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1001)). A phone cannot see that the
comment is wrong; it can only see the number.

`node_prefix` exists so several nodes can register actions without id collisions
([`srv/RegisterActionsSrv.srv:1`](srv/RegisterActionsSrv.srv#L1)) — as this repo ships it, `mower_logic` is the
only registrant.

## Two `MapArea` messages, and only one of them has the constants

`xbot_msgs/MapArea` and `mower_map/MapArea` have **the same three fields** — `name`, `area_type`,
`geometry_msgs/Polygon area` ([`msg/MapArea.msg:1-3`](msg/MapArea.msg#L1)) — but only the `mower_map` copy defines
the values ([`mower_map/msg/MapArea.msg:1-4`](../../mower_map/msg/MapArea.msg#L1): `AREA_NONE=0`,
`AREA_NAVIGATION=1`, `AREA_MOWING=2`, `AREA_PROHIBITED=3`). The app-facing copy defines **none**.

`mower_map_service` copies between them field by field ([`mower_map_service.cpp:164`](../../mower_map/src/mower_map_service.cpp#L164))
and publishes `area_type` as a bare integer to the app ([`xbot_monitoring.cpp:655`](../xbot_monitoring/src/xbot_monitoring.cpp#L655)).
So the number the app renders is defined only in a package the app never sees. The GeoJSON loader accepts
`area_type` as any integer with no range check ([`mower_map_service.cpp:936-956`](../../mower_map/src/mower_map_service.cpp#L936)),
so an out-of-range value round-trips into the same field. **Owner decision, not ours: unify the two types or
document the values in the app-facing one.** This page does not change either file.

`Map` ([`msg/Map.msg`](msg/Map.msg)) carries the dock and a base-station position (`base_x/base_y/base_z`) alongside
the areas; `MapOverlay`/`MapOverlayPolygon` ([`msg/MapOverlay.msg`](msg/MapOverlay.msg),
[`msg/MapOverlayPolygon.msg`](msg/MapOverlayPolygon.msg)) are the live drawing channel used while recording an
area — `color` is a **free-form string with no format defined**, and `closed` / `line_width` have no documented
defaults.

The field names above are snake_case because `rosidl_adapter` requires it. The keys
`xbot_monitoring` publishes for the same values are string literals and stay camelCase
(`meta.mapWidth`, `meta.mapHeight`, …) — **the wire names did not move with the fields**, and
the two already diverge where the app name differs (`dock_heading` is published as `heading`).

## Dead types: `ActionRequest` / `ActionResponse`

[`msg/ActionRequest.msg`](msg/ActionRequest.msg) (`action_id`, `request_id`, `payload`) and
[`msg/ActionResponse.msg`](msg/ActionResponse.msg) (`action_id`, `request_id`, `response`) have **no reference
anywhere in this repository** — no publisher, no subscriber, no service using them. They are the request/response
half of an action protocol that in practice runs over MQTT (`xbot_monitoring` subscribes to `…/action` and
`…/actionJson` directly, [`xbot_monitoring.cpp:272-278`](../xbot_monitoring/src/xbot_monitoring.cpp#L272)) and
over `ActionData` ([`:855`](../xbot_monitoring/src/xbot_monitoring.cpp#L855)).

**Not verified:** whether the app or an external bridge uses these types. They are generated headers, so an
out-of-tree consumer could. As this repo ships it, they are unused.

## ROS 2

The types themselves are a rename-and-retype job. What carries forward is exactly the part that is wrong today:

- the **`e3_key` comment saying `0x02xx`** will be copied into the `.msg` files verbatim, and the next reader has
  the same false documentation;
- the **packed `state` byte** and the **`3=RECORDING` vs `3=MANUAL` disagreement** survive a port untouched,
  because both are comments;
- the **two `MapArea` types** are a natural thing to unify while touching the package at all — and unifying them
  is a message change, which means app + MQTT + GeoJSON files on disk;
- the **`flags` namespaces sharing values 1 and 8** would be worth separating while the package is open, since
  `sensor_msgs` in ROS 2 has no equivalent convention;
- `ActionRequest`/`ActionResponse` are the cheapest deletion in the whole migration — if the owner confirms no
  out-of-tree consumer, they cost nothing to drop.
