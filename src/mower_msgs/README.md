# mower_msgs — the status and control vocabulary of the whole system

**Tier: contract.** This package defines the messages and services that every other package speaks. It has no
code, so it looks like the easiest package in the tree; it is the one where the **field semantics** are decided,
and those semantics are what the app, the low-level board and the MQTT payload all depend on. This page is new —
the package had no `README.md` at all.

## What is here

| file | what it is |
|---|---|
| [`msg/Status.msg`](msg/Status.msg) | the low-level state of the mower, published at 1 Hz-ish by `mower_comms` |
| [`msg/HighLevelStatus.msg`](msg/HighLevelStatus.msg) | the supervisor state, published by `mower_logic` |
| [`msg/ESCStatus.msg`](msg/ESCStatus.msg) | one motor controller; embedded five times inside `Status` |
| [`msg/Perimeter.msg`](msg/Perimeter.msg) | the boundary-wire coil signals (see [Perimeter](#perimeter-the-boundary-wire-and-a-topic-nothing-publishes)) |
| [`srv/EmergencyModeSrv.srv`](srv/EmergencyModeSrv.srv) | set/clear one emergency bit — **and the definition of the emergency bit numbers** |
| [`srv/HighLevelControlSrv.srv`](srv/HighLevelControlSrv.srv) | the app-facing commands (start, home, new map, reset emergency, delete maps) |
| [`srv/MowerControlSrv.srv`](srv/MowerControlSrv.srv) | mow motor enable / power / direction |
| [`srv/PerimeterControlSrv.srv`](srv/PerimeterControlSrv.srv) | turn boundary-wire sensing on/off |
| [`srv/GPSControlSrv.srv`](srv/GPSControlSrv.srv) | **dead — see [the dead service](#the-dead-service-gpscontrolsrv)** |

Built by `message_generation` with `std_msgs` as the only dependency
([`CMakeLists.txt:4-30`](CMakeLists.txt#L4)); `package.xml` declares
[`CC BY-NC-SA 4.0`](package.xml#L9) and there is **no `LICENSE` file in the package** — see
[Licence](#licence-a-non-commercial-license-on-the-shared-vocabulary).

## Who produces and who consumes

| item | producer (as this repo ships it) | consumers |
|---|---|---|
| `mower/status` (`Status`) | [`mower_comms.cpp:1224`](../mower_comms/src/mower_comms.cpp#L1224), published in `publishStatus` [`:392-495`](../mower_comms/src/mower_comms.cpp#L392) (the publish itself is at [`:491`](../mower_comms/src/mower_comms.cpp#L491)) | `mower_logic`, `xbot_monitoring`'s monitoring node ([`monitoring.cpp:104`](../mower_logic/src/monitoring/monitoring.cpp#L104)), the simulator's own copy ([`mower_comms_sim.cpp:400`](../mower_simulation/src/mower_comms_sim.cpp#L400), [`mower_simulation.cpp:254`](../mower_simulation/src/mower_simulation.cpp#L254)) |
| `mower_logic/current_state` (`HighLevelStatus`) | [`mower_logic.cpp:991`](../mower_logic/src/mower_logic/mower_logic.cpp#L991) — **latched** (`queue 100, latch=true`) | `mower_comms` ([`:48`](../mower_comms/src/mower_comms.cpp#L48)), both US slowdown nodes ([`uss_slowdown.cpp:34`](../mower_comms/src/uss_slowdown.cpp#L34), [`uss_slowdown_costmap.cpp:43`](../mower_comms/src/uss_slowdown_costmap.cpp#L43)), monitoring ([`:127`](../mower_logic/src/monitoring/monitoring.cpp#L127)), every behaviour ([`Behavior.h:25`](../mower_logic/src/mower_logic/behaviors/Behavior.h#L25)) |
| `mower_service/emergency` | server in `mower_comms` [`:1236`](../mower_comms/src/mower_comms.cpp#L1236) | client in `mower_logic` [`:1004`](../mower_logic/src/mower_logic/mower_logic.cpp#L1004); ~20 call sites, e.g. [`:250,325,586,1228`](../mower_logic/src/mower_logic/mower_logic.cpp#L250) |
| `mower_service/high_level_control` | server in `mower_logic` [`:1030`](../mower_logic/src/mower_logic/mower_logic.cpp#L1030) | client in `mower_comms` [`:1166`](../mower_comms/src/mower_comms.cpp#L1166) |
| `mower_service/mow_enabled` | server in `mower_comms` [`:1235`](../mower_comms/src/mower_comms.cpp#L1235) | client in `mower_logic` [`:1003`](../mower_logic/src/mower_logic/mower_logic.cpp#L1003) |
| `/mower_service/perimeter_listen` | **no server in this repo** | client in `PerimeterDocking` [`:354`](../mower_logic/src/mower_logic/behaviors/PerimeterDocking.cpp#L354) |

The simulator advertises the same three service names as `mower_comms`
([`mower_comms_sim.cpp:410-411`](../mower_simulation/src/mower_comms_sim.cpp#L410),
[`mower_simulation.cpp:260-262`](../mower_simulation/src/mower_simulation.cpp#L260)), which is what makes it a
drop-in. The field-by-field **simulator-vs-real comparison is `task-79`'s job**
([`src/mower_simulation/README.md`](../mower_simulation/README.md)) — this page does not restate it.

## `Status`: which fields are read from the board and which are computed here

`publishStatus` fills the message in a fixed order
([`mower_comms.cpp:392-495`](../mower_comms/src/mower_comms.cpp#L392); the message is published at
[``:491`](../mower_comms/src/mower_comms.cpp#L491), after the ESC block is filled). Two groups, and the difference matters to
anyone reading the message:

- **Copied from the low-level board's bitmask** — `mower_status` ([`:396-402`](../mower_comms/src/mower_comms.cpp#L396)),
  `raspberry_pi_power`, `charging`, `esc_power`, `rain_detected`, `uss_timeout`, `battery_empty`, `bms_timeout`
  ([`:406-413`](../mower_comms/src/mower_comms.cpp#L406)), and the battery block `v_battery`, `v_charge`,
  `battery_current`, `battery_soc`, `battery_temperature`, `balancer_temperature`
  ([`:448-453`](../mower_comms/src/mower_comms.cpp#L448)).
- **Computed in `mower_comms`, not reported by the board** — `imu_timeout` is true if the local IMU message is
  older than **0.2 s** *or* the board's bit is set ([`:411`](../mower_comms/src/mower_comms.cpp#L411));
  `ll_timeout` is true if the board's own message is older than **1.0 s**
  ([`:414`](../mower_comms/src/mower_comms.cpp#L414)). Both thresholds are hard-coded; neither is a parameter.
  `mow_enabled` echoes the last `mow_enabled` service call ([`:415`](../mower_comms/src/mower_comms.cpp#L415)).

**`Status` has no `std_msgs/Header`** — it carries a bare `time stamp` field
([`msg/Status.msg:4`](msg/Status.msg#L4)). So there is no `seq`, no `frame_id`, and **no way for a consumer to
detect a dropped `Status` message other than by comparing `stamp` to its own clock**. Worth stating because the
`header.seq` bookkeeping elsewhere in `mower_comms`
([`:999,1012,1159,1160`](../mower_comms/src/mower_comms.cpp#L999)) belongs to *other* message types (`Imu`,
`Range`, `JointState`) — not to anything in this package.

## `ESCStatus`: sparse constants, an undefined zero, and a field that means different things per drive stack

The status constants are **not contiguous and not ordered**
([`msg/ESCStatus.msg:1-9`](msg/ESCStatus.msg#L1)): `DISCONNECTED=99`, `ERROR=100`, `OFF=110`, `OVERHEATED=120`,
`STALLED=150`, `SLIP=160` (with the comment *"#unused at the moment"*), `OK=200`, `RUNNING=201`.

- **`0` is not a defined value.** A default-constructed `ESCStatus` — which is what an unassigned struct in a
  fresh `Status` message is — has `status == 0`, which matches no constant. A consumer that tests
  `status != ESC_STATUS_OK` reads it as a fault; one that tests `status == ESC_STATUS_DISCONNECTED` reads it as
  healthy. Neither is right.
- **Ordering tests are unsafe.** `status >= ESC_STATUS_OK` is not a "is it fine" test, because `RUNNING=201 >
  OK=200` while `STALLED=150` and `OVERHEATED=120` sit below `OK`.
- **`OVERHEATED` is only reachable from the OK branch.** `convertXescStatus` masks the two overtemperature bits
  out before checking for a fault, so a controller reporting overtemperature **plus any other fault** is reported
  as `ERROR`, not `OVERHEATED` ([`mower_comms.cpp:300-325`](../mower_comms/src/mower_comms.cpp#L300)).
- **There is a 5-second startup blind window**: while `esc_power` is off, or within 5 s of the ESC being enabled,
  the status is forced to `OFF` so that a not-yet-answered controller is not reported as disconnected
  ([`:303-305`](../mower_comms/src/mower_comms.cpp#L303)). `CONNECTED_INCOMPATIBLE_FW` is treated as connected
  ([`:306-308`](../mower_comms/src/mower_comms.cpp#L306)).

### `xesc_status` — the authoritative statement

`ESCStatus.xesc_status` is a raw `uint16` fault word whose bit meanings come from **`xesc_msgs::msg::XescState`**, a
different package's vocabulary. **Whether it is populated at all depends on which drive stack is running**, and
this is the one place that says so:

| drive path | `xesc_status` |
|---|---|
| xesc family (VESC / 2040 / yfr4) | **never written.** `convertXescStatus` fills `tacho`, `rpm`, `current`, `temperature_motor`, `temperature_pcb` and leaves `xesc_status` untouched ([`mower_comms.cpp:328-332`](../mower_comms/src/mower_comms.cpp#L328)) — so it is `0` on every message |
| hoverboard | **synthesised** from `xesc_msgs` fault-bit constants ([`HoverboardDrive.hpp:43-56`](../mower_comms/src/HoverboardDrive.hpp#L43)) |
| ODrive | **mapped** from the ODrive error word ([`ODriveDrive.hpp:55`](../mower_comms/src/ODriveDrive.hpp#L55), [`:96-113`](../mower_comms/src/ODriveDrive.hpp#L96)) |

It is not decorative: `mower_comms` ORs the four wheel values and sends them **back down to the low-level board**
([`:482-483`](../mower_comms/src/mower_comms.cpp#L482)). On the xesc family that is an OR of two zeros. The variant pages ([`vesc_driver`](../lib/xesc_ros/vesc_driver/README.md),
[`hoverboard-driver`](../lib/hoverboard-driver/README.md)) describe the sources; they do not restate this table.
The `xesc_2040_driver` and `xesc_yfr4_driver` pages linked here until 2026-12-15 went with their packages (owner
ruling, board task-136); the 2040/yfr4 rows of the table above are now historical — those drive paths no longer
exist in this tree.

The same "a zero that reads as a reading" family applies to the numeric fields: `rpm` is measured on one variant,
derived on another, and **never assigned** on a third (`task-61`), and `temperature_motor` / `temperature_pcb`
were left unset by `xesc_yfr4_driver` (package deleted 2026-12-15, board task-136 — the finding stays as the record
of why the zero reached the message), so [`:331-332`](../mower_comms/src/mower_comms.cpp#L331) copies a zero into
the message. `rpm` is `int16` ([`msg/ESCStatus.msg:14`](msg/ESCStatus.msg#L14)) — a ceiling of 32767 that a mow
motor can plausibly exceed if the units are ever changed.

## `HighLevelStatus`: the `state` byte is packed, and comparing it to the constants is wrong

[`msg/HighLevelStatus.msg:1-10`](msg/HighLevelStatus.msg#L1) defines `HIGH_LEVEL_STATE_NULL/IDLE/AUTONOMOUS/MANUAL`
as `0..3` and `SUBSTATE_1..4` as `0..3` with `SUBSTATE_SHIFT = 6`. The publisher packs both into one `uint8`:

```cpp
high_level_status.state = (currentBehavior->get_state() & 0b11111) |
                          (currentBehavior->get_sub_state() << HighLevelStatus::SUBSTATE_SHIFT);
```
([`mower_logic.cpp:450-451`](../mower_logic/src/mower_logic/mower_logic.cpp#L450))

So the low 5 bits are the state and bits 6-7 are the sub-state. **`state == HIGH_LEVEL_STATE_AUTONOMOUS` is
false whenever a sub-state is set** — a consumer must mask with `0b11111`. Nothing in the message file says this;
the only definition is that one line in `mower_logic`. The human-readable duplicates
(`state_name`, `sub_state_name`) are published alongside, which is why the app can look correct while any
numeric comparison on `state` is wrong.

Other conventions in the same message:
- `current_area`, `current_path`, `current_pose_index` are set to **-1** when not mowing
  ([`mower_logic.cpp:443-445`](../mower_logic/src/mower_logic/mower_logic.cpp#L443)) — a sentinel, not a value.
- The publisher is **latched**, so a late-joining subscriber gets the last state immediately
  ([`:991`](../mower_logic/src/mower_logic/mower_logic.cpp#L991)).
- `emergency` here is the supervisor's own flag, distinct from `Status.emergency`; the two are produced by
  different code and can disagree for a cycle.

## The emergency bit contract — two numbering schemes on one byte

`Status` carries both a collapsed `emergency` bool and two raw masks
([`msg/Status.msg:21-22,40-42`](msg/Status.msg#L21)). The masks are documented by **two different sets of
constants that do not agree**:

| bit | [`srv/EmergencyModeSrv.srv:1-8`](srv/EmergencyModeSrv.srv#L1) (high-level vocabulary) | [`mower_comms/src/ll_datatypes.h:44-49`](../mower_comms/src/ll_datatypes.h#L44) (low-level vocabulary) |
|---|---|---|
| 0 | `EMERGENCY_ESC` | — |
| 1 | `EMERGENCY_LOW_BATTERY` | `EMERGENCY_CONTACT1_BIT` (*"primary emergency button"*) |
| 2 | `EMERGENCY_POSE` | `EMERGENCY_CONTACT2_BIT` |
| 3 | `EMERGENCY_GPS` | `EMERGENCY_CONTACT3_BIT` |
| 4 | `EMERGENCY_TEMPERATURE` | `EMERGENCY_CONTACT4_BIT` |
| 5 | `EMERGENCY_STATUS_TIMEOUT` | `EMERGENCY_ROS_TIMEOUT` |
| 6 | `EMERGENCY_BEHAVIOR` | `EMERGENCY_HIGH_LEVEL` |
| 7 | `EMERGENCY_7` — **a nameless placeholder** | — |

`emergency_low_level` is overwritten from the board every cycle
([`mower_comms.cpp:433`](../mower_comms/src/mower_comms.cpp#L433)) and `emergency_high_level` is set by
`mower_logic` through the service. **Bits 1-4 therefore mean different things depending on which mask you are
reading**, and both masks are published in the same message. Bit 7 is used for the latched bumper emergency and
has no name in the message
([`:426-429`](../mower_comms/src/mower_comms.cpp#L426)) — and it is only set when
`mower_logic_config.sensor_behavior != 0`.

`EMERGENCY_ALL = 100` is **not a bitmask**: it is a sentinel meaning "all bits", handled as a special case in the
service handler ([`:759-765`](../mower_comms/src/mower_comms.cpp#L759)). OR-ing it with anything produces a value
no handler understands.

The collapsed bool is computed, not copied:
`status_msg.emergency = isEmergency()` and `temporary_emergency = isTemporaryEmergency()`
([`:443-444`](../mower_comms/src/mower_comms.cpp#L443)). `isTemporaryEmergency()` returns false if any high-level
bit is set with no expiry, and otherwise requires the low-level mask to be **either 0 or exactly
`1 << EMERGENCY_HIGH_LEVEL`** ([`:187-194`](../mower_comms/src/mower_comms.cpp#L187)) — so a kill-switch bit set
by the board makes the emergency non-temporary, and the `true &&` at [`:193`](../mower_comms/src/mower_comms.cpp#L193)
is a leftover that hides which clause actually decides. High-level bits with a `duration` expire automatically in
`updateEmergencyBits` ([`:196-205`](../mower_comms/src/mower_comms.cpp#L196)); that is what the `duration` field
in the service is for.

## The dead service: `GPSControlSrv`

`mower_msgs/srv/GPSControlSrv.srv` — `gps_enabled`, `reason`
([`srv/GPSControlSrv.srv:1-3`](srv/GPSControlSrv.srv#L1)) — has **no server and no client anywhere in this
repository**. Every GPS-state call uses the identically-shaped service defined in
`xbot_positioning`: the client is [`mower_logic.cpp:999`](../mower_logic/src/mower_logic/mower_logic.cpp#L999)
(`xbot_positioning/set_gps_state`), the server is
[`xbot_positioning.cpp:333`](../lib/xbot_positioning/src/xbot_positioning.cpp#L333). Two packages defining the
same service shape is a trap for anyone who guesses the wrong namespace — the call fails on type name, not on
arguments. **Owner decision, not ours: delete `mower_msgs/srv/GPSControlSrv.srv`, or make it the canonical one
and change the callers.** This page does not delete it.

## `Perimeter`: the boundary wire, and a topic nothing publishes

`Perimeter.msg` is three `float32` coil signals — `left`, `center`, `right`
([`msg/Perimeter.msg:3-5`](msg/Perimeter.msg#L3)). Its header comment says *"Will be published, if the
mowgl/perimeter_listen has been called"* — **that service name no longer exists**; the code calls
`/mower_service/perimeter_listen` ([`PerimeterDocking.cpp:354`](../mower_logic/src/mower_logic/behaviors/PerimeterDocking.cpp#L354)).

As this repo ships it:
- the **consumer** is real and substantial — the whole perimeter docking/undocking/follow state machine subscribes
  to `/mower/perimeter` with **queue size 0** and TCP no-delay
  ([`PerimeterDocking.cpp:353,40-41`](../mower_logic/src/mower_logic/behaviors/PerimeterDocking.cpp#L353)) and
  uses the sign of `left`/`right` to determine cable polarity ([`:102`](../mower_logic/src/mower_logic/behaviors/PerimeterDocking.cpp#L102));
- **no node in this repository publishes `/mower/perimeter`**, and **no node serves
  `/mower_service/perimeter_listen`**.

So the perimeter path is driven from outside this tree — most plausibly a low-level bridge that is not vendored
here. **Not verified:** whether a deployed machine runs such a bridge. Per §4.1, this is a statement about the
repository; settling it on a robot means `rostopic list` and `rosservice list`. The comment's stale service name
is the tell that this path predates the current service naming.

## The app-facing commands

`HighLevelControlSrv` is the vocabulary the app and the radio both use
([`srv/HighLevelControlSrv.srv:1-7`](srv/HighLevelControlSrv.srv#L1)): `START=1`, `HOME=2`, `S1=3`, `S2=4`,
`NEW_MAP=253`, `RESET_EMERGENCY=254`, `DELETE_MAPS=255`. On the app side these arrive over MQTT, whose wire form
is documented at the repository root in [`MQTT.md`](../../MQTT.md); on the radio side they arrive as E3 action
keys. The key table itself is the subject of the merged [`e3_lib` page](../lib/e3_lib/README.md) — this page does
not restate it. Note that `DELETE_MAPS=255` is a destructive command with the same shape as every other command:
no confirmation field, no argument.

`MowerControlSrv` ([`srv/MowerControlSrv.srv:1-3`](srv/MowerControlSrv.srv#L1)) takes `mow_enabled`, `mow_power`,
`mow_direction`; `mow_direction` has **no constants defined** and no documented range.

## Monitoring reads `Status` into the sensor table

The monitoring node maps `Status` fields to named sensors with an E3 key column
([`monitoring.cpp:82-96`](../mower_logic/src/monitoring/monitoring.cpp#L82)): `om_v_charge` → `0x0400`,
`om_v_battery` → `0x0401`, `om_battery_current` → `0x0403` … `om_mow_motor_rpm` → `0x040E`. Three observations
that belong to this package's story:
- **`om_battery_soc` carries key `0x0000`**, not a `0x04xx` key
  ([`:84`](../mower_logic/src/monitoring/monitoring.cpp#L84));
- **four entries are commented out** — the per-wheel ESC temperatures `0x0406`, `0x0407`, `0x0409`, `0x040A`
  ([`:88-92`](../mower_logic/src/monitoring/monitoring.cpp#L88)) — so a 4-wheel machine reports two ESC
  temperatures, not four;
- this table is where the `0x04xx` sensor keys exist in code at all. What the E3 radio actually transmits is a
  different range (`0x0800-0x0808`), documented on the [`e3_lib` page](../lib/e3_lib/README.md) and tracked as
  `task-65`; this page links it rather than re-arguing it.

## ROS 2

The package itself is the cheap part: `rosidl` generation replaces `message_generation`, and the field list does
not change. What does not port is everything above:

- a **packed `state` byte** with an undocumented mask survives a port silently, because the generated code is
  identical in shape;
- **`xesc_status` carrying another package's fault bits** means the port has to decide whether `xesc_msgs`
  vocabulary stays, and the per-drive-path table above is the input to that decision;
- **no header on `Status`** means no `seq` and no `frame_id` in ROS 2 either — if the migration wants
  drop-detection or frame-correct transforms, that is a message change, which is an app + firmware + MQTT change;
- the **two emergency bit vocabularies** are the single highest-value thing to unify before the port, because
  after it there will be two more copies of each.

## Licence: a non-commercial license on the shared vocabulary

`package.xml` declares `<license>CC BY-NC-SA 4.0</license>`
([`package.xml:9`](package.xml#L9)), maintainer Clemens Elflein ([`:8`](package.xml#L8)), upstream URL
`ClemensElflein/OpenMower` ([`:11`](package.xml#L11)), and there is **no `LICENSE` file in the package**. CC
BY-NC-SA is a **non-commercial** licence, and this package is the vocabulary that the app, the firmware and every
other package in the tree depend on. That is a question for the owner, not a code defect, and it is out of scope
for this task — but a page about a contract should say what the contract is under. For comparison, the sibling
message package [`src/lib/xbot_msgs`](../lib/xbot_msgs/README.md) ships a `LICENSE` file.
