# xesc_ros — one ESC abstraction, four packages, and the fault vocabulary of the whole drive system

**TIER: contract.** This family is how the mower talks to a motor controller. It is also, quietly, the place
where **every** drive stack in the product agrees on what a motor-controller fault means — including the two
stacks that never touch an xESC. Read it as three contracts: a four-method C++ interface, one message whose
bit values have escaped their own package, and one parameter that decides whether a safety check sees a real
shaft speed.

## The family

| package | what it is | size |
|---|---|---|
| [`xesc/`](xesc/package.xml) | metapackage — and it lists only `xesc_msgs` and `xesc_driver` ([`package.xml:13-14`](xesc/package.xml#L13)), **not** `xesc_interface` and not the variants | 3 + 20 lines |
| [`xesc_interface/`](xesc_interface/include/xesc_interface/xesc_interface.h) | the abstract ESC: one header, four pure virtuals | 22 lines |
| [`xesc_msgs/`](xesc_msgs/msg/XescState.msg) | the wire type: fault bits, connection states, telemetry | 33 + 1 lines |
| [`xesc_driver/`](xesc_driver/src/xesc_driver.cpp) | the façade: reads one parameter, picks a variant, forwards four calls | 58 + 41 lines |
| [`vesc_driver/`](vesc_driver/README.md) | the one variant this tree still has — VESC is the ruling hardware (2 752 lines of `.h`/`.cpp` incl. its scenario test) | 2 752 lines |
| ~~`xesc_2040_driver/`, `xesc_yfr4_driver/`~~ | **deleted 2026-12-15 by owner ruling (board task-136)** — both were catkin manifests under a `COLCON_IGNORE`, so the build never saw them, no launch file named them, and no package depended on them; their variant pages went with the directories (−1 353 lines of `.h`/`.cpp`, −1 738 lines total). The façade still answers both type names with a named refusal, because `xesc_type` comes from a deployed parameter file that can outlive the package | was 717 + 636 lines |

## The ABI is four methods — and it is not a plugin

```cpp
virtual void getStatus(xesc_msgs::msg::XescStateStamped &state)=0;
virtual void getStatusBlocking(xesc_msgs::msg::XescStateStamped &state)=0;
virtual void setDutyCycle(float duty_cycle)=0;
virtual void stop()=0;
```
([`xesc_interface.h:14-17`](xesc_interface/include/xesc_interface/xesc_interface.h#L14)) — the post-H1
form (the four virtuals themselves are byte-unchanged since ROS 1). For H2 implementers copying
this, the two spellings are NOT interchangeable: in **C++**, a generated type always carries the
`msg` namespace (`xesc_msgs::msg::XescStateStamped`); in a **`.msg` file**, the same type is written
two-part — `std_msgs/Header` — because Jazzy's `rosidl_adapter` accepts at most one `/` in a field
type (`std_msgs/msg/Header` is rejected; proven by the H1 brief erratum and the reviewer's probes).

That is the whole abstraction. Note what is **absent**: there is no `connect()`, `initialize()` or `ok()`.
Each variant opens its serial port **in its constructor** — `vesc_.start(port)` at
[`vesc_driver.cpp:59`](vesc_driver/src/vesc_driver.cpp#L59) — and signals failure by throwing
(`ros::InvalidParameterException`, [`:46`](vesc_driver/src/vesc_driver.cpp#L46)). A rewrite that wants lazy
connect or reconnect has to add it to the interface, which changes every implementation.

**The variant choice is a hard-coded `if/else`, not a plugin loader** — in the ROS 1 form it read:

```cpp
if(xesc_type == "xesc_2040")      { … Xesc2040Driver … }
else if(xesc_type == "xesc_mini") { … VescDriver … }
else if (xesc_type == "xesc_yfr4"){ … XescYFR4Driver … }
else { ROS_ERROR_STREAM(…); ros::shutdown(); xesc_driver = nullptr; }
```

That was the catkin file, which H2 replaced; the three anchors below are the **catkin-era** file's lines and are
kept as provenance for the shape, not as a pointer into the current source
(`xesc_driver` included all three variant headers at [`xesc_driver.h:10-12`](xesc_driver/include/xesc_driver/xesc_driver.h#L10)
and linked all three at [`CMakeLists.txt:12-14`](xesc_driver/CMakeLists.txt#L12); an unknown value shut the node
down at [`:22-25`](xesc_driver/src/xesc_driver.cpp#L22)).

**What stands on this branch** (H2 §3.2, plus the 2026-12-15 owner ruling of board task-136): the façade links
exactly one variant — `vesc_driver` — and every other `xesc_type` gets one named refusal, `kUnportedTypeMessage`
([`xesc_driver.h`, the `kUnportedTypeMessage` constant](xesc_driver/include/xesc_driver/xesc_driver.h#L37)),
a null driver, and no shutdown call from inside the library
([`xesc_driver.cpp`, the `xesc_mini` arm and its `else`](xesc_driver/src/xesc_driver.cpp#L29)). The
`xesc_2040`/`xesc_yfr4` arms are gone with their packages; the refusal is not, because `xesc_type` arrives from a
deployed parameter file that can outlive the package set.

> **`pluginlib` is declared in all four packages and used in none of them.** It appears in
> [`xesc_driver/package.xml:18`](xesc_driver/package.xml#L18) and in the `CATKIN_DEPENDS` of every variant,
> but a grep of the whole tree finds no `PLUGINLIB_EXPORT_CLASS`, no plugin XML and no `ClassLoader` — unlike
> [`ftc_local_planner`](../ftc_local_planner/README.md), which really is a plugin. It is inherited from the
> upstream `vesc` lineage. Two consequences: the ROS 2 move needs **no pluginlib port** here, and adding a
> fourth variant means editing `xesc_driver.cpp`, its `CMakeLists.txt` and its `package.xml` — every driver
> build links every variant.

## How this product actually uses it: as a library, not as a node

`xesc_driver_node.cpp` exists, but **no launch file in this repository starts it** — a grep of every `*.launch`
for `xesc_driver`, `vesc_driver`, `xesc_2040_driver` and `xesc_yfr4` returns nothing, and the node's status
topic `sensors/core` ([`xesc_driver_node.cpp:23`](xesc_driver/src/xesc_driver_node.cpp#L23)) has **no
subscriber anywhere in the tree**.

Instead, **`mower_comms` links `xesc_driver` and constructs it in its own process**
([`mower_comms.cpp:34`](../../mower_comms/src/mower_comms.cpp#L34),
[`:112`](../../mower_comms/src/mower_comms.cpp#L112),
[`:1219`](../../mower_comms/src/mower_comms.cpp#L1219)), guarded by two conditions:
`mower_esc_enabled` — which is `$(env OM_ENABLE_MOWER)`
([`_comms.launch.py`](../../open_mower/launch/include/_comms.launch.py)) — and the presence of the
`~/mower_xesc/xesc_type` parameter ([`mower_comms.cpp:1218`](../../mower_comms/src/mower_comms.cpp#L1218),
the namespace from [`:1164`](../../mower_comms/src/mower_comms.cpp#L1164)). It then calls the interface
directly: `setDutyCycle(speed_mow)` ([`:257`](../../mower_comms/src/mower_comms.cpp#L257)),
`getStatus(last_mow_status)` ([`:456`](../../mower_comms/src/mower_comms.cpp#L456)), and on shutdown
`setDutyCycle(0.0)` + `stop()` ([`:1393-1394`](../../mower_comms/src/mower_comms.cpp#L1393)).

What that means for anyone reading the node as the contract:

- there is **no `duty_cycle` topic** in the product — the node's `~duty_cycle` subscriber
  ([`xesc_driver_node.cpp:20`](xesc_driver/src/xesc_driver_node.cpp#L20), queue 0, `tcpNoDelay`) is unused here;
- the serial port is owned by `mower_comms`, so a second process cannot open it;
- the driver's failure is `mower_comms`' failure — there is no separate node to respawn.

For anyone who *does* run the node: it publishes `sensors/core` (`XescStateStamped`, queue 10, not latched),
loops `getStatusBlocking` → publish with **no rate limit**
([`:30-33`](xesc_driver/src/xesc_driver_node.cpp#L30)) — the loop's rate is whatever the serial round-trip
allows — and `ros::init` names the node **`xesc_2040_driver_node`** whatever the variant turns out to be
([`:17`](xesc_driver/src/xesc_driver_node.cpp#L17)).

## Selection: three variables, and only two of them are real

| what | who reads it | values |
|---|---|---|
| `xesc_type` | the façade dispatch (`xesc_driver.cpp`, the `xesc_mini` arm and its `else`) | accepted here: `xesc_mini`. `xesc_2040` and `xesc_yfr4` are refused by name — their packages were deleted 2026-12-15 (board task-136) |
| `OM_DRIVE_ESC_TYPE` | `_comms.launch:46` includes `_$(env OM_DRIVE_ESC_TYPE).launch` — selects the **drive** stack (odrive / hoverboard / …) | launch-file names |
| `OM_MOWER_ESC_TYPE` | **nothing in this repository** | see below |

`xesc_type` comes from the body's parameter file, loaded at
[`_comms.launch.py`](../../open_mower/launch/include/_comms.launch.py) from
`params/hardware_specific/$(env OM_BODY)/comms_params.yaml`. **The only such file in the tree sets it to
`xesc_mini`** ([`STRIGA/comms_params.yaml:17`](../../open_mower/params/hardware_specific/STRIGA/comms_params.yaml#L17)).

`OM_MOWER_ESC_TYPE` appears in exactly two places — the example config
([`config/mower_config.sh.example:57`](../../../config/mower_config.sh.example#L57)) and the config schema
([`config/mower_config.schema.json:36-48`](../../../config/mower_config.schema.json#L36)) — and **no launch
file or node reads it**. Worse, the schema and the factory disagree in both directions:

- the schema offers `xesc_mini_w_r4ma` and `xesc_2040_w_r4ma`
  ([`schema.json:42-43`](../../../config/mower_config.schema.json#L42)), which the factory **rejects** —
  an `xesc_type` of either value hits the `else` branch and shuts the driver down;
- the factory accepts `xesc_yfr4`, which the schema **does not offer**.

So the schema is not documentation of this family; it is a second, drifting description of it.

## `xesc_msgs` is the fault vocabulary of every drive stack

`XescState.msg` defines 12 fault bits
([`:2-13`](xesc_msgs/msg/XescState.msg#L2)), 4 connection states
([`:16-19`](xesc_msgs/msg/XescState.msg#L16)) and 13 data fields
([`:21-33`](xesc_msgs/msg/XescState.msg#L21)). The variants translate their own protocol's codes into those
bits — `vesc_driver` does it in one switch
([`vesc_driver.cpp:82-113`](vesc_driver/src/vesc_driver.cpp#L82)).

Then the bits escape. `mower_msgs/ESCStatus` has a field `xesc_status`
([`ESCStatus.msg:17`](../../mower_msgs/msg/ESCStatus.msg#L17)) that is filled in by drive stacks that are not
xESC at all: the hoverboard stack ORs `XESC_FAULT_*` constants into it
([`HoverboardDrive.hpp:43-56`](../../mower_comms/src/HoverboardDrive.hpp#L43)) and the ODrive stack maps its
errors into the same bits ([`ODriveDrive.hpp:55`](../../mower_comms/src/ODriveDrive.hpp#L55),
[`:74`](../../mower_comms/src/ODriveDrive.hpp#L74),
[`:96-113`](../../mower_comms/src/ODriveDrive.hpp#L96)). **Renumbering or renaming a fault bit in `xesc_msgs`
therefore breaks hoverboard and ODrive behaviour too**, even though neither package links this family's driver.

### The fields the safety supervisor actually reads

`mower_comms` converts a state into an `ESCStatus` in `convertXescStatus`
([`mower_comms.cpp:298-333`](../../mower_comms/src/mower_comms.cpp#L298)):

- status enum, in this order: ESC off (also a **5-second grace** after enabling, to avoid a false
  "disconnected", [`:303-305`](../../mower_comms/src/mower_comms.cpp#L303)) → `DISCONNECTED` unless
  `connection_state` is `CONNECTED` or `CONNECTED_INCOMPATIBLE_FW`
  ([`:306-310`](../../mower_comms/src/mower_comms.cpp#L306)) → `ERROR` for any fault bit **other than the two
  temperature bits** ([`:300-301`](../../mower_comms/src/mower_comms.cpp#L300),
  [`:311-314`](../../mower_comms/src/mower_comms.cpp#L311)) → `OK`, then downgraded to `OVERHEATED` if either
  temperature bit is set ([`:320-325`](../../mower_comms/src/mower_comms.cpp#L320));
- five data fields copied verbatim: `tacho`, `rpm`, `current_input → current`, `temperature_motor`,
  `temperature_pcb` ([`:328-332`](../../mower_comms/src/mower_comms.cpp#L328)).

`mower_logic` then treats `status <= ESC_STATUS_ERROR` as an emergency — for the mow ESC **only when
`enable_mower`** ([`mower_logic.cpp:575-579`](../../mower_logic/src/mower_logic/mower_logic.cpp#L575)) — and
checks `OVERHEATED` separately ([`:594-597`](../../mower_logic/src/mower_logic/mower_logic.cpp#L594)). The
**I²R thermal model** is built from `current` and the configured `wheel_motor_phase_resistance`
([`:284-294`](../../mower_logic/src/mower_logic/mower_logic.cpp#L284)) — for the **wheel** ESCs; the mow ESC's
own check is the blade-RPM one described on the [`mower_logic` page](../../mower_logic/README.md).

> **`motor_pole_pairs` is load-bearing for a safety check.** For `xesc_mini`, `rpm` is not measured — it is
> derived: `speed_erpm / pole_pairs`
> ([`vesc_driver.cpp:182`](vesc_driver/src/vesc_driver.cpp#L182)) — and a missing parameter **silently defaults
> to 4** with only a warning ([`:50-52`](vesc_driver/src/vesc_driver.cpp#L50)). That `rpm` is what the blade
> low-RPM emergency compares against. Get `motor_pole_pairs` wrong and a safety check is comparing a scaled
> number it does not know is scaled.

## The parameter surface, as shipped

The whole production configuration for this family is one block,
[`STRIGA/comms_params.yaml:16-23`](../../open_mower/params/hardware_specific/STRIGA/comms_params.yaml#L16):

```yaml
mower_xesc:
  xesc_type: "xesc_mini"
  serial_port: "/dev/ttyAMA4"
  motor_pole_pairs: 4
  has_motor_temp: true
  min_motor_rpm_critical: 1300
  min_motor_rpm: 1800
  max_motor_rpm: 3200
```

**Four of those seven keys are not read by the variant that is selected.** `has_motor_temp` was read only by
`xesc_2040_driver` (that package was deleted 2026-12-15 by owner ruling, board task-136 — its page and its
`xesc_2040_driver.cpp:46` anchor went with it), and from here on it is read by nothing at all. Likewise
`min_motor_rpm_critical`, `min_motor_rpm` and `max_motor_rpm` are read by **nothing in the family**: the
generic limit mechanism looks up `<name>_min` / `<name>_max`
([`vesc_driver.cpp:196,215`](vesc_driver/src/vesc_driver.cpp#L196)) and the only limit instantiated is
`duty_cycle` ([`:41`](vesc_driver/src/vesc_driver.cpp#L41)). What `xesc_mini` actually needs is
`serial_port` — missing means `ROS_FATAL` and a throw
([`:44-47`](vesc_driver/src/vesc_driver.cpp#L44)) — plus optional `motor_pole_pairs` and
`duty_cycle_min` / `duty_cycle_max`. Per-variant parameter lists belong on the variant pages.

The transport itself is `serial::Serial`, held by value in each variant's interface
([`vesc_interface.h:157`](vesc_driver/include/vesc_driver/vesc_interface.h#L157); the matching
`xesc_2040_interface.h:96` / `xesc_yfr4_interface.h:88` anchors went with those packages on 2026-12-15,
board task-136). `serial`
is **not ported to ROS 2** — recorded in the team workspace's `team/research/ros2-migration.md`, which is not
part of this repository — so every variant needs a transport replacement regardless of what else changes; after
the deletion the only variant left needing one is the VESC driver.

## Upstream heritage, and what this fork changed

Kept here because it is the only record of it, and the file it lives on replaced the fork's own README:

- **License Apache-2.0** ([`LICENSE`](LICENSE)); a portion of these packages was developed by Michael T.
  Boulet at MIT under a **BSD 3-clause** licence until Dec 2016 in `mit-racecar/vesc`, and from Nov 2019
  SoftBank Corp. took over development ([`vesc_driver/README.md`](vesc_driver/README.md)).
- The fork's stated purpose was a **stable, higher-performance VESC driver**: the author's words were that
  parts of the original read badly — *"e.g. 'TODO: we need a mutex here'"* — and that he *"didn't like the
  threading model of the driver implementation"*.
- The second change is the one that matters to us: **the abstraction layer that lets several xESC controllers
  share one ROS interface** (`xesc_driver`), originally for `xesc_mini` and `xesc_2040`; `xesc_yfr4` came later.

## Hazards

- **FIXED AT H1 (`task/H1-xesc-msgs-interface`, merged `a9718a93`) — kept as evidence:
  `xesc_interface` declared no dependency on `xesc_msgs`.** The pre-H1 catkin `package.xml` had no
  `<depend>` at all and the pre-H1 `CMakeLists.txt` (lines 7–10 then — the file was rewritten at H1,
  so those anchors no longer exist) had no `find_package(xesc_msgs)`, while its only header included
  a generated `xesc_msgs` type. It built only because whoever includes it had already found the
  messages. H1 added the manifest dependency and its ament equivalent. The entry stays because a
  manifest that lies about its includes is a defect class, not a one-off.
- **FIXED AT H1 (same branch/merge) — kept as evidence: malformed install rule.** The pre-H1
  catkin `CMakeLists.txt:15` (anchor gone; H1 replaced the whole file, whose header comment records
  the replacement) read `install(DIRECTORY include ${PROJECT_NAME}/ …)` — a space where the path
  separator belongs, so the second argument names a directory that does not exist next to the file.
  **Still not verified at runtime** (no catkin-era build ever exercised it); kept as evidence because
  it is the same defect class as `blp_plugin.xml` in
  [`ftc_local_planner`](../ftc_local_planner/README.md) — that one is still live.
- **Mixed C++ standards inside one family**: `xesc_interface` sets C++17
  ([`CMakeLists.txt:18`](xesc_interface/CMakeLists.txt#L18) — the ament-era line) while `xesc_driver`
  compiles `-std=c++11`
  ([`CMakeLists.txt:4`](xesc_driver/CMakeLists.txt#L4)).
- `xesc_driver` declares `serial` and `pluginlib` as direct dependencies
  ([`package.xml:18,22`](xesc_driver/package.xml#L18)) that its own sources do not use.
- The node keeps a **global raw pointer** and creates the subscriber before the driver it forwards to
  ([`xesc_driver_node.cpp:7,20,25`](xesc_driver/src/xesc_driver_node.cpp#L7)); the null check at
  [`:10`](xesc_driver/src/xesc_driver_node.cpp#L10) is what makes that survivable.
- The metapackage omits `xesc_interface` and the variant packages
  ([`xesc/package.xml:13-14`](xesc/package.xml#L13)), so "depend on `xesc`" does not give you a working ESC
  stack.

## Open questions

- Should `OM_MOWER_ESC_TYPE` be wired to something, or removed? Today it is a schema entry with no reader, and
  its enum contradicts the factory.
- Is the `xesc_driver_node` path dead weight — keep it for bench use, or delete it so the contract is only the
  library?
- Are `min_motor_rpm` / `max_motor_rpm` / `min_motor_rpm_critical` meant to do something (a blade-speed
  governor) or are they residue from a variant that is not selected?
- Does the owner want the fault-bit vocabulary in `xesc_msgs` to stay the cross-stack lingua franca, or should
  `mower_msgs::ESCStatus` own its own codes?
