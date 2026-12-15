# The parameter surface — what is loaded, what is dead, and what is set twice

**Tier: contract.**

**A decision, written down so the next reader knows it was not an accident:** this page owns the parameter files —
which exist, which are loaded, into which namespace, and which contradict each other.
[`../README.md`](../README.md) stays the package entry point and
[the launch-tree page](../launch/README.md) owns the switches that select these files; neither repeats this table.
**This page also owns the rules a cross-node parameter read obeys at runtime** (the section near the end): they bind
every node that reads another node's parameters, not the package that measured them.

## Two premises that look true from the file list and are not

Both were checked before writing, and both change how the directory should be read.

1. **`direct_gps_params.yaml` and `split_gps_params.yaml` are not unreferenced.** No launch file names them, because
   the filename is **built**: `_gps.launch:12` loads
   `params/hardware_specific/$(env OM_BODY)/$(env OM_RADIO_MODE)_gps_params.yaml`. A search for the literal name
   finds nothing; the file is chosen by the value of `OM_RADIO_MODE`.
2. **`drive4x4.yaml` is not one of three alternatives.** It is loaded by **both** drive includes —
   [`_hoverboard4x4.launch:2`](../launch/include/_hoverboard4x4.launch#L2) and
   [`_odrive_can4x4.launch:2`](../launch/include/_odrive_can4x4.launch#L2) — and then the ESC-specific file is loaded
   on top of it at `:3`. So the drive configuration is **shared base + one overlay**, not three parallel configs, and
   **the load order decides which value survives where the two files set the same key.**

## What is loaded, by whom, into what namespace

| file | loaded by | condition | lands in |
|---|---|---|---|
| `hardware_specific/$(env OM_BODY)/comms_params.yaml` | [`_comms.launch.py`](../launch/include/_comms.launch.py), [`_comms_sim.launch.py`](../launch/include/_comms_sim.launch.py) | **`unless`** `OM_EXT_COMMS_PARAMS` is set | `mower_comms` |
| `…/$(env OM_RADIO_MODE)_gps_params.yaml` | [`_gps.launch:12`](../launch/include/_gps.launch#L12) | **`unless`** `OM_EXT_GPS_PARAMS` is set | `xbot_driver_gps` |
| `…/radio_params.yaml` | [`_gps.launch:37`](../launch/include/_gps.launch#L37) | **`if`** `OM_EXT_RADIO_PARAMS` is set — **the in-repo file is never loaded** | `xbot_radio` |
| `…/drive4x4.yaml` | `_hoverboard4x4.launch:2`, `_odrive_can4x4.launch:2` | unconditional, `subst_value="true"` | `front` / `rear` groups |
| `…/hoverboard4x4.yaml` | `_hoverboard4x4.launch:3` | unconditional, `subst_value="true"` | `front` / `rear` |
| `…/odrive4x4.yaml` | `_odrive_can4x4.launch:3` | unconditional, `subst_value="true"` | `odrive_driver`, `front`, `rear` |
| `…/urdf.xml` | [`_move_base.launch.py`](../launch/include/_move_base.launch.py) | **`unless`** `OM_EXT_URDF` is set | `robot_model` param |
| `gamepads/$(env OM_GAMEPAD).yaml` | [`_teleop.launch.py`](../launch/include/_teleop.launch.py), [`remote_gamepad_control.launch.py`](../launch/remote_gamepad_control.launch.py) | inside the **`unless xbox360`** group | `joy_teleop` |

**`radio_params.yaml` is the odd one out.** Every other in-repo hardware file is loaded when its `OM_EXT_*` override
is *empty*; this one sits behind `if="$(eval optenv('OM_EXT_RADIO_PARAMS')!='')"` — the same guard as the override —
so **the file in this repository is loaded only if an external file with the same name exists under `PARAMS_PATH`.**
Read literally, the in-repo copy is unreachable: the guard tests the override variable, and the path it loads is
`$(env PARAMS_PATH)/$(env OM_EXT_RADIO_PARAMS)`, not the in-repo path.

## One body, and the serial-port map it implies

`params/hardware_specific/` contains **exactly one body directory, `STRIGA/`, with 8 files**. `$(env OM_BODY)` is a
required, no-default variable whose only valid value in this repository is `STRIGA`; any other value makes roslaunch
look for a directory that does not exist.

Because there is one body, the device paths across its files form a single allocation, and reading them together
shows something no single file does:

| device file | parameter | port |
|---|---|---|
| `comms_params.yaml:14` | `ll_serial_port` | `/dev/ttyAMA1` |
| `comms_params.yaml:18` | `mower_xesc.serial_port` | `/dev/ttyAMA4` |
| `direct_gps_params.yaml:2` | `serial_port` | `/dev/ttyAMA0` |
| `split_gps_params.yaml:2` | `serial_port` | `/dev/ttyAMA2` |
| `radio_params.yaml:2` | `serial_port` | `/dev/ttyAMA0` |
| `hoverboard4x4.yaml:3` | `rear.hoverboard_driver.port` | **`/dev/ttyAMA2`** |
| `hoverboard4x4.yaml:18` | `front.hoverboard_driver.port` | `/dev/ttyAMA3` |

**`/dev/ttyAMA2` appears in two files that can be loaded in the same run.** With `OM_RADIO_MODE=split` the GPS node
takes `ttyAMA2` (`split_gps_params.yaml:2`), and with `OM_DRIVE_ESC_TYPE=hoverboard4x4` the rear hoverboard driver
takes the same port (`hoverboard4x4.yaml:3`). **That combination opens one UART twice.** It is not reachable on an
ODrive machine — `odrive4x4.yaml:2` uses `can0`, no serial port — so the conflict is specific to
`hoverboard4x4` + `split`. **Not verified by running**; it is read from the files, and the files do not know about
each other.

## `drive4x4.yaml` is not a config file, it is a template

It is the only parameter file in the tree that contains roslaunch substitutions:

```yaml
wheel_separation : $(env OM_WHEEL_SEPARATION_M)
wheel_radius : $(env OM_WHEEL_RADIUS_M)
```
([`drive4x4.yaml:22-23`](hardware_specific/STRIGA/drive4x4.yaml#L22), repeated for the front at
[` :81-82`](hardware_specific/STRIGA/drive4x4.yaml#L81))

Those only expand because the loading tags carry `subst_value="true"`
([`_hoverboard4x4.launch:2-3,5`](../launch/include/_hoverboard4x4.launch#L2)). **A copy of this file placed under
`PARAMS_PATH` and loaded without `subst_value` would hand `diff_drive_controller` the literal string
`$(env OM_WHEEL_SEPARATION_M)`.** Anyone wiring an `OM_EXT_DRIVE_PARAMS` override has to carry that flag.

The file is also two near-duplicates: `rear.velocity_controller` (`:8-58`) and `front.velocity_controller` (`:67-117`)
differ only in the joint names and `odom_frame_id` (`/rear_raw_odom` at `:34`, `/front_raw_odom` at `:93`). **A change
to a limit, a covariance or a timeout has to be made twice, and nothing enforces that it is.**

The same quantity is configured twice under two different names, in two namespaces, from the same two variables:
`wheel_separation`/`wheel_radius` here, and `wheel_separation_m`/`wheel_radius_m` for `mower_comms` at
[`_comms.launch.py`](../launch/include/_comms.launch.py). They agree because both read the same environment
variables — **not because anything checks that they agree.**

## The same parameter set twice, with different values

**Verified, with all three sites:** `max_gps_accuracy`.

- the node's default is **0.1**: `paramNh.param("max_gps_accuracy", max_gps_accuracy, 0.1)`
  ([`xbot_positioning.cpp:535`](../../lib/xbot_positioning/src/xbot_positioning.cpp#L535)), used at
  [`:374`](../../lib/xbot_positioning/src/xbot_positioning.cpp#L374) to drop GPS updates whose
  `position_accuracy` exceeds it;
- the product graph sets **0.2** ([`_localization.launch.py`](../launch/include/_localization.launch.py));
- playback also sets **0.2** ([`test_playback.launch.py`](../launch/test_playback.launch.py)).

**The code default is unreachable in every graph in this repository.** That is not a bug — it is the normal
behaviour of a launch-time parameter — but it means the value a reader sees when they open the source is not the
value the machine runs, and the only way to know which is which is to know which launch file started the node.

## The one velocity path: its message type is set in two files, and nothing here binds them

**A standing coupling, not a defect to fix here.** The graph's only drive path — `controller_server` →
`/nav_vel` → `twist_mux` → `/cmd_vel` → `mower_comms` → `/cmd_vel_safe` → the wheel controllers — carries
**plain `geometry_msgs/msg/Twist` end to end**. The ends of that chain are launch symbols, not guesses: the
`controller_server` node carries the remap `("cmd_vel", "/nav_vel")` in
`launch/ros2/include/_move_base.launch.py`, and the muxer node carries `("cmd_vel_out", "/cmd_vel")` in
`launch/ros2/open_mower.launch.py`. What crosses the chain is not a property of any code on it. It is the
product of two switches, one per file, in two files of this directory, on two released nodes whose defaults
run in opposite directions:

| switch | file | node selector | in this tree | the released default |
|---|---|---|---|---|
| `use_stamped` | [`twist_mux_topics.yaml`](twist_mux_topics.yaml) | `twist_mux.ros__parameters` | **set to `false`** | `true` — stamped |
| `enable_stamped_cmd_vel` | [`nav2_controller_server.yaml`](nav2_controller_server.yaml) | `controller_server.ros__parameters` | **not set** | `false` — plain |

**Change one of the two and not the other, and an input goes silent — with no error, and one input at a
time, which is harder to notice than a dead path.** The multiplexer subscribes each entry under `topics:` on
its own, so a type mismatch is **per input**, not global:

- **Move the muxer half** (its mode set to stamped, which is also what leaving it out does, producers plain)
  and *every* input mismatches at once: `ros2 topic info /nav_vel --verbose` prints **two** types and names
  which endpoint has
  which, `ros2 topic echo /cmd_vel` returns nothing while `ros2 node list` still names every node, and the
  node named `/mower_comms` keeps publishing its own `/cmd_vel_safe` output, zeroed, so a run that scores "the
  node is up and publishing" passes over a robot that cannot move. That direction, with transcripts:
  `team/epic/epic-1-ros2/reviews/task-muxer-unstamped.md` (raw logs in
  `team/epic/epic-1-ros2/artifacts/task-muxer-unstamped/`), reproduced independently in
  `team/epic/epic-1-ros2/reviews/task-293-muxer-mode-docs.md`.
- **Move the controller half** (`enable_stamped_cmd_vel` set, the muxer left `false`) and only that
  producer's input mismatches: `nav_vel` goes silent while the entries on `logic_vel`, `uss_vel` and
  `antislip_vel` keep crossing, so the machine still drives under the supervisor and the joystick while
  navigation cannot command it. Measured in `team/epic/epic-1-ros2/reviews/task-293-muxer-mode-docs.md`
  against this file's own bytes: with the mode `false` and a stamped publisher on `/nav_vel`, the
  priority-100 `logic` entry kept arriving on `/cmd_vel` and the navigation publisher's messages never did.

**So the disagreement reads as a half-working drive path, not a broken one** — and only `ros2 topic info
<topic> --verbose`, run on each entry's topic, says which entry has stopped being heard. Reading the node
list, or watching whether the robot moves, does not.

Four properties anyone changing either half has to carry:

- **The muxer's mode and its whole input table travel together, and both are scoped to the node name.** The
  file's outer key is `twist_mux:`, and the product start passes it to the node declared
  `name="twist_mux"` in `launch/ros2/open_mower.launch.py`. Started under any other node name against the
  same file, the node reads none of it — its own log prints no `Topic handler` line, and prints that
  `use_stamped` is not declared as a parameter and is defaulting to `true` (measured with the node renamed
  through the launch-level `__node` remap, in
  `team/epic/epic-1-ros2/reviews/task-293-muxer-mode-docs.md`). A node rename therefore drops the mode and
  every entry of the table at once, silently.
- **The entry keys are the citation; how many entries the file holds is the file's business.** Name them —
  `topics.navigation`, `topics.antislip`, `topics.uss`, `topics.logic` — because that is the form the node's
  own log prints, and because the set has moved before: one entry on this line of work duplicated another's
  name. A count of them ages exactly like the line numbers it replaces.
- **The file's own header comment is true only because of the mode line.** It advertises each input as
  "input topic of `geometry_msgs::Twist` type", while the released node's default is stamped — so that
  sentence describes a consequence of `use_stamped: false`, not a property of the release. The comment is
  deliberately left alone, because the file's committed bytes are byte-identical to the copy the
  feasibility measurement probed and that tie is held on purpose; the caveat lives here instead.
- **If the controller half is ever set to stamped, it has to travel in a parameter file.** `--params-file`
  carrying `controller_server: ros__parameters: enable_stamped_cmd_vel` is honoured, the
  `--ros-args --param enable_stamped_cmd_vel:=true` form is not (measured on both sides of the seam in
  `team/epic/epic-1-ros2/reviews/task-muxer-unstamped.md`). A parameter that silently never arrives is
  indistinguishable from a change that was made.

**Nothing in this repository checks that the two settings agree** — no gate, no launch-time assertion, no
test. `dep_crosscheck` cross-checks launch trees against manifests against pinned node lists; a message type
is not one of its axes. That is why this section is the binding: it is the only place either change can be
read from.

## Files no launch file loads

Checked by searching every `.launch`, `.cpp`, `.py` and `.yaml` in `src/` for each basename. Three are genuinely
unreferenced — and note that the two name-constructed cases above are *not* in this list, which is why the check had
to be done by hand rather than by grep:

| file | lines | what it is for |
|---|---|---|
| [`ekf.yaml`](ekf.yaml) | 89 | a `robot_localization` EKF config (`ekf_gps_orientation:` at `:1`). **No such node is launched or depended on anywhere in the tree.** |
| [`sim_ftc_local_planner.yaml`](sim_ftc_local_planner.yaml) | 22 | an FTC planner config for a simulation graph that does not reference it |
| [`gps.yaml`](gps.yaml) | 5 | an `nmea_navsat_driver` config (`frame_id: gps`, `config_on_startup: false`, `publish: all: true`). This repository uses `xbot_driver_gps`, not that driver. |
| [`gamepads/xbox360.yaml`](gamepads/xbox360.yaml) | **0** | an **empty file**. It is also unreachable: the `xbox360` branch of `_teleop.launch` (`:2`) uses inline parameters, and the file-loading line (`:26`) is inside the `unless xbox360` group (`:19`). |

`ekf.yaml` at 89 lines is the largest orphan in the package — larger than any of the STRIGA files except
`urdf.xml` and `drive4x4.yaml`.

## Why this table matters more than it looks

The dynamic-reconfigure census was **134 parameters** across seven `.cfg` files (FTCPlanner 35, MowerLogic 61,
RangeSensorLayer 14, Hoverboard 7, ProxemicLayer 6, MowerSimulation 8, ContactSensorLayer 3), counted with `\.add(`
excluding `add_group`; it is **128 across six** on this branch since `social_navigation_layers` (ProxemicLayer, 6)
was deleted on 2026-12-15 by owner ruling (task-137) — the fixture entry went with the package, and `census.py`
prints the current figures on every run. **That number is a floor**, and this directory is most of what sits below
it: everything here is a parameter with no `.cfg`, no generator, and no runtime interface.

**No `dynamic_reconfigure` spawner exists anywhere in the launch tree.** So every value on this page is applied
**once, at startup**, and nothing changes it while the machine runs. That makes these files the only durable record
of a running machine's configuration — and it makes a duplicate assignment, like `max_gps_accuracy`, a permanent
conflict rather than a transient one.

## What cannot be settled from this repository

- **what `PARAMS_PATH` resolves to**, and therefore whether an `OM_EXT_*` override exists at all — and per the
  either/or guards above, that decides whether the in-repo `STRIGA` files are read **at all**;
- **which `OM_BODY`, `OM_RADIO_MODE` and `OM_DRIVE_ESC_TYPE` a machine uses**, which together select three of the
  files in this directory;
- **the live values.** On a running machine:

```bash
rosparam list
rosparam get /xbot_positioning/max_gps_accuracy
rosparam get /rear/velocity_controller/wheel_separation
ls -l /dev/ttyAMA*          # which UARTs actually exist on this board
```

## A cross-node parameter read is a request to a node, not a lookup in a server

Everything above is about how values get **to** a node. The other direction — one node reading another
node's parameters at runtime — has two measured rules, and they bind every reader, which is why they
are written here rather than on the page of the package that found them. The ROS 1 habit breaks both:
the parameter server was global and answered by name; the ROS 2 parameter API is a service that each
node answers for its own declared set.

1. **A request naming even one name the target has not declared is answered with an empty list** — not
   a partial list, and not a `PARAMETER_NOT_SET` entry for the offender. `get_parameters` and
   `get_parameter_types` behave the same way, so this is the parameter-service handler, not one method.
   The consequence is what bites: one undeclared name silently voids every declared name in the same
   request, and the reader sees "no answer" instead of "one bad name". A cross-node reader must
   **intersect** its wanted names with the target's `list_parameters` result, or read one name at a
   time and treat an empty answer as "keep the default". On this branch `monitoring` builds
   `commsWanted` / `logicWanted` and sends `batchFor(wanted, declared)`, and `xbot_monitoring`'s
   `setParameter` path reads back the names `list_parameters` gave it. Its `getParameter` path requests
   four fixed names (`mower_power`, `sensor_behavior`, `perimeter_dry_run`, `dock_station_at_home`) and
   abandons the read on a count mismatch — safe only while all four are declared, which
   `mower_logic`'s tables in `include/mower_logic/MowerLogicConfig.h` currently satisfy. **A name the
   deployment supplies and the target does not declare is invisible unless someone logs it:**
   `ignore_charging_current` is handed to `/mower_logic` by `launch/ros2/open_mower.launch.py`, is not
   declared there, and closing it — declare it, stop supplying it, and warn once about
   wanted-minus-declared — is board **task-298**, open.
2. **A blocking parameter read in a node that already has an executor aborts that node.**
   `rclcpp::SyncParametersClient` finishes a request by adding the node it was constructed with to a
   temporary executor; if some other executor owns that node, `Executor::add_node` throws
   `std::runtime_error`, and from a callback the throw escapes the spin and the process dies on signal
   6 — while a `respawn` entry turns it into a node that appears in the node list, keeps its parameter
   services and publishes nothing. Use `rclcpp::AsyncParametersClient` and a cache the node's own
   executor fills; if a wait is unavoidable, take it before the node is handed to the executor.
   `monitoring` is the node this was measured on, and its fix is measured on an install space built in
   the dev image — **not** in a shipped image. `xbot_monitoring`'s client is already async.

The probes and the graph runs are in `team/epic/epic-1-ros2/artifacts/task-295/raw/`, and an
independent probe of the same rule is in
`team/epic/epic-1-ros2/reviews/task-295-monitoring-executor.md`. Citations here are symbols —
`spin_node_until_future_complete`, `Executor::add_node`, `list_parameters` — never line numbers.

## ROS 2

- **yaml-per-body has a direct equivalent** — ROS 2 parameter files are loaded the same way — so the *structure*
  ports. What does not port is `$(env)` interpolation inside the yaml, which is why `drive4x4.yaml` is a template
  rather than a config file.
- **A duplicate-assignment audit is exactly what declared defaults prevent.** ROS 2 lets a node declare a parameter
  with a default and a type; `max_gps_accuracy` with a declared default of 0.1 overridden to 0.2 at launch is then a
  visible, single-statement fact instead of a value that only exists in the source of a node nobody reads.
- The orphan files should be deleted during a port rather than migrated. `ekf.yaml` describes a node this project
  does not run; carrying it forward makes the next audit harder.
