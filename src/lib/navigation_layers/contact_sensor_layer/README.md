# contact_sensor_layer — the bumper as a costmap layer

**Tier: contract.** This package defines `contact_sensor_layer/Contact`, and that message is the **shared
vocabulary between `mower_comms`, `mower_simulation` and the navigation stack**. It is also a costmap layer
plugin — on this branch a **`nav2_costmap_2d`** one, ported by task-193; the ROS 1 form was a `costmap_2d`
plugin, and the move between them was a rewrite rather than a translation. This page replaces a two-line
`# TODO` stub.

## What "contact" means here

One message per bumper, per costmap update cycle:

```
contact_sensor_layer/Contact:  std_msgs/Header header   # frame_id = the bumper's own TF frame
                               bool is_active
```
([`msg/Contact.msg`](msg/Contact.msg)).

There is no range, no force, no geometry in the message. **The bumper's physical location and facing come
entirely from the TF frame named in `header.frame_id`**, and the point used is that frame's origin
(`PointStamped` with a zero point, transformed to the costmap's global frame at
[`src/contact_sensor_layer.cpp:161-180`](src/contact_sensor_layer.cpp#L161)).

Who publishes it, as this repo ships it: `mower_comms` publishes one message per contact index on
**`mower/bumper`** ([`mower_comms.cpp:1226,378-389`](../../../mower_comms/src/mower_comms.cpp#L1226)), with
`frame_id = "contact_<i>"` for `i = 0 … CONTACT_COUNT-1` and `CONTACT_COUNT = 4`
([`ll_datatypes.h:62`](../../../mower_comms/src/ll_datatypes.h#L62)); `is_active` is bit *i* of the low-level
board's `contacts` field, and only contacts whose mode is `MONITOR` are published at all
([`mower_comms.cpp:379-387`](../../../mower_comms/src/mower_comms.cpp#L379)). The simulator publishes the same
type ([`mower_comms_sim.cpp:402,189`](../../../mower_simulation/src/mower_comms_sim.cpp#L402)).

**The frame names do not line up.** The STRIGA URDF defines exactly two contact links,
**`contact_1` and `contact_2`**
([`urdf.xml:247-255`](../../../open_mower/params/hardware_specific/STRIGA/urdf.xml#L247), both at
`x=0.32, y=∓0.2, z=0.04`, `rpy 0 0 0`), while the publisher emits `contact_0 … contact_3`. A hit on index 0 or
3 has no TF frame, and the layer drops it with a throttled error
([`contact_sensor_layer.cpp:166-176`](src/contact_sensor_layer.cpp#L166)). **Not verified on hardware:**
whether any contact at index 0 or 3 is actually configured `MONITOR` — that is set at runtime through the
`CONTACT_MODE` config write ([`mower_comms.cpp:1124-1126`](../../../mower_comms/src/mower_comms.cpp#L1124)),
so it is a low-level-board state, not a file in this repo.

**This page holds the authoritative statement of that mismatch.** The
[`mower_comms` module page](../../../mower_comms/README.md) publishes the topic and links here rather than
restating it, so the two copies cannot drift apart.

## The plugin ABI — this is the migration surface

The class derives from **`nav2_costmap_2d::CostmapLayer`**
([`include/contact_sensor_layer/contact_sensor_layer.h`](include/contact_sensor_layer/contact_sensor_layer.h),
`class ContactSensorLayer : public nav2_costmap_2d::CostmapLayer`)
and is exported against **`nav2_costmap_2d::Layer`** — the export macro
(`PLUGINLIB_EXPORT_CLASS(contact_sensor_layer::ContactSensorLayer, nav2_costmap_2d::Layer)` at
[`src/contact_sensor_layer.cpp`](src/contact_sensor_layer.cpp)) and the manifest
([`costmap_plugins.xml`](costmap_plugins.xml), whose header comment names the trap: a plugin XML naming
the **ROS 1** `costmap_2d::Layer` base is invisible to nav2's loader, and that is exactly the failure the
bring-up measured on the sibling layer — *"the class contact_sensor_layer::ContactSensorLayer with base class
type nav2_costmap_2d::Layer does not exist"*). The ROS 1 form of both — `costmap_2d::CostmapLayer` at
`contact_sensor_layer.h:60`, `base_class_type="costmap_2d::Layer"` at `costmap_plugins.xml:2`, and the
`<export><costmap_2d plugin="${prefix}/costmap_plugins.xml"/></export>` registration that used to sit in
`package.xml` — is what this branch replaced. Under ament the registration is not hand-written in the manifest
at all: `pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)` in `CMakeLists.txt`
writes the `nav2_costmap_2d` export into the installed `package.xml`.

`CostmapLayer` still means the layer owns a **private grid** (`costmap_`) of the same dimensions as the master,
and the merge is still two-phase:

| hook | when the costmap calls it | what this layer does |
|---|---|---|
| `onInitialize()` | once, at costmap construction | declares every parameter it reads, subscribes, snapshots `global_frame_` ([`:31-100`](src/contact_sensor_layer.cpp#L31)). **It no longer starts a `dynamic_reconfigure` server** — there is none to start; see [The parameter surface](#the-parameter-surface--split-in-two-and-the-cfg-is-the-smaller-half) |
| `updateBounds(...)` | once per costmap update, **before** any `updateCosts` | drains the message buffer and writes discs into **its own grid**; widens the shared min/max window ([`:245-282`](src/contact_sensor_layer.cpp#L245)) |
| `updateCosts(master, …)` | once per update, **after** all `updateBounds`, in plugin-list order | merges its grid into the master ([`:284-330`](src/contact_sensor_layer.cpp#L284)) |
| `reset()` / `activate()` / `deactivate()` | on `/move_base/reset_layers` and enable/disable | **all three clear the pending message buffer** ([`:332-349`](src/contact_sensor_layer.cpp#L332)) |

What the layer assumes about the costmap it is handed — and therefore what a Nav2 rewrite must reproduce:

- `layered_costmap_->isRolling()` and `updateOrigin(...)` are used to keep the private grid aligned with a
  rolling window ([`:251-253`](src/contact_sensor_layer.cpp#L251)).
- `worldToMap` / `mapToWorld` / `touch` / `setCost` / `getCost` / `size_x_` / `size_y_` are inherited from the
  base class — the layer never touches the master grid except through the `updateCosts` argument.
- `current_` is the layer's vote on whether the whole costmap is current. Setting it false (no readings within
  the timeout) makes the **entire costmap** report not-current, which is what makes the planners refuse to use
  it ([`:269-281`](src/contact_sensor_layer.cpp#L269)).
- `default_value_ = costmap_2d::FREE_SPACE` ([`:38`](src/contact_sensor_layer.cpp#L38)) — cells this layer has
  never written read as free, not unknown.

**The merge is one-way: this layer can only raise costs.**
`if (old_cost == NO_INFORMATION || old_cost < current) master_array[it] = current;`
([`:313-315`](src/contact_sensor_layer.cpp#L313)). A bumper hit can never be cleared by this layer; it ages
out only when the costmap's own window scrolls past it. (The sibling
[`range_sensor_layer`](../range_sensor_layer/README.md) has an `allow_clearing` switch for exactly this
problem; this one does not.)

## The parameter surface — split in two, and the `.cfg` is the smaller half

**On the ROS 1 line** the `dynamic_reconfigure` server was created on the node handle `"~/" + name_`
([`:33,91-94`](src/contact_sensor_layer.cpp#L33)), so with the shipped plugin name `contact_layer` inside
`local_costmap` of the `move_base_flex` node, the namespace was
`/move_base_flex/local_costmap/contact_layer/`.

**On this branch there is no server and no namespace.** `dynamic_reconfigure` has no Jazzy release at all
(plan §4b), and `onInitialize()` declares each name instead: `declarePlain(node, name, default, description)`
is this layer's local helper for `nav2_util::declare_parameter_if_not_declared(node, getFullName(name), …)`,
and `getFullName()` is nav2's `<layer>.<name>`. So the shipped names are **`contact_layer.topics`**,
**`contact_layer.obstacle_radius`**, … on the node that owns the costmap — which for the shipped ROS 2 product
graph is the `/local_costmap/local_costmap` node, and the file that sets them is
[`params/nav2_local_costmap.yaml`](../../../open_mower/params/nav2_local_costmap.yaml): a `plugins` selector
list naming `contact_layer`, then `contact_layer.plugin` giving the class, then the four values under it.
**The values are read once, at `onInitialize()`**: a runtime parameter write lands on the next configure, not
on a live server. The one name that is *not* under the layer is `transform_tolerance` — see below.

**Three parameters in [`cfg/ContactSensorLayer.cfg`](cfg/ContactSensorLayer.cfg):**

| parameter | `.cfg` default | shipped value | effect |
|---|---|---|---|
| `enabled` | `True` | not set | on `false`, `updateCosts` returns early and the layer stops contributing ([`:286-288`](src/contact_sensor_layer.cpp#L286)) |
| `obstacle_radius` | `0.5` | **`0.25`** | radius of the marked disc, m ([`:195-211`](src/contact_sensor_layer.cpp#L195)) |
| `obstacle_forward_offset` | `0.2` | **`0.1`** | moves the disc centre forward **in the bumper's own frame** — `in.point.x = offset` transformed from the message frame ([`:182-184`](src/contact_sensor_layer.cpp#L182)). So "forward" is the +x axis of the `contact_*` link, not the robot's heading. |

**Two more on this branch that are *not* in the `.cfg`** — `topics` and the costmap-level
`transform_tolerance`. A third, `debug_publisher`, was read by the port and **removed by task-226**: nav2's
host publishes each layer's grid unconditionally, so the knob had nothing left to switch (see the row below). On the ROS 1 line there were **four**, and all four were read once at `onInitialize` with
`nh.param`, so they could not be changed at runtime and did not appear in `rqt_reconfigure`. On this branch they
are *declared*, which is what puts them in `rqt_reconfigure` at all (plan §4b: the Jazzy `rqt_reconfigure` is a
plain ROS 2 parameter GUI, and it survives for free precisely because the parameters are declared). The two
that left the surface are named where each one sat: **`ns`** is gone, and **`transform_tolerance_`** became
**`transform_tolerance`** without the underscore and without the layer prefix.

**This count is measured, not asserted.** `python3 team/epic/epic-1-ros2/tools/config_census/plain_reads.py <worktree> --expect` —
run from the workspace root; the instrument left this repository on 2026-12-21 (owner ruling, board
task-150) and its own page is `team/epic/epic-1-ros2/tools/config_census/README.md`.
prints these names with their line numbers, adds the 3 in the `.cfg`, and asserts
**17 (.cfg) + 6 (non-.cfg) = 23** across this layer and `range_sensor_layer` — **17 + 10 = 27** on the ROS 1
line. The tool pinned the ROS 1 spelling `nh.param("x", …)`; task-193 deleted that spelling, so the pattern grew
the ROS 2 one (`declareParameter` / `declareBounded` / `declarePlain`, plus a literal-name `get_parameter`)
rather than certify a zero. It prints `so: 23 per-layer SLOTS, but 20 distinct NAMES across the two packages` —
**20**, not 23, because `topics` and `transform_tolerance` are read by both layers and the `.cfg` sets overlap
too (`enabled` is declared by both). On the ROS 1 line the same two lines read 27 slots /
22 names; the two that left are the two `ns` reads. **The number to copy is the one the tool prints, not the one
a review or a README quotes** — this page has been wrong about it before.
**The check for the migration state of this layer's `.cfg` is `python3 team/epic/epic-1-ros2/tools/config_census/census.py <worktree> --expect`** —
it asserts that a file pinned `migrated` really has no `generate_dynamic_reconfigure_options()` block and that a
file pinned `live-dr` really has one, and exits 1 naming the file and the state. Since task-167
`plain_reads.py --expect` runs that same assertion, so either command goes red on a port that deleted the block
without flipping the state in `fixture.py`; before it, `plain_reads.py --expect` printed the state and passed.
**This layer's `.cfg` was already pinned `migrated` before this branch** — `fixture.py` records it as M2.3's
removal of the codegen block (`d8ffe36`), when the package went interfaces-only. task-193 did **not** flip this
package's pin; the pin it flipped is the sibling `RangeSensorLayer.cfg`, `LIVE_DR` → `MIGRATED`, in
`773ce71 tools/config_census: the layer port moves the parameter mechanism, not the surface`. Reading the two
packages as one story is how a report ends up naming a commit that no longer exists and claiming a pin change
this branch never made — both of which happened on the way to this page.

**One staleness this page does not fix:** every `src/contact_sensor_layer.cpp:NNN` and
`contact_sensor_layer.h:NNN` citation on it was taken against the **ROS 1** source (351 and 200 lines). The port
is a different file of a different length (390 and 249), so those line numbers now point elsewhere. They are
kept rather than renumbered because the ROS 1 positions are what the surrounding analysis argues about; a
reader wanting the ported code should read it by symbol name, not by line. Citations into `params/`, `launch/`,
`mower_comms/` and `mower_simulation/` are **not** affected by this branch and must not be "fixed" — spot-checked
at the tip: `mower_comms/package.xml:20` is still the `contact_sensor_layer` build_depend,
`costmap_common_params.yaml:26,28,29` are still the `topics` / commented `no_readings_timeout` / `debug_publisher`
lines, `local_costmap_params.yaml:25` is still the live `contact_layer` plugin entry and
`global_costmap_params.yaml:14` is still commented out.

The table keeps all four rows, because it is the record of what the **ROS 1** layer read; the two that left the
surface are marked in place rather than deleted, so the ROS 1 record stays readable.

| parameter | default | shipped | notes |
|---|---|---|---|
| `topics` | hard-coded list containing `/bumper`, built on the ROS 1 line from an **inline XML string** ([`:45-48`](src/contact_sensor_layer.cpp#L45)) | `["/mower/bumper"]` ([`costmap_common_params.yaml:26`](../../../open_mower/params/costmap_common_params.yaml#L26), and unchanged in `nav2_local_costmap.yaml:71`) | a list of strings. On the ROS 1 line each was subscribed with queue 100 ([`:85`](src/contact_sensor_layer.cpp#L85)); on this branch each is subscribed with **`rclcpp::SensorDataQoS()`** (the subscription loop in `onInitialize()`) — Keep Last 5, **best effort**, volatile (`rmw_qos_profile_sensor_data`), so a dropped bumper message is now possible where it was not. That is a behaviour change the port introduced, not one it inherited |
| `ns` | empty | not set | **gone on this branch.** On the ROS 1 line it was a prefix prepended to every topic name ([`:50,78-81`](src/contact_sensor_layer.cpp#L50)). ROS 2 composes and remaps names at the node, and no config in this tree ever set it — so it was dropped, not renamed |
| `debug_publisher` | `false` | **removed on this branch (task-226)** | On the ROS 1 line this made the layer publish its **own** grid on `<layer>/costmap` ([`:97-99,327-329`](src/contact_sensor_layer.cpp#L97)). The port first rebuilt it as a hand-built `nav_msgs::msg::OccupancyGrid`; task-226 **deleted it**, because nav2's host publishes every layer's grid unconditionally (`Costmap2DROS::layer_publishers_`, `costmap_2d_ros.hpp:359`): the bring-up graph carries `/local_costmap/contact_layer` with its `_raw`/`_updates` siblings **with the shipped value `false`**, so the host's publisher is gated by nothing we control, and the same host also answers a raw-cost service per layer — measured for the uss costmap as `/get_uss_layer`; the contact layer's equivalent was never queried, so no service name is claimed for it here. The layer-owned copy was a second way to be wrong and was wrong — its `static_cast<int8_t>` wraps costs 128–252 negative, read as unknown by every consumer. Deleted, not repaired; the full note is in `range_sensor_layer` |
| `transform_tolerance_` | `0.3` | not set | **renamed on this branch, and the trap with it.** On the ROS 1 line the name had a trailing underscore under the layer namespace ([`:54`](src/contact_sensor_layer.cpp#L54)) and `transform_tolerance` (no underscore) was silently ignored. On this branch the layer reads the **costmap-level `transform_tolerance`** — the same name nav2's own layers read, declared by `Costmap2DROS` — with a fallback declaration only for a host that does not declare it (`onInitialize()`). Nothing in this tree set the old underscored name, so the rename costs no shipped value |

`no_readings_timeout_` is **hard-coded to 1.0 s**. On the ROS 1 line that happened in `reconfigureCB`
([`:115`](src/contact_sensor_layer.cpp#L115)); on this branch there is no reconfigure callback, so it is set in
`onInitialize()`, still hard-coded and **still not a parameter** — the comment says so explicitly: turning it into one would be a decision this port does not make.
The commented-out `no_readings_timeout: 1.0` line in
[`costmap_common_params.yaml:28`](../../../open_mower/params/costmap_common_params.yaml#L28)
would still do nothing if it were uncommented, and that is true of the ROS 2 file too.

**Nothing in this repository spawns or changes these at runtime** — there is no `dynamic_reconfigure` spawner
anywhere in the launch tree, and on this branch there is no server to spawn one against. Values arrive only
through the yaml loaded at startup. And per the repository convention, a launch file here is not authoritative
for a deployed machine: `PARAMS_PATH` plus `OM_EXT_*` variables let a deployment load parameter files from
outside the repo (`_comms.launch`, `_gps.launch`, `_localization.launch`, `_hoverboard4x4.launch`, …). **For the
costmap parameters specifically there is no such seam** — `_move_base.launch:14-21` loads the costmap yamls
unconditionally from `$(find open_mower)/params/`, and the only external hook in that file is `OM_EXT_URDF`
([`_move_base.launch.py`](../../../open_mower/launch/include/_move_base.launch.py)). To settle what a given robot
is running: on the **ROS 1** graph read `/move_base_flex/local_costmap/contact_layer/*` on the live parameter
server; on the **ROS 2** graph the same knobs are `contact_layer.*` on the `/local_costmap/local_costmap` node,
and `ros2 param get /local_costmap/local_costmap contact_layer.obstacle_radius` is the read that answers.

## Where the layer actually runs — and where it does not

| costmap | plugin list | contact layer |
|---|---|---|
| `local_costmap` — **ROS 1** | [`local_costmap_params.yaml:25`](../../../open_mower/params/local_costmap_params.yaml#L25) | **active** |
| `global_costmap` — **ROS 1** | [`global_costmap_params.yaml:14`](../../../open_mower/params/global_costmap_params.yaml#L14) | **commented out** |
| `local_costmap` — **ROS 2 product graph** | [`nav2_local_costmap.yaml:50`](../../../open_mower/params/nav2_local_costmap.yaml#L50) (`plugins: ["static_layer", "contact_layer"]`) + `contact_layer.plugin` at `:65` | **active — and loadable for the first time on this branch.** The file has named the class since the task-181 bring-up, but until the plugin was built that name resolved to nothing, and a nav2 costmap that names a layer it cannot load kills activation rather than degrading (plan §11.4). The task's own run reports `Using plugin "contact_layer"` → `Initialized plugin "contact_layer"`, 0 `[ERROR]` lines |
| `global_costmap` — **ROS 2 product graph** | [`nav2_global_costmap.yaml:39`](../../../open_mower/params/nav2_global_costmap.yaml#L39) (`plugins: ["static_layer"]`) | **out, as on ROS 1** — the file says so in its own header |

The ROS 2 rows are stated with their limit: they are the **shipped product files**, and the layer loads in the
bring-up graph the task ran. The full product graph still does not come up on this branch — the rest of it is
unported (`mower_map` is `ros1-not-built` in `tools/PACKAGE_STATE.txt`), so nothing here claims a mowing run.

`costmap_common_params.yaml` is loaded into **both** namespaces
([`_move_base.launch.py`](../../../open_mower/launch/include/_move_base.launch.py)), so the
`contact_layer:` block sits in the global costmap's parameters too — but costmap_2d instantiates a layer only
if it appears in that costmap's `plugins` list, so **those parameters are read by nothing in the global
costmap**. A bumper hit therefore marks the local costmap only, and reaches the global plan indirectly, through
the planner's reaction, not through the global costmap.

> **Publisher side.** The same topic is catalogued in the
> [`mower_comms` module page](../../../mower_comms/README.md) — the `mower/bumper` row at
> [`:79`](../../../mower_comms/README.md#L79) — which records the same local-costmap-only wiring and points
> here for the frame-name mismatch. (That row previously said "both navigation costmaps"; it was corrected in a
> separate docs-only commit, so the two pages now agree.)

## What you lose if the layer is dropped

- **The obstacle record of a collision.** Without it, a bumper hit leaves no trace in any costmap: the planner
  keeps driving into whatever was touched. The disc is `obstacle_radius` (0.25 m) around a point 0.1 m in
  front of the bumper link — small, and one-way, so it is a hint rather than a guarantee.
- **The `Contact.msg` type itself.** `mower_comms` has a `build_depend` on this package
  ([`mower_comms/package.xml:20`](../../../mower_comms/package.xml#L20)) and includes the header
  ([`mower_comms.cpp:32`](../../../mower_comms/src/mower_comms.cpp#L32)); the simulator does too. Deleting the
  package deletes the message the bumper publisher publishes, so the type has to be relocated first.
- **Not** the emergency behaviour: the latched bumper emergency is set in `mower_comms` independently of the
  costmap ([`mower_comms.cpp:425`](../../../mower_comms/src/mower_comms.cpp#L425)). Dropping the layer stops
  the map being marked; it does not stop the mower reacting to the bumper.

## Details worth knowing before touching it

- **The "sensor model" is a flat disc.** `sensor_model(r, phi, theta)` returns `1.0` when `phi <= r` and `0.0`
  otherwise ([`:102-109`](src/contact_sensor_layer.cpp#L102)); the `theta` argument is computed, normalized and
  then **never used** ([`:226-231`](src/contact_sensor_layer.cpp#L226)). There is no falloff and no cone.
- Cells outside the disc are re-written with their own current value
  (`getCost(x, y)` → `setCost`) — a no-op write that still counts as an update
  ([`:234-235`](src/contact_sensor_layer.cpp#L234)).
- `is_active == false` still counts as a reading: it bumps `buffered_readings_` and refreshes
  `last_reading_time_` ([`:151-156`](src/contact_sensor_layer.cpp#L151)). So a silent, healthy bumper keeps the
  layer "current"; only a missing publisher trips the 1 s warning.
- The message buffer is unbounded and drained once per costmap update
  ([`:124-147`](src/contact_sensor_layer.cpp#L124)); `updateCosts` then resets `buffered_readings_` to 0
  ([`:320`](src/contact_sensor_layer.cpp#L320)).
- `robot_yaw = 0 + robot_yaw;` with the comment *"Avoid error if variable not in use"*
  ([`:250`](src/contact_sensor_layer.cpp#L250)) — the layer ignores the robot's heading entirely, which is why
  the bumper frame's orientation carries the meaning instead.
- **The destructor used to be a hazard; on this branch it is nothing.** On the ROS 1 line it deleted
  `publisher_` and `dsrv_` — `publisher_` guarded against null, `dsrv_` not
  ([`:23-29`](src/contact_sensor_layer.cpp#L23)) — and the plugin is not reliably destroyed on a normal
  shutdown path that skips it. **Neither member exists now**: there is no server handle to delete and the
  publisher is an `rclcpp` smart pointer, so the destructor is
  `~ContactSensorLayer() = default`. The unguarded-`dsrv_` leak is gone
  because the thing it leaked is gone, not because it was fixed.
- **Header doc typo — fixed by this branch.** On the ROS 1 line the class comment read *"Takes contatac signal
  populates in costmap"* ([`contact_sensor_layer.h:58`](include/contact_sensor_layer/contact_sensor_layer.h#L58)).
  It is recorded here so the ROS 1 citation is not read as a live defect: the ported header's `@brief` reads
  *"Takes a contact signal (bumper) and populates the costmap with it"*.

## Provenance, dependencies, and the test tool

- **Ours.** `0.0.1 (2025-05-20` — note the unclosed parenthesis — in
  [`CHANGELOG.rst`](CHANGELOG.rst); author *Andrey Strizhkin*, copyright *Andrey Styrizhkin 2025* in the
  source ([`src/contact_sensor_layer.cpp:1`](src/contact_sensor_layer.cpp#L1)) and *Andrey Strizhkin* in the
  header ([`contact_sensor_layer.h:4`](include/contact_sensor_layer/contact_sensor_layer.h#L4)) — three
  spellings of one name. The `<maintainer>` / `<author>` pair in
  [`package.xml`](package.xml) lists maintainer **"Andrey Strizhkin" with the `astrizhkin@biarum.com` email**
  and author *Andrey Strizhkin*. The maintainer field's **name text** had been inherited from the sibling
  [`range_sensor_layer`](../range_sensor_layer/README.md), whose own manifest still names *David V. Lu!!*,
  while this package's email attribute was ours at the manifest's first appearance in this repository (the
  navigation_layers flatten) — a mixed row, not a whole copy. **That field was corrected on 2026-12-21** by
  the owner's ruling on the attribution decision table (task-148, `f42a221`, merged at `5b2a3c9`); the
  `<author>` line was deliberately left alone. The wording this page carried before — "never corrected" —
  is precisely what that ruling made false.
  (This page used to cite that pair by line; this branch rewrote the manifest and moved it, so the citation is
  now by element.)
- License **BSD** (`<license>` in [`package.xml`](package.xml)); there is **no `LICENSE` file in this package**.
  **Corrected while verifying this page, not a consequence of the port:** the sentence here used to add
  *"unlike the sibling [`range_sensor_layer`](../range_sensor_layer/README.md), which has one"* — it does not.
  `git ls-tree` at the tip, at the integration base, and across the whole of `src/lib/navigation_layers/` finds
  **no `LICENSE` or `COPYING` file anywhere**, and no commit in this fork's history ever deleted one. Both layer
  packages declare BSD and neither ships the file; the sibling page carried the mirror-image of this claim and
  is corrected in the same commit.
- **Dependencies on this branch** — the `<depend>` / `<buildtool_depend>` / `<exec_depend>` set in
  [`package.xml`](package.xml), read rather than recalled: buildtools `ament_cmake` and
  `rosidl_default_generators`; then `angles`, `geometry_msgs`, **`nav2_costmap_2d`**, **`nav2_util`**,
  `nav_msgs`, `pluginlib`, `rclcpp`, **`rclcpp_lifecycle`**, `std_msgs`, `tf2`, `tf2_geometry_msgs`, `tf2_ros`;
  exec `rclpy` (the test script) and `rosidl_default_runtime`; and
  `<member_of_group>rosidl_interface_packages</member_of_group>`, because the interface and the plugin now
  build from one manifest. `nav_msgs` was there for the hand-built debug grid, which task-226 deleted along with its `#include` — the dependency is still declared, and whether it can be dropped is an unmeasured question, not a claim; `rclcpp_lifecycle` because the
  parameters are declared on a lifecycle node. **Dropped, with the reason written in the manifest comment
  rather than left to look like an oversight:** `catkin`, `message_generation` (rosidl replaces it), `roscpp`,
  `rospy`, `sensor_msgs`, `roslint`, and `dynamic_reconfigure` — the last for a different reason, no Jazzy
  release at all (plan §4b). **The ROS 1 manifest read:** `costmap_2d`, `dynamic_reconfigure`, `pluginlib`,
  `angles`, `geometry_msgs`, `roscpp`, `rospy`, `sensor_msgs`, `tf2_geometry_msgs`, plus `message_generation`
  (build) and `roslint` (test); `sensor_msgs` and `rospy` were declared but unused by the plugin, and `rospy`
  was needed only by the test script.
- `scripts/send_message.py` is a manual test tool: it publishes `is_active = true` every 5 s on `/bumper` with
  `frame_id = 'contact_1'` (the `main()` body of
  [`scripts/send_message.py`](scripts/send_message.py)) — the only place in the tree that shows the intended
  message shape outside `mower_comms`. **This branch rewrote it for rclpy**, so the ROS 1 `rospy` citation no
  longer locates it; the topic, the frame and the 5 s cadence are unchanged. It is installed as a program by
  `install(PROGRAMS scripts/send_message.py …)` in `CMakeLists.txt`.
- **Built on this branch as a shared library named `contact_sensor_layer_plugins`** — deliberately *not* the
  package name, because `rosidl_generate_interfaces(${PROJECT_NAME})` already owns a target called
  `contact_sensor_layer` and CMake refuses to install that UTILITY target; the library name is what
  `costmap_plugins.xml` has to name, and the same trap is documented for `ftc_nav2_plugins`. It links the
  generated C++ typesupport target, which is what orders the library after the interface generator on Jazzy.
  **`roslint_cpp()` under `CATKIN_ENABLE_TESTING` is gone** — the build is `ament_cmake`, there is no test
  target in this package, and the only compile hardening is `-Wall -Wextra`.
- **ROS 2: the move is done on this branch, and it was a rewrite, not a translation.** The reason it had not
  happened is the ABI above: `costmap_2d` is unreleased, and a plugin XML naming the ROS 1 base is invisible to
  nav2's loader — so the package built its **interfaces only** while the plugin targets were not declared, and
  a nav2 costmap file that *names* a layer the tree has not built does not degrade, it kills activation
  (plan §11.4). task-193 declared the targets, on nav2 1.3.14's `nav2_costmap_2d::CostmapLayer`, with
  `PLUGINLIB_EXPORT_CLASS` and `pluginlib_export_plugin_description_file(nav2_costmap_2d …)` — **no shim and no
  preprocessor conditional** (TEAM.md §7.1.1: a dual-compat conditional on this branch is a merge blocker, so
  de-dualising is part of the port, not a follow-up). Nav2's lifecycle really is different
  (`configure`/`activate`, `updateBounds`/`updateCosts` taking a `Costmap2D` reference, a different
  `current`/`enabled` model, and `isClearable()` pure virtual — this layer answers `false`, which matches what
  it does rather than promising something safe). `dynamic_reconfigure` has no Jazzy release, so the **three**
  `.cfg` parameters are declared with their `.cfg` defaults and **no bounds** — the `.cfg` declared none, and
  adding bounds is a decision this port did not make — and the four `nh.param` values became declared node
  parameters, **three** of them after `ns` was dropped and `transform_tolerance_` became the costmap-level
  `transform_tolerance`. The split between the two halves was kept as the split, not merged.
  `tools/PACKAGE_STATE.txt` now classifies the package **`ament_cmake` / `ros2-code`**; it was
  `interfaces-only (3 unbuilt source files)` before, and the tree has no `interfaces-only` package left.
