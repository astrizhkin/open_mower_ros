# contact_sensor_layer — the bumper as a costmap layer

**Tier: contract.** This package defines `contact_sensor_layer/Contact`, and that message is the **shared
vocabulary between `mower_comms`, `mower_simulation` and the navigation stack**. It is also a `costmap_2d`
plugin, which in ROS 2 becomes a Nav2 costmap-plugin rewrite rather than a translation. This page replaces a
two-line `# TODO` stub.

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

The class derives from **`costmap_2d::CostmapLayer`**
([`include/contact_sensor_layer/contact_sensor_layer.h:60`](include/contact_sensor_layer/contact_sensor_layer.h#L60))
and is exported as `costmap_2d::Layer`
([`costmap_plugins.xml:2`](costmap_plugins.xml#L2),
[`package.xml:31`](package.xml#L31),
[`PLUGINLIB_EXPORT_CLASS` at `:14`](src/contact_sensor_layer.cpp#L14)). `CostmapLayer` means the layer owns a
**private grid** (`costmap_`) of the same dimensions as the master, and the merge is two-phase:

| hook | when the costmap calls it | what this layer does |
|---|---|---|
| `onInitialize()` | once, at costmap construction | subscribes, starts the `dynamic_reconfigure` server, snapshots `global_frame_` ([`:31-100`](src/contact_sensor_layer.cpp#L31)) |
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

The `dynamic_reconfigure` server is created on the node handle `"~/" + name_`
([`:33,91-94`](src/contact_sensor_layer.cpp#L33)), so with the shipped plugin name `contact_layer` inside
`local_costmap` of the `move_base_flex` node, the namespace is
`/move_base_flex/local_costmap/contact_layer/`.

**Three parameters in [`cfg/ContactSensorLayer.cfg`](cfg/ContactSensorLayer.cfg):**

| parameter | `.cfg` default | shipped value | effect |
|---|---|---|---|
| `enabled` | `True` | not set | on `false`, `updateCosts` returns early and the layer stops contributing ([`:286-288`](src/contact_sensor_layer.cpp#L286)) |
| `obstacle_radius` | `0.5` | **`0.25`** | radius of the marked disc, m ([`:195-211`](src/contact_sensor_layer.cpp#L195)) |
| `obstacle_forward_offset` | `0.2` | **`0.1`** | moves the disc centre forward **in the bumper's own frame** — `in.point.x = offset` transformed from the message frame ([`:182-184`](src/contact_sensor_layer.cpp#L182)). So "forward" is the +x axis of the `contact_*` link, not the robot's heading. |

**Four more that are *not* in the `.cfg`** and are read once at `onInitialize` with `nh.param` — they cannot be
changed at runtime, and they do not appear in `rqt_reconfigure`:

**This count is measured, not asserted.** `python3 ../../../../tools/config_census/plain_reads.py --expect` prints
these four with their line numbers, adds the 3 in the `.cfg`, and asserts **17 + 10 = 27** across this layer and
`range_sensor_layer`. All four — `ns`, `topics`, `debug_publisher`, `transform_tolerance_` — are read by both
layers, which is why 27 is a count of per-layer slots and 22 is the count of distinct names.
**The check for the migration state of this layer's `.cfg` is `python3 ../../../../tools/config_census/census.py --expect`** —
it asserts that a file pinned `migrated` really has no `generate_dynamic_reconfigure_options()` block and that a
file pinned `live-dr` really has one, and exits 1 naming the file and the state. Since task-167
`plain_reads.py --expect` runs that same assertion, so either command goes red on a port that deleted the block
without flipping the state in `fixture.py`; before it, `plain_reads.py --expect` printed the state and passed.

| parameter | default | shipped | notes |
|---|---|---|---|
| `topics` | hard-coded list containing `/bumper`, built from an **inline XML string** ([`:45-48`](src/contact_sensor_layer.cpp#L45)) | `["/mower/bumper"]` ([`costmap_common_params.yaml:26`](../../../open_mower/params/costmap_common_params.yaml#L26)) | a list of strings; each is subscribed with queue 100 ([`:85`](src/contact_sensor_layer.cpp#L85)) |
| `ns` | empty | not set | prefix prepended to every topic name ([`:50,78-81`](src/contact_sensor_layer.cpp#L50)) |
| `debug_publisher` | `false` | `false` ([`:29`](../../../open_mower/params/costmap_common_params.yaml#L29)) | when true, publishes the layer's **own** grid as a `Costmap2DPublisher` under the layer namespace ([`:97-99,327-329`](src/contact_sensor_layer.cpp#L97)) |
| `transform_tolerance_` | `0.3` | not set | **the parameter name has a trailing underscore** ([`:54`](src/contact_sensor_layer.cpp#L54)) — `transform_tolerance` (no underscore) is silently ignored |

`no_readings_timeout_` is **hard-coded to 1.0 s** in `reconfigureCB`
([`:115`](src/contact_sensor_layer.cpp#L115)); it is not a parameter in this package, and the commented-out
`no_readings_timeout: 1.0` line in [`costmap_common_params.yaml:28`](../../../open_mower/params/costmap_common_params.yaml#L28)
would do nothing even if uncommented.

**Nothing in this repository spawns or changes these at runtime** — there is no `dynamic_reconfigure` spawner
anywhere in the launch tree. Values arrive only through the yaml loaded at startup. And per the repository
convention, a launch file here is not authoritative for a deployed machine: `PARAMS_PATH` plus `OM_EXT_*`
variables let a deployment load parameter files from outside the repo (`_comms.launch`, `_gps.launch`,
`_localization.launch`, `_hoverboard4x4.launch`, …). **For the costmap parameters specifically there is no
such seam** — `_move_base.launch:14-21` loads the costmap yamls unconditionally from
`$(find open_mower)/params/`, and the only external hook in that file is `OM_EXT_URDF`
([`_move_base.launch:4`](../../../open_mower/launch/include/_move_base.launch#L4)). To settle what a given
robot is running, read `/move_base_flex/local_costmap/contact_layer/*` on the live parameter server.

## Where the layer actually runs — and where it does not

| costmap | plugin list | contact layer |
|---|---|---|
| `local_costmap` | [`local_costmap_params.yaml:25`](../../../open_mower/params/local_costmap_params.yaml#L25) | **active** |
| `global_costmap` | [`global_costmap_params.yaml:14`](../../../open_mower/params/global_costmap_params.yaml#L14) | **commented out** |

`costmap_common_params.yaml` is loaded into **both** namespaces
([`_move_base.launch:14-15`](../../../open_mower/launch/include/_move_base.launch#L14)), so the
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
- The destructor deletes `publisher_` and `dsrv_` but the plugin is never destroyed on a normal shutdown path
  that skips it; `publisher_` is guarded against null, `dsrv_` is not
  ([`:23-29`](src/contact_sensor_layer.cpp#L23)).
- Header doc typo, still there: *"Takes contatac signal populates in costmap"*
  ([`contact_sensor_layer.h:58`](include/contact_sensor_layer/contact_sensor_layer.h#L58)).

## Provenance, dependencies, and the test tool

- **Ours.** `0.0.1 (2025-05-20` — note the unclosed parenthesis — in
  [`CHANGELOG.rst`](CHANGELOG.rst); author *Andrey Strizhkin*, copyright *Andrey Styrizhkin 2025* in the
  source ([`src/contact_sensor_layer.cpp:1`](src/contact_sensor_layer.cpp#L1)) and *Andrey Strizhkin* in the
  header ([`contact_sensor_layer.h:4`](include/contact_sensor_layer/contact_sensor_layer.h#L4)) — three
  spellings of one name. `package.xml:8-9` lists maintainer **"David V. Lu!!" with an `astrizhkin@biarum.com`
  email** and author *Andrey Strizhkin*: the maintainer field was inherited from the sibling package and never
  corrected.
- License **BSD** ([`package.xml:11`](package.xml#L11)); there is **no `LICENSE` file in this package** —
  unlike the sibling [`range_sensor_layer`](../range_sensor_layer/README.md), which has one.
- Dependencies ([`package.xml:19-28`](package.xml#L19)): `costmap_2d`, `dynamic_reconfigure`, `pluginlib`,
  `angles`, `geometry_msgs`, `roscpp`, `rospy`, `sensor_msgs`, `tf2_geometry_msgs`, plus
  `message_generation` (build) and `roslint` (test). **`sensor_msgs` and `rospy` are declared but not used**
  by the plugin; `rospy` is needed only by
  [`scripts/send_message.py`](scripts/send_message.py), which is installed as a program
  ([`CMakeLists.txt:71-72`](CMakeLists.txt#L71)).
- `scripts/send_message.py` is a manual test tool: it publishes `is_active = true` every 5 s on `/bumper` with
  `frame_id = 'contact_1'` ([`scripts/send_message.py:7-14`](scripts/send_message.py#L7)) — the only place in
  the tree that shows the intended message shape outside `mower_comms`.
- Built as a shared library with the plugin manifest installed
  ([`CMakeLists.txt:48-66`](CMakeLists.txt#L48)); `roslint_cpp()` runs under `CATKIN_ENABLE_TESTING`
  ([`:52-56`](CMakeLists.txt#L52)).
- ROS 2: `costmap_2d` is **unreleased**; Nav2's `nav2_costmap_2d::Layer` has a different lifecycle
  (`configure`/`activate`, `updateBounds`/`updateCosts` with a `Costmap2D` reference and a different
  `current`/`enabled` model), and `dynamic_reconfigure` has no ROS 2 equivalent — so the three `.cfg`
  parameters become a Nav2 parameter file, and the four `nh.param` values become plain node parameters.
