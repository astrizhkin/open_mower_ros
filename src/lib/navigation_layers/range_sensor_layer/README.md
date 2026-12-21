# range_sensor_layer — ultrasonic occupancy, and the costmap that only the slowdown node reads

**Tier: contract.** This is the upstream `range_sensor_layer` plugin, forked and materially modified: three
parameters added, the probability prior changed, the decay bookkeeping re-keyed, and the merge direction made
configurable. It is a `costmap_2d` plugin, so in ROS 2 it becomes a Nav2 costmap-plugin rewrite rather than a
translation. The page keeps the upstream note on the decay option
([Stale and current upstream content](#stale-and-current-upstream-content)).

## Where it runs — and where it deliberately does not

| costmap | plugin list | this layer |
|---|---|---|
| `local_costmap` | [`local_costmap_params.yaml:24`](../../../open_mower/params/local_costmap_params.yaml#L24) | **commented out**, with the reason written down: *"the ultrasonic range_sensor_layer is NOT a plugin here on purpose — US occupancy runs in the standalone uss_costmap node … so it never reaches the planner's local costmap"* ([`:20-23`](../../../open_mower/params/local_costmap_params.yaml#L20)) |
| `global_costmap` | [`global_costmap_params.yaml:13`](../../../open_mower/params/global_costmap_params.yaml#L13) | **commented out** |
| `uss_costmap` (standalone) | **ROS 1:** [`uss_costmap_params.yaml:38`](../../../open_mower/params/uss_costmap_params.yaml#L38) · **ROS 2 product:** [`nav2_uss_costmap.yaml`](../../../open_mower/params/nav2_uss_costmap.yaml) (`plugins: ["uss_layer"]` + `uss_layer.plugin`) | **the only live instance** — in one file or the other, depending on which graph starts |

The standalone node in the **ROS 1** graph is a plain `costmap_2d::costmap_2d_node` launched separately
([`_move_base.launch.py`](../../../open_mower/launch/include/_move_base.launch.py)), with the yaml loaded
under `ns="costmap"`. In the **ROS 2 product** graph the same node is nav2's own `nav2_costmap_2d` executable
named `uss_costmap`, started by `launch/ros2/include/_move_base.launch.py` with a **single-level**
`uss_costmap: ros__parameters:` block — no `ns="costmap"`, because there the costmap *is* the node rather than
a sub-node of it. That shortens its topics by one level: `/uss_costmap/costmap` and `/uss_costmap/footprint`
instead of `/uss_costmap/costmap/costmap` and `/uss_costmap/costmap/footprint` — a topic-contract change
recorded in that file's own header, to be settled when `uss_slowdown_costmap` (unported) is. The ROS 2 file
names the layer `uss_layer.plugin: "range_sensor_layer::RangeSensorLayer"` — **the `::` form, and it is
right**: this package's `costmap_plugins.xml` declares the class with **no `name=` attribute**, so the
qualified class name is the only lookup name (the slash form works for FTC only because `ftc_plugins.xml`
writes one — plan §12.6). The **ROS 1** file's own header comment states the intent that both files keep:
*"It is intentionally NOT part of move_base's local/global costmaps, so the (noisy) US occupancy never
influences the navigation stack"*
([`uss_costmap_params.yaml:5-6`](../../../open_mower/params/uss_costmap_params.yaml#L5)).

The commented-out `uss_layer:` block in
[`costmap_common_params.yaml:15-23`](../../../open_mower/params/costmap_common_params.yaml#L15) — including
`topics: ["/mower/uss"]` — is therefore **inert**: no costmap instantiates a layer by that name.

## So what does the ultrasonic stack actually do to the mower?

This is the question nobody had written down, and the answer is that **the layer does not slow the mower at
all**. One chain, not two competing ones:

```
mower_comms ──/mower/uss (sensor_msgs/Range)──> uss_costmap node ──> range_sensor_layer
                                                          │ publishes /uss_costmap/costmap/costmap
                                                          │           /uss_costmap/costmap/footprint
                                                          ▼
                                       uss_slowdown_costmap ──/uss_vel──> twist_mux (priority 70)
```

- The slowdown node subscribes to the **grid** and the **footprint** the costmap publishes, plus
  `measured_vel`, `nav_vel` and `/mower_logic/current_state`
  ([`uss_slowdown_costmap.cpp:426-430`](../../../mower_comms/src/uss_slowdown_costmap.cpp#L426)), with
  `grid_topic` defaulting to `/uss_costmap/costmap/costmap`
  ([`:408`](../../../mower_comms/src/uss_slowdown_costmap.cpp#L408)).
- Its shipped tuning is `ttc_threshold: 0.8`, `stop_distance: 0.15`, `min_speed: 0.05`
  ([`_comms.launch.py`](../../../open_mower/launch/include/_comms.launch.py)); the code defaults differ
  (`ttc_threshold` 1.0, `stop_distance` 0.30, [`:384-388`](../../../mower_comms/src/uss_slowdown_costmap.cpp#L384)).
- **Therefore every tuning change to this layer changes the hard-stop behaviour**, even though the layer never
  reaches a planner. Grid resolution, the trust profiles and the merge direction are slowdown inputs.
- The older raw-range node `uss_slowdown` is **commented out**
  ([`_comms.launch.py`](../../../open_mower/launch/include/_comms.launch.py)), and the
  `uss_slowdown_use_costmap` switch its comment advertises **does not exist**. The authoritative statement of
  that defect is in the [`mower_comms` module page](../../../mower_comms/README.md) at
  [`:277-284`](../../../mower_comms/README.md#L277) — no `<arg>` is declared anywhere, the
  `$(arg name, default=true)` form is not a valid roslaunch substitution, and uncommenting the node as-is fails
  at launch time rather than falling back. Both nodes publish `/uss_vel` at twist_mux priority 70, so if the
  comment were ever taken literally and both were started, they would fight at the same priority.

As this repo ships it — a launch file here is not authoritative for a deployed machine; `PARAMS_PATH` plus
`OM_EXT_COMMS_PARAMS` can change what `mower_comms` loads
([`_comms.launch.py`](../../../open_mower/launch/include/_comms.launch.py)). To settle what a given robot
does, list the running nodes and check whether `uss_slowdown` or `uss_slowdown_costmap` is among them.

## The input contract

`sensor_msgs/Range`, one topic per sensor or several on one topic — the layer subscribes to every name in the
`topics` list with the same callback ([`src/range_sensor_layer.cpp:90-120`](src/range_sensor_layer.cpp#L90)).
Shipped: `topics: ["/mower/uss"]` ([`uss_costmap_params.yaml:40`](../../../open_mower/params/uss_costmap_params.yaml#L40)).
`mower_comms` publishes it with `header.frame_id` naming the sensor link — the STRIGA URDF defines
`uss_0 … uss_4`
([`urdf.xml`](../../../open_mower/params/hardware_specific/STRIGA/urdf.xml)).

Three fields of the message are load-bearing, and the layer reads all of them:

- **`field_of_view`** sets the cone half-angle: `max_angle_ = field_of_view / 2`
  ([`:314`](src/range_sensor_layer.cpp#L314)). It is taken per message, so a mixed fleet of sensors with
  different FOVs is fine — but `max_angle_` is a **member**, so the last message processed in a cycle decides
  the cone for the whole cycle.
- **`min_range` / `max_range`** select the handler: `min == max` is treated as a fixed-distance ranger and only
  ±Inf are valid ([`:262-293`](src/range_sensor_layer.cpp#L262)); otherwise out-of-range readings are
  **silently dropped** ([`:297-301`](src/range_sensor_layer.cpp#L297)).
- **`header.frame_id`** must be transformable to the costmap's global frame at the message stamp, within
  `transform_tolerance_`; otherwise the reading is dropped with a throttled error
  ([`:320-331`](src/range_sensor_layer.cpp#L320)).

## The plugin ABI — the migration surface

Derives from **`nav2_costmap_2d::CostmapLayer`**
([`include/range_sensor_layer/range_sensor_layer.h`](include/range_sensor_layer/range_sensor_layer.h),
`class RangeSensorLayer : public nav2_costmap_2d::CostmapLayer`),
exported against **`nav2_costmap_2d::Layer`** — `PLUGINLIB_EXPORT_CLASS(range_sensor_layer::RangeSensorLayer,
nav2_costmap_2d::Layer)` in [`src/range_sensor_layer.cpp`](src/range_sensor_layer.cpp) and
`base_class_type="nav2_costmap_2d::Layer"` in
[`costmap_plugins.xml`](costmap_plugins.xml). **The base name is the trap this task existed to clear:**
the ROS 1 form was `costmap_2d::CostmapLayer` at `range_sensor_layer.h:64`, exported as
`costmap_2d::Layer` at `costmap_plugins.xml:2` with a `<export><costmap_2d …></export>` registration in
`package.xml`, and a plugin XML naming that ROS 1 base is **invisible to nav2's loader** — the manifest's own
comment quotes the failure this produced: *"the class range_sensor_layer::RangeSensorLayer with base class type
nav2_costmap_2d::Layer does not exist"*. Under ament there is no hand-written `<export>` plugin line to read:
`pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)` in `CMakeLists.txt` writes the
`nav2_costmap_2d` export into the installed manifest.

Same two-phase contract as the sibling
[`contact_sensor_layer`](../contact_sensor_layer/README.md): `onInitialize` → per-update `updateBounds`
(drains the message buffer into the layer's **own** grid, widens the shared window) → `updateCosts` (merges
into the master, in plugin-list order). `default_value_ = to_cost(0.5)`
([`:39`](src/range_sensor_layer.cpp#L39)) — the neutral probability, not free space.

**The merge direction is the fork's most important change**, and it is a plain parameter, not a `.cfg` one.
The ROS 1 read:

```cpp
nh.param("allow_clearing", allow_clearing_, false);   // :59
```

On this branch the same knob is declared and read once, like every other name on this page:

```cpp
declarePlain(node, "allow_clearing", false, "…");   // onInitialize()
node->get_parameter(name_ + "." + "allow_clearing", allow_clearing_);
```

The comment at [`:582-594`](src/range_sensor_layer.cpp#L582) states both behaviours:

- **`false` (default, legacy): one-way.** Only `NO_INFORMATION` cells are filled and costs are raised; a strong
  clear signal cannot lower a master cell. Safe in a multi-layer costmap, because the static layer rewrites
  the master region every cycle.
- **`true`: authoritative.** A strong occupied signal raises the cell to `LETHAL_OBSTACLE` and a strong clear
  signal lowers it to `FREE_SPACE`. **Required when this layer is the sole layer of its costmap** — as it is in
  `uss_costmap`, where nothing else ever rewrites the master grid, so a raise-only merge would keep every
  marked cell lethal forever and decay could never clear the published map.
  The shipped config sets `allow_clearing: true` and says why
  ([`uss_costmap_params.yaml:69-74`](../../../open_mower/params/uss_costmap_params.yaml#L69)).
- Cells in the band `[clear_threshold, mark_threshold]` are left untouched either way
  ([`:612`](src/range_sensor_layer.cpp#L612)).

`current_` works the same as in the sibling: `no_readings_timeout` exceeded with no buffered readings sets the
layer not-current, which makes the whole costmap report not-current
([`:557-569`](src/range_sensor_layer.cpp#L557)). Shipped `no_readings_timeout: 1.0`
([`uss_costmap_params.yaml:42`](../../../open_mower/params/uss_costmap_params.yaml#L42)).

## The parameter surface — 14 in the `.cfg`, 6 outside it on the ROS 1 record, 4 on the ROS 2 port

Server namespace: `"~/" + name_` ([`:34`](src/range_sensor_layer.cpp#L34)) → for the shipped **ROS 1**
instance, `/uss_costmap/costmap/uss_layer/`. In the **ROS 2** product file the same names appear as
`uss_layer.<name>` keys under the `uss_costmap:` selector — the *mechanism* is what the layer port moves
(plan §4b), not the set of names. **Nothing in this repository spawns or changes these at runtime** — there
is no `dynamic_reconfigure` spawner in the launch tree; values arrive only from the yaml at startup.

**What the mechanism became (task-193, `task/193-costmap-layer-port`).** There is no server and no namespace:
`RangeSensorLayer::onInitialize()` calls `declareBounded()` / `declarePlain()`, which declare each name as
`<layer>.<name>` on the node that owns the costmap (`nav2_util::declare_parameter_if_not_declared` +
`getFullName()`), and then read it once with `node->get_parameter(name_ + "." + name, var)`. The tuned `.cfg`
values travel as **declared defaults**, so the sweep tuning survives the loss of `dynamic_reconfigure`; a
runtime parameter write lands on the next configure, not on a live server. Two names left the surface: **`ns`**
(a ROS 1 topic-namespace prefix hack — ROS 2 composes and remaps at the node, and no config in this tree set
it) and **`transform_tolerance_`**, which became the costmap-level **`transform_tolerance`** that nav2's own
layers read. That is why the count below is 5 on this branch and 6 in the ROS 1 record.

**Fourteen in [`cfg/RangeSensorLayer.cfg`](cfg/RangeSensorLayer.cfg)** (`.cfg` default → shipped where
different, from [`uss_costmap_params.yaml:39-74`](../../../open_mower/params/uss_costmap_params.yaml#L39)):

| parameter | default | shipped | effect |
|---|---|---|---|
| `enabled` | `True` | — | `updateCosts` returns early when false ([`:574-576`](src/range_sensor_layer.cpp#L574)) |
| `phi` | `1.2` | — | the near/far crossover distance of the `delta()` trust ramp ([`:150-153`](src/range_sensor_layer.cpp#L150)). The `.cfg` description calls it *"Phi value (sensor 50% trust zone), m"* — the unit is right, but the same name is used for a **distance** in the sensor model and for an **angle** in `gamma()`; see [Naming and small defects](#naming-and-small-defects). |
| `gamma_exp` | `2.0` | **`1.5`** | exponent of the **marking** angular profile: `1 - (|theta|/max_angle)^exp` ([`:134-148,176`](src/range_sensor_layer.cpp#L134)) |
| `gamma_exp_clear` | `2.5` | **`3.0`** | exponent of the **clearing** profile, used for free space ahead of the reading ([`:177`](src/range_sensor_layer.cpp#L177)) — **see the contradiction below** |
| `delta_slope` | `2.0` | — | sharpness of the near/far transition around `phi` (`tanh`); *"stock=2"* ([`:12,152`](cfg/RangeSensorLayer.cfg#L12)) |
| `inflate_cone` | `1` | — | fraction of the sensor triangle to update; `< 1.0` enables the barycentric test ([`:419-429`](src/range_sensor_layer.cpp#L419)) |
| `no_readings_timeout` | `0.0` | **`1.0`** | seconds before the layer declares itself not-current |
| `clear_threshold` | `0.2` | **`0.60`** | probability below which a cell is treated as free in the merge ([`:580,607`](src/range_sensor_layer.cpp#L580)) |
| `mark_threshold` | `0.8` | **`0.90`** | probability above which a cell is treated as occupied |
| `min_obstacle_thickness` | `0.1` | **`0.2`** | floor on the obstacle band thickness; also floored at the map resolution in code ([`:219`](src/range_sensor_layer.cpp#L219)) |
| `obstacle_center_offset` | `0.0` | **`0.35`** | shifts the band centre by a fraction of its thickness: `-0.5` toward the sensor, `+0.5` away ([`:185-188`](src/range_sensor_layer.cpp#L185)) |
| `clear_on_max_reading` | `False` | `false` | a max-range (or `+Inf`) reading clears the cone ([`:283-307`](src/range_sensor_layer.cpp#L283)) |
| `use_decay` | `False` | **`false`** | enables `marked_point_history_` bookkeeping and `removeOutdatedReadings()` ([`:441-470,506-523`](src/range_sensor_layer.cpp#L441)) |
| `pixel_decay` | `10.0` | **`2.0`** | seconds a marked cell survives once it stops being marked |

**Six that are not in the `.cfg`** on the ROS 1 record — read once at `onInitialize`, invisible to
`rqt_reconfigure`. **Five on this branch**: the table keeps all six because it is the record of what the ROS 1
layer read, and the two that left are named above (`ns`, and `transform_tolerance_` → `transform_tolerance`).

**This count is measured, not asserted.** `python3 team/epic/epic-1-ros2/tools/config_census/plain_reads.py <worktree> --expect` —
run from the workspace root; the instrument left this repository on 2026-12-21 (owner ruling, board
task-150) and its own page is `team/epic/epic-1-ros2/tools/config_census/README.md`.
prints these with their line numbers, adds the 14 in the `.cfg`, and asserts **17 + 6 = 23** across this layer
and `contact_sensor_layer` — **17 + 10 = 27** on the ROS 1 line. It also prints the read forms its pattern would
miss, and exits 1 if any count moves. The tool pinned the ROS 1 spelling `nh.param("x", …)`; task-193 deleted
that spelling, so the pattern grew the ROS 2 one (`declareParameter` / `declareBounded` / `declarePlain`, and a
literal-name `get_parameter`) rather than certify zero. Note that 23 counts **per-layer slots**: `topics` and
`transform_tolerance` are read by both layers and `enabled` is in both `.cfg` files, so the number of *distinct
names* across the two packages is **20**, not 23 (22 of 27 on the ROS 1 line: the two that left at task-193
were the two `ns` reads, and the one that left at task-226 is `debug_publisher`, whose knob the host now makes
unconditional). **The number to copy is the one the tool prints, not this sentence.**
**The check for the migration state of this layer's `.cfg` is `python3 team/epic/epic-1-ros2/tools/config_census/census.py <worktree> --expect`** —
it asserts that a file pinned `live-dr` really is named by a `generate_dynamic_reconfigure_options()` block and
that a file pinned `migrated` really is not, and exits 1 naming the file and the state. **This file is pinned
`migrated` as of task-193**: the CMakeLists no longer calls the codegen block (no Jazzy release), and the live
declarations are the `declareBounded()` / `declarePlain()` calls named above. Since task-167
`plain_reads.py --expect` runs that same assertion, so either command goes red on a port that deleted this layer's
codegen block without flipping the state in `fixture.py`; before it, `plain_reads.py --expect` printed the state and
exited 0.

**One staleness this page does not fix:** every `src/range_sensor_layer.cpp:NNN` citation on it was taken
against the **ROS 1** source (649 lines). The port is a different file of a different length, so those line
numbers now point elsewhere. They are kept rather than renumbered because the ROS 1 positions are what the
surrounding analysis argues about; a reader wanting the ported code should read it by symbol name, not by line.

| parameter | default | shipped |
|---|---|---|
| `topics` | hard-coded list containing `/sonar`, built from an **inline XML string** ([`:46-49`](src/range_sensor_layer.cpp#L46)) | `["/mower/uss"]` |
| `ns` | empty | — |
| `input_sensor_type` | `"ALL"` (`VARIABLE` \| `FIXED` \| `ALL`; an unrecognised value logs an error and leaves the callback unset) ([`:54-74,103-114`](src/range_sensor_layer.cpp#L54)) | `ALL` |
| `debug_publisher` | `false` | **removed on this branch (task-226)** | The ROS 1 layer published **its own grid** on `<layer>/costmap` when this was true ([`:128-130,624-626`](src/range_sensor_layer.cpp#L128)). The port first rebuilt that as a hand-built `nav_msgs::msg::OccupancyGrid`, and task-226 **deleted it**: nav2's host publishes every layer's grid by itself — `Costmap2DROS::layer_publishers_` (`costmap_2d_ros.hpp:359`) — and does so **without any parameter gating**, which is measured, not assumed: `/local_costmap/contact_layer` is on the bring-up graph although that layer's shipped `debug_publisher` is `false`. For this layer the host gives `/uss_layer` (the grid, scaled 0–254 → 0–100), `/uss_layer_raw`, `/uss_layer_updates`, `/uss_layer_raw_updates`, and the raw-cost service `/get_uss_layer`. Nothing in this tree subscribed to the ROS 1 name `<layer>/costmap`, so what consumers lose is the name. The duplicate was also wrong: it passed the raw cost through `static_cast<int8_t>`, which wraps costs 128–252 negative and every consumer reads those cells as unknown — so it was deleted rather than repaired. See `contact_sensor_layer` for the same removal |
| `allow_clearing` | `false` | **`true`** |
| `transform_tolerance_` | `0.3` | not set — **on the ROS 1 line the name had a trailing underscore** ([`:60`](src/range_sensor_layer.cpp#L60)) and `transform_tolerance` was silently ignored. **On this branch the layer reads the costmap-level `transform_tolerance`**, the name nav2's own layers read and `Costmap2DROS` declares, with a fallback declaration only for a host that does not |

## The shipped tuning contradicts its own tuning note

[`uss_costmap_params.yaml:49-60`](../../../open_mower/params/uss_costmap_params.yaml#L49) records a sweep on
real US geometry and concludes, verbatim:

> *"So: stock mark profile, clear 2.5 (slightly flatter than stock, fewer near-miss frames, wall distance
> preserved)."* — and, for 3.0: *"clear 3.0 -> catastrophic (footprint ringed by phantoms, 100% hard-stop
> frames)"*

The values the same file then sets are
[`gamma_exp: 1.5`](../../../open_mower/params/uss_costmap_params.yaml#L61) (not the stock 2.0 the note
recommends) and
[`gamma_exp_clear: 3.0`](../../../open_mower/params/uss_costmap_params.yaml#L62) — **the value the note says is
catastrophic**. The note also describes fill+decay as the operating mode
([`:63-66`](../../../open_mower/params/uss_costmap_params.yaml#L63)) while `use_decay: false`
([`:67`](../../../open_mower/params/uss_costmap_params.yaml#L67)) disables it.

This is not a comment on dead code — but say **which graph** it is live for. The **ROS 1** include
([`_move_base.launch.py`](../../../open_mower/launch/include/_move_base.launch.py)) and the dev bench
`launch/ros2/uss_slowdown_sim.launch.py` (whose `params_file` default still points at this file) load it; the
**ROS 2 product** graph loads `params/nav2_uss_costmap.yaml`. **That file no longer transcribes the
contradiction** (task-193, board `task-193`, plan §12.6's ruling that the in-tree layer is the one ported): it
carries `gamma_exp: 2.0` and `gamma_exp_clear: 2.5` — the note's own numbers, which are also the `.cfg`'s tuned
defaults — and `use_decay: false` with the comment corrected to say the knob is available, not enabled. The
reason is written at those lines. **This ROS 1 file keeps its 1.5 / 3.0 as the record of what the ROS 1 line
shipped**, so the note below still applies to it, and to `uss_slowdown_sim.launch.py` if that bench is run. In
either graph, the grid this layer publishes is what
`uss_slowdown_costmap` brakes on. **Whether the robot is actually behaving badly is not
verifiable from this repository** — the sweep numbers come from bags, and the phantom-wall symptom depends on
sensor geometry. What is verifiable is that the file argues against the values it sets, so nobody should read
that block as documentation of the current state.

## The model, in the terms the code uses

For a cell at polar coordinates `(phi, theta)` from the sensor origin, relative to the boresight
([`sensor_model:168-206`](src/range_sensor_layer.cpp#L168)):

- `delta(phi)` is a `tanh` ramp centred on `phi_v_` with slope `delta_slope_` — near cells trusted, far cells
  not ([`:150-153`](src/range_sensor_layer.cpp#L150)).
- `gamma(theta, exp)` is the angular trust, zero beyond `max_angle_`
  ([`:134-148`](src/range_sensor_layer.cpp#L134)). Two profiles: `lbda_mark` with `gamma_exp`, `lbda_clear`
  with `gamma_exp_clear`.
- The obstacle band has thickness `max(2·resolution·r, min_obstacle_thickness)` centred at
  `r + obstacle_center_offset · thickness` ([`:179-188`](src/range_sensor_layer.cpp#L179)).
- Four radial regions: free space ahead, a quadratic ramp, the band (marking), and beyond the band the neutral
  `0.5` ([`:190-205`](src/range_sensor_layer.cpp#L190)).
- The cell is then updated as an occupancy probability against its **existing cost as a prior**
  ([`update_cell:472-525`](src/range_sensor_layer.cpp#L472)).
- The update box is the sensor **triangle**, sized from the far edge of the band, not from the raw reading:
  `cone_depth = 1.2 · (d + (obstacle_center_offset + 0.5) · full_t)`
  ([`:370-381`](src/range_sensor_layer.cpp#L370)). The comment explains why the upstream `1.2·d` was wrong —
  `1.2·d·cos(max_angle) = 1.04·d` along the boresight, so with the thickness floor or a positive offset the
  outer part of the band fell outside the box and was never updated.
- Inside the box, cells are filtered by a barycentric test against the triangle, with the comment
  *"this is not mathematically sound at all, but it works!"* ([`:425-428`](src/range_sensor_layer.cpp#L425)).

### Two fork fixes worth knowing, because both were field incidents

1. **`fabs` inside `gamma()`** ([`:139-146`](src/range_sensor_layer.cpp#L139)). `theta` is signed;
   `pow(negative, non-integer)` is NaN, which propagates to a negative "clear" sensor value, which the
   `to_cost` unsigned-char cast wraps to ~250 — so a *clear* operation wrote a **lethal** cell. The comment
   names the incident: *"the 2026-09-07 clear-gamma-3.0 phantom wall"*. Any port of this model must keep the
   `fabs` or clamp the exponent to an integer.
2. **`NO_INFORMATION` is not a probability** ([`:486-493`](src/range_sensor_layer.cpp#L486)). `to_prob(255)`
   exceeds 1, which made a clear *raise* the occupancy and a mark stick at 1 — *"the creeping phantom wall"*.
   Unknown cells are now treated as the neutral 0.5, and the prior is floored at 0.1. This matters in
   `uss_costmap` because that costmap sets `track_unknown_space: true`
   ([`uss_costmap_params.yaml:36`](../../../open_mower/params/uss_costmap_params.yaml#L36)), so unknown cells
   are the common case, not the exception.

### Decay, and why the keys are world-lattice indices

With `use_decay: true`, a cell whose computed cost exceeds `to_cost(mark_threshold)` is recorded in
`marked_point_history_` ([`:506-513`](src/range_sensor_layer.cpp#L506)); `removeOutdatedReadings()` then
resets expired entries to `FREE_SPACE` directly
([`:445-470`](src/range_sensor_layer.cpp#L445)). The map is keyed by the cell's **fixed world-lattice index**
(`worldCellKey`, [`include/range_sensor_layer/range_sensor_layer.h:224-228`](include/range_sensor_layer/range_sensor_layer.h#L224)),
not by cell index — because in a rolling costmap the origin moves with the robot and renumbers every cell, so
cell-index keys would point at the wrong world cells after a move and decay could never clear what it marked
([header comment `:233-237`](include/range_sensor_layer/range_sensor_layer.h#L233)). Entries for cells that
have scrolled out of the window are dropped ([`:459-465`](src/range_sensor_layer.cpp#L459)).
**Shipped `use_decay: false`**, so none of this runs today.

## Naming and small defects

- **`phi` means two different things.** In the `.cfg` and `delta(phi_v_)` it is a **distance** (the near/far
  crossover, metres). In `sensor_model(r, phi, theta)` the local `phi` is a **distance from the sensor**, and
  `theta` is the angle. The `.cfg` description for `phi` says *"Phi value (sensor 50% trust zone), m"*
  ([`cfg/RangeSensorLayer.cfg:9`](cfg/RangeSensorLayer.cfg#L9)) — correct unit, misleading name.
- `min_obstacle_thickness` description has a typo: *"thicnkness"*
  ([`:17`](cfg/RangeSensorLayer.cfg#L17)).
- `reconfigureCB` silently raises `min_obstacle_thickness` to at least the map resolution
  ([`:219`](src/range_sensor_layer.cpp#L219)) — with `resolution: 0.03`
  ([`uss_costmap_params.yaml:26`](../../../open_mower/params/uss_costmap_params.yaml#L26)) the shipped 0.2 is
  unaffected, but a smaller value would be.
- `compare_range()` is defined and its use is commented out
  ([`:239-242,253-256`](src/range_sensor_layer.cpp#L239)) — sorting the buffer by range was tried and left in.
- A divide-by-zero guard that only logs: `ROS_ERROR("[range_sensor_layer] Divide by zero???")` and then divides
  anyway ([`:496-499`](src/range_sensor_layer.cpp#L496)).
- `activate()` and `deactivate()` both **clear the pending message buffer**
  ([`:639-647`](src/range_sensor_layer.cpp#L639)), so `reset()` drops readings that had not been processed yet.
- `scripts/send_message.py` publishes on `/sonar` with `max_range = 100` and **`frame_id = 'base_link'`** (the
  `main()` body of [`scripts/send_message.py`](scripts/send_message.py)) — a frame that **does** exist, because
  **this branch changed it.** The ROS 1 original spelled it `'/base_laser_link'`, a frame that is not in the
  STRIGA URDF, so running it as-is produced only transform errors; the port moved it to `base_link` and left the
  topic, the 5 s cadence and the message contents alone. Two things a reader of the old text would now get
  wrong: the frame, and the fact that the script is **rclpy**, not `rospy`. It also carries a live warning about
  `radiation_type` — Jazzy's `sensor_msgs/msg/Range` names the constant **`ULTRASOUND`**, and the ROS 1 spelling
  `ULTRASONIC` is an `AttributeError` at runtime rather than a compile error, which is exactly how the port
  inherited it.
- `updateBounds` ignores the robot heading with `robot_yaw = 0 + robot_yaw;` and the comment *"Avoid error if
  variable not in use"* ([`:538`](src/range_sensor_layer.cpp#L538)).

## Stale and current upstream content

The README this page replaces was five lines documenting the decay option
(`use_decay`, `pixel_decay`). That content is accurate and is carried above under
[Decay](#decay-and-why-the-keys-are-world-lattice-indices).

## Provenance, dependencies, ROS 2

- **Upstream**: `range_sensor_layer` from **DLu/navigation_layers** — the changelog's issue links
  ([`CHANGELOG.rst:6`](CHANGELOG.rst#L6), 0.4.0 dated 2018-08-31), maintainer *David V. Lu!!* and author
  *David!!* ([`package.xml:8-9`](package.xml#L8)), copyright *"David V. Lu!!"* at
  [`src/range_sensor_layer.cpp:1`](src/range_sensor_layer.cpp#L1). **Our changes are not marked in the source
  and there is no fork commit record in this checkout** — the dated comments (`2026-09-05/06/07`) are the only
  markers. Diffing against upstream is not possible from this tree.
- License **BSD** (`<license>` in [`package.xml`](package.xml)). **Correction made while verifying this page,
  not a consequence of the port:** the sentence this page used to carry — that this package *does* ship a
  `LICENSE` file, unlike the sibling — is **false**. `git ls-tree` at the tip, at the integration base, and
  across the whole of `src/lib/navigation_layers/` finds **no `LICENSE` or `COPYING` file anywhere**, and no
  commit in this fork's history ever deleted one. Both layer packages declare BSD and neither ships the file.
  The sibling page carried the mirror-image of the same wrong claim and is corrected in the same commit.
- **Dependencies on this branch** — the `<depend>` / `<buildtool_depend>` / `<exec_depend>` set in
  [`package.xml`](package.xml), read rather than recalled: buildtool `ament_cmake`; then `angles`,
  `geometry_msgs`, **`nav2_costmap_2d`**, **`nav2_util`**, `nav_msgs`, `pluginlib`, `rclcpp`,
  **`rclcpp_lifecycle`**, `sensor_msgs`, `tf2`, `tf2_geometry_msgs`, `tf2_ros`; exec `rclpy` for the test
  script. Unlike the sibling, this package has **no rosidl half** — it consumes `sensor_msgs/msg/Range` and
  publishes `nav_msgs`, it defines no interface of its own. **Dropped, with the reason in the manifest comment:**
  `catkin`, `roscpp`, `rospy`, `roslint` (test), and `dynamic_reconfigure` — the last because it has no Jazzy
  release at all (plan §4b). **The ROS 1 manifest read:** `costmap_2d`, `dynamic_reconfigure`, `pluginlib`,
  `angles`, `geometry_msgs`, `roscpp`, `rospy`, `sensor_msgs`, `tf2_geometry_msgs`, `roslint` (test), with
  `rospy` used only by the test script.
- **The family metapackage is gone (2026-12-15, owner ruling, task-139).** The catkin metapackage
  `navigation_layers` used to sit at `../navigation_layers/package.xml`, listing the layers as
  `exec_depend` — three until `social_navigation_layers` was deleted the same day (owner ruling,
  task-137 — see the section at the end of this page), then two — and it was
  `ros1-not-built (0 source files)` in `tools/PACKAGE_STATE.txt`: in the tree, never in the build.
  The task-139 audit found **zero consumers** — no manifest anywhere declares it as a dependency,
  no launch file, param, service name or Dockerfile references the package name (capture:
  `team/epic/epic-1-ros2/acceptance/T139/raw/01-part1-audit-baseline.txt`) — so the owner ruled to
  delete it rather than convert it, and it went whole, its `COLCON_IGNORE` with it. The era manifest
  is in git history through `8898484`. `open_mower` depends on
  `range_sensor_layer` and `contact_sensor_layer` (the two `exec_depend` lines in
  [`open_mower/package.xml`](../../../open_mower/package.xml)) but never depended on
  `social_navigation_layers`. The
  line numbers this page used to quote for that file had already moved out from under it, so the citation is now
  by element rather than by number.
- **ROS 2**: `costmap_2d` is unreleased; Nav2's `nav2_costmap_2d::Layer` differs in lifecycle
  (`configure`/`activate`), in how `current`/`enabled` are reported, and in the `updateBounds`/`updateCosts`
  signatures — so this was a rewrite, **and on this branch it is one: task-193 ported the class to
  `nav2_costmap_2d::CostmapLayer`** (plugin XML base `nav2_costmap_2d::Layer`, `PLUGINLIB_EXPORT_CLASS`,
  `pluginlib_export_plugin_description_file(nav2_costmap_2d …)`; no shim and no preprocessor conditional,
  TEAM.md §7.1.1). `dynamic_reconfigure` has no ROS 2 equivalent, so the 14 `.cfg` parameters became declared
  defaults and the 6 `nh.param` values became declared node parameters — **5**, after `ns` was dropped and
  `transform_tolerance_` became the costmap-level `transform_tolerance`. The split between the two halves was
  kept as the split, not merged: the `.cfg` stays in the tree as the record and `fixture.py` pins it `migrated`.

## `social_navigation_layers` — the third package here. Deleted 2026-12-15 (owner ruling, task-137)

The sibling package `social_navigation_layers` shipped two more costmap plugins
(`ProxemicLayer`, `PassingLayer`, `costmap_plugins.xml`), with six parameters in
`cfg/ProxemicLayer.cfg` (`enabled`, `cutoff`, `amplitude`, `covariance`, `factor`,
`keep_time`). **It is not on this branch anymore:** owner ruling 2026-12-15 —
"just delete social_navigation_layers for now" — removed all 12 paths (866 lines) including
its `COLCON_IGNORE`. The package with its ROS 1 sources and its era README survives in git
history through `604a2da`.

What this page measured about it, kept because it is the reason trail:

**As the repo used to ship it, it was dead weight.** No launch file and no parameter file in
this repository named either plugin; `open_mower` did not depend on the package
([`open_mower/package.xml`](../../../open_mower/package.xml), by element as above); and the
package depended on `people_msgs`, which is **not in this tree** and has no publisher in the
launch graph. It was excluded from the build (catkin under `COLCON_IGNORE`) and the
metapackage's `exec_depend` pointed at it inertly.

**The wall any revival must price first** (measured 2026-12-15 while a full port existed —
the port compiled against nav2 1.3.14 and passed the cold 12-step chain, then the owner
cancelled the work): `people_msgs` has no rosdep rule, no apt candidate on Jazzy, and no
ROS 2 release since `dashing` (2019). The only in-tree route is vendoring the two message
definitions. Everything, including the archived mechanical port, is recorded at
`team/epic/epic-1-ros2/acceptance/T137/` (FINDINGS + `port-reference/`); nothing there is
wired into anything.
