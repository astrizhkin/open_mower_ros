# social_navigation_layers — two exported costmap plugins that nothing loads

**Tier: contract.** New page; there was no README here.

**Start with the fact that decides how to read everything below.** This package registers two
`costmap_2d::Layer` plugins and **neither appears in any `plugins:` list anywhere in this repository.**
It is compiled, exported, and never loaded. It is also **not a package this project wrote** — it is vendored
upstream software, and that changes who owns any fix.

## What is actually in the package

Ten tracked files. The package name is **`social_navigation_layers`**, not `proxemic_layer` — there is no
`proxemic_layer` package in this tree, and searching for one finds only these three sources:

| file | lines | role |
|---|---|---|
| [`src/social_layer.cpp`](src/social_layer.cpp) | 107 | the `SocialLayer` base |
| [`src/proxemic_layer.cpp`](src/proxemic_layer.cpp) | 163 | `ProxemicLayer` |
| [`src/passing_layer.cpp`](src/passing_layer.cpp) | 178 | `PassingLayer` |
| [`include/social_navigation_layers/social_layer.h`](include/social_navigation_layers/social_layer.h) | 45 | base header |
| [`include/social_navigation_layers/proxemic_layer.h`](include/social_navigation_layers/proxemic_layer.h) | 34 | `ProxemicLayer` header |
| [`cfg/ProxemicLayer.cfg`](cfg/ProxemicLayer.cfg) | 16 | 6 parameters |
| [`costmap_plugins.xml`](costmap_plugins.xml) | 8 | plugin registration |
| [`CMakeLists.txt`](CMakeLists.txt) | 59 | one library, `social_layers` |
| [`package.xml`](package.xml) | 27 | manifest |
| [`CHANGELOG.rst`](CHANGELOG.rst) | 28 | upstream changelog |

**The class hierarchy is three deep, and the middle class is the leaf's header.** `SocialLayer` extends
`costmap_2d::Layer` ([`social_layer.h:13`](include/social_navigation_layers/social_layer.h#L13));
`ProxemicLayer` extends `SocialLayer`
([`proxemic_layer.h:14`](include/social_navigation_layers/proxemic_layer.h#L14)); and **`PassingLayer` is
declared inside its own `.cpp`** ([`passing_layer.cpp:13`](src/passing_layer.cpp#L13)) with **no header at all**.
All three sources go into one library ([`CMakeLists.txt:30-34`](CMakeLists.txt#L30)), and both leaves are
exported to pluginlib ([`proxemic_layer.cpp:8`](src/proxemic_layer.cpp#L8),
[`passing_layer.cpp:178`](src/passing_layer.cpp#L178)).

**Consequence of the missing header:** `PassingLayer` can be instantiated by pluginlib, but **nothing outside
this library can subclass it, include it, or even name its type.** A port or a wrapper that wanted to reuse it
has to move the declaration into a header first.

## It is exported and never loaded

`costmap_plugins.xml:2-7` registers both classes against `costmap_2d::Layer`, and
[`package.xml:23-25`](package.xml#L23) exports that XML to `costmap_2d`. The pluginlib export macros are
present, so the registration is real — this is **not** a phantom component in the way
`mower_map`'s `grid_map_filters` entry is.

But the costmaps that actually run list other plugins:

| costmap | plugins it lists | source |
|---|---|---|
| local | `contact_layer` only — `static_layer`, `obstacle_layer`, `uss_layer`, `inflation_layer` all commented out | [`local_costmap_params.yaml:17-26`](../../../../src/open_mower/params/local_costmap_params.yaml#L17) |
| global | `static_layer` only — `obstacle_layer`, `uss_layer`, `contact_layer`, `inflation_layer` commented out | [`global_costmap_params.yaml:11-15`](../../../../src/open_mower/params/global_costmap_params.yaml#L11) |
| uss | `uss_layer` | **ROS 1:** [`uss_costmap_params.yaml:38`](../../../../src/open_mower/params/uss_costmap_params.yaml#L38) · **ROS 2 product:** [`nav2_uss_costmap.yaml`](../../../../src/open_mower/params/nav2_uss_costmap.yaml) (`plugins: ["uss_layer"]`) |

**No `ProxemicLayer` or `PassingLayer` entry exists in any of them, commented or otherwise.** That matters more
than it looks, because in this repo an omitted plugin is sometimes **deliberate and written down**: the local
costmap carries a comment explaining that the ultrasonic `range_sensor_layer` is *"[NOT] a plugin here on
purpose"*, because US occupancy runs in a standalone `uss_costmap` node so it *"never reaches the planner's
local costmap"* ([`local_costmap_params.yaml:20-23`](../../../../src/open_mower/params/local_costmap_params.yaml#L20)).
**There is no equivalent note for the social layers.** So their absence is not a documented design choice — it
is unexplained, and the package gives no clue whether it was ever wired.

**Updated 2026-12-02, and the distinction is the point:** the package's *existence* is now a recorded owner
decision — keep it, "will be useful in a future" — with prerequisites listed for whoever wires it later (a people
source on `/people`, `PassingLayer` moved into a header, the absolute `/people` subscription made per-layer, the
two velocity defects resolved against the base class). **That decision lives on the project board, not in this
repository.** `local_costmap_params.yaml` still carries its note and these layers still do not, so the contrast
this section draws — deliberate-and-written-down versus unexplained — still holds *as a fact about the tree*. What
has changed is only that "unexplained" no longer means "undecided".

The nearest analogy is the contact layer, whose page records parameters sitting in a costmap that does not list
the plugin — [that page, `:131`](../contact_sensor_layer/README.md) states the rule: a layer's parameters are
read by nothing unless the layer appears in that costmap's `plugins` list. **Here there is not even a parameter
block: the plugin is simply absent.**

## And the input it needs does not exist in this repository

`SocialLayer::onInitialize` subscribes to people:

```cpp
ros::NodeHandle nh("~/" + name_), g_nh;
people_sub_ = nh.subscribe("/people", 1, &SocialLayer::peopleCallback, this);
```
([`social_layer.cpp:19-22`](src/social_layer.cpp#L19))

Two things in those two lines:

- **The topic is absolute.** The leading `/` on `"/people"` means the private `~/<layer_name>` node handle is
  irrelevant to the subscription — **every layer of this type subscribes to the same global `/people`**, and
  two loaded layers cannot be given different people sources. The private handle *is* used for the
  dynamic_reconfigure server ([`proxemic_layer.cpp:37-40`](src/proxemic_layer.cpp#L37)), so the parameters are
  per-layer while the data is not.
- **`people_msgs` is not vendored here.** [`package.xml:18`](package.xml#L18) declares the dependency and
  [`CMakeLists.txt:20`](CMakeLists.txt#L20) repeats it in `CATKIN_DEPENDS`, but `git ls-files` shows no
  `people_msgs` package in this tree, and **nothing in the repository publishes a `people_msgs/People`
  message.** So even after adding a `plugins:` entry, the layer would sit on an empty topic and
  `updateCosts` would return at its `people.size() == 0` guard
  ([`proxemic_layer.cpp:67-68`](src/proxemic_layer.cpp#L67)).

**What would have to be true on a running machine for this to do anything** — none of it settleable from the
repository: a person-detection node publishing `/people` in a frame `tf` can resolve, a `plugins:` entry naming
one of the two classes, and a `people_msgs` package present at build time.

## What the plugins would do if they were loaded

`ProxemicLayer` writes a **gaussian cost bump around each person**, stretched along the person's velocity:

- `gaussian()` and `get_radius()` ([`proxemic_layer.cpp:14-29`](src/proxemic_layer.cpp#L14)) give the falloff
  and the radius at which the bump reaches `cutoff_`.
- The bump grows with speed: `factor = 1.0 + mag * factor_` and the covariance is scaled by it
  ([`:51-53`](src/proxemic_layer.cpp#L51), [`:80-83`](src/proxemic_layer.cpp#L80)) — a moving person gets a
  larger, forward-elongated region.
- `updateCosts` bails early on `!enabled_`, on an empty list, and on `cutoff_ >= amplitude_`
  ([`:65-70`](src/proxemic_layer.cpp#L65)). With the `.cfg` defaults (cutoff 10, amplitude 77) that third guard
  does not fire.
- Bounds are widened to include the previous cycle's bounds ([`social_layer.cpp:96-104`](src/social_layer.cpp#L96))
  — standard costmap practice so a person leaving the window still gets its costs cleared.

`PassingLayer` overrides `updateBounds` to do the same transform-and-measure pass
([`passing_layer.cpp:20-59`](src/passing_layer.cpp#L20)) and inherits the cost writing.

### Two defects in the vendored code — recorded, not fixed

**These are upstream defects in vendored software, not this project's code, and neither was reproduced by
running.** They are recorded here because anyone who wires this package up will inherit them.

1. **`PassingLayer` inverts the velocity sign relative to its own base class.** `SocialLayer` computes
   `tpt.velocity = opt.point - tpt.position` ([`social_layer.cpp:63-65`](src/social_layer.cpp#L63));
   `PassingLayer` computes `tpt.velocity = tpt.position - opt.point`
   ([`passing_layer.cpp:51-53`](src/passing_layer.cpp#L51)). For a layer whose entire purpose is to reason about
   which side of a person to yield to, a flipped velocity vector is not cosmetic — the elongation points the
   wrong way.
2. **`passing_layer.cpp:57` mixes transformed and untransformed values:**
   `mag = sqrt(pow(tpt.velocity.x, 2) + pow(person.velocity.y, 2))` — `tpt.velocity.x` is in the costmap's
   global frame, `person.velocity.y` is in the sensor frame. It reads as a copy-paste slip from the line above
   it, and it makes the speed factor wrong for any person whose frame differs from the global one.

## The 6 parameters

All six are in the settled 134-parameter census — counted with `\.add(` excluding `add_group`, because
`dynamic_reconfigure` parameters also come from group generators. Per-file: FTCPlanner 35, MowerLogic 61,
RangeSensorLayer 14, Hoverboard 7, **ProxemicLayer 6**, MowerSimulation 8, ContactSensorLayer 3 = 134.

| parameter | default | range | effect |
|---|---|---|---|
| `enabled` | `true` | — | gates `updateCosts` ([`proxemic_layer.cpp:65`](src/proxemic_layer.cpp#L65)) |
| `cutoff` | 10.0 | 1–254 | smallest cost adjustment published; also the radius threshold |
| `amplitude` | 77.0 | 0–254 | peak cost at the person's position |
| `covariance` | 0.25 | 0–5 | width of the gaussian |
| `factor` | 5.0 | 0–20 | how much speed stretches the region |
| `keep_time` | 0.75 | 0–2 | pause before the leg list is cleared |

([`cfg/ProxemicLayer.cfg:10-15`](cfg/ProxemicLayer.cfg#L10))

**The server exists; nothing drives it.** `ProxemicLayer::onInitialize` creates a
`dynamic_reconfigure::Server` on `~/<layer_name>` ([`proxemic_layer.cpp:38-40`](src/proxemic_layer.cpp#L38)) —
which is the correct pattern, and the opposite of the `mower_simulation` case where the knobs are on the wrong
node. But **no `dynamic_reconfigure` spawner exists anywhere in the launch tree**, so with the plugin unloaded
the server is never even constructed, and if it were loaded the defaults above would be what you get.

`PassingLayer` inherits the server and the config type — **there is no `PassingLayer.cfg`**, so both plugins
share one parameter set.

## Attribution and ownership

This is **vendored upstream software**, and the page says so because it determines who fixes anything:

- Author and maintainer: **David V. Lu!!** ([`package.xml:8-9`](package.xml#L8)).
- Licence: **BSD** ([`package.xml:10`](package.xml#L10)).
- Upstream: `http://ros.org/wiki/social_navigation_layers` ([`package.xml:11`](package.xml#L11)).
- Every source file carries `// Copyright 2018 David V. Lu!!`.
- `package.xml:3` says version `0.5.0`; `CHANGELOG.rst` records releases from 0.2.3 (2014) to 0.4.0 (2018) with
  *"Contributors: David V. Lu"* — **the changelog does not mention 0.5.0**, so the vendored copy is ahead of its
  own changelog. Worth knowing before diffing against an upstream tag.

The only test hook is `roslint` ([`CMakeLists.txt:40-44`](CMakeLists.txt#L40)), gated on
`CATKIN_ENABLE_TESTING` — lint, not behaviour.

## The owner decision, named not made

Three coherent options, and the page does not choose:

1. **Delete the package.** Cheapest to reason about. It is dead code with an unsatisfiable dependency, and
   removing it removes a build dependency on `people_msgs`.
2. **Wire it up.** Requires a person source publishing `/people`, a `plugins:` entry, and acceptance that the
   two upstream defects above come along. For a mower, "give way to people" is a plausible requirement — but it
   is a *feature decision*, not a documentation one.
3. **Leave it compiled and unloaded.** Costs build time and a dependency, and keeps a trap for anyone who
   assumes the layer is active because the package is present.

## ROS 2

- `costmap_2d::Layer` becomes `nav2_costmap_2d::Layer`, and the plugin ABI, the `updateBounds`/`updateCosts`
  signatures and the `PLUGINLIB_EXPORT_CLASS` registration all change. This is a real port, not a rename.
- `people_msgs` is not part of the ROS 2 core; the people stack would have to be ported or replaced first, which
  is the long pole.
- **The `"/people"` absolute-topic choice should be fixed during a port**, not carried over: ROS 2 remapping
  semantics make an absolute topic in a per-layer handle even more surprising.
- **Whatever the port, the plugin stays inert without a `plugins:` entry.** A ROS 2 migration that "just works"
  because the package compiles would be shipping the same dead code with a new ABI.
