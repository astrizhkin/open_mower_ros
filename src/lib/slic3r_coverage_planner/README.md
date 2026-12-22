# slic3r_coverage_planner — and the `slic3r_wrapper` it stands on

**TIER: contract.** This is the seam between *knowing the area* and *having a path to mow it*: `mower_logic`
hands over a polygon plus holes and gets back a list of poses. Everything downstream — the checkpoint digest,
the ExePath goals, [`ftc_local_planner`](../ftc_local_planner/README.md) — consumes what this node returns, so
the shape of that answer is a contract even though it is implemented in a single source file.

Two packages, as this workspace sees them — since 2026-12-23 (board task-153) the second is the
gitlink itself, and inside it lives the build package that serves the first:

| | |
|---|---|
| `src/lib/slic3r_coverage_planner/` | the ROS node: one service, one message, one service type, ~850 lines of our code |
| `src/lib/Slic3r/` | **a git submodule**, not a vendored directory — the fork itself, pinned on the fork's **`ros2`** branch since 2026-12-23: its ROOT manifest is the **ament_cmake build package** `slic3r_wrapper` this branch builds — it compiles `libslic3r` and the geometry libraries the fork bundles, and exports the CMake package `slic3r_wrapper` with the target `slic3r_wrapper::slic3r_wrapper`. That package's own page lives inside the fork (its root `README.md`). Before 2026-12-23 the build wrapper was a separate workspace-side package at `src/lib/slic3r_wrapper/` — deleted by task-153, revival `git show 7f9de50:src/lib/slic3r_wrapper/README.md` — and the fork then carried only a **catkin** wrapper this branch did not build |

> **The submodule is not a folder in this repo.** `git ls-files -s src/lib/Slic3r` returns mode `160000`
> (a gitlink) pinned at `508352ae`, on the `ros2` branch that [`.gitmodules`](../../../.gitmodules) has
> named since 2026-12-23 (board task-153), and `.gitmodules` points it at
> `https://github.com/astrizhkin/Slic3r` — our fork of `slic3r/Slic3r`. So there is no page to write *inside*
> `src/lib/Slic3r/` from this repository: a file there belongs to the fork, and the parent would have to move
> the gitlink. What this repository writes down is the page for the consumer node and the dependency facts
> restated below; the page for the package that **builds** the fork is now inside the fork itself.

## The seam: a service, not an action

The node advertises exactly one service, on the global handle with the namespace spelled into the name
(the `create_service<PlanPathSrv>` call in `main` of
[`src/coverage_planner.cpp`](src/coverage_planner.cpp)):

```
slic3r_coverage_planner/plan_path    (slic3r_coverage_planner/PlanPath)
```

Request and response, in full ([`srv/PlanPath.srv`](srv/PlanPath.srv),
[`msg/Path.msg`](msg/Path.msg)):

| request field | meaning | line |
|---|---|---|
| `fill_type` | `FILL_LINEAR=0` or `FILL_CONCENTRIC=1` | [`:1-3`](srv/PlanPath.srv#L1) |
| `silent` | suppress the per-step log; also suppresses the marker publish | [`:4`](srv/PlanPath.srv#L4) |
| `perimeter_only` | outline loops only, no fill, and forces `loops = 1` | [`:5`](srv/PlanPath.srv#L5), `loops = req->perimeter_only ? 1 : req->outline_count` in `planPath` |
| `angle` | fill direction, radians | [`:6`](srv/PlanPath.srv#L6) |
| `distance` | line spacing **and** the offset step between outline loops, metres | [`:7`](srv/PlanPath.srv#L7) |
| `outer_offset` | offset of the outermost outline from the given polygon | [`:8`](srv/PlanPath.srv#L8) |
| `outline_count` | how many outline loops to generate | [`:9`](srv/PlanPath.srv#L9) |
| `outline_overlap_count` | how many of those loops are inside the fill region's boundary | [`:10`](srv/PlanPath.srv#L10) |
| `outline` | `geometry_msgs/Polygon` — the area | [`:11`](srv/PlanPath.srv#L11) |
| `holes` | `geometry_msgs/Polygon[]` — prohibited areas | [`:12`](srv/PlanPath.srv#L12) |
| **response** | `Path[] paths`, each `{ bool is_outline; nav_msgs/Path path; }` | [`:14`](srv/PlanPath.srv#L14), [`msg/Path.msg:1-2`](msg/Path.msg#L1) |

**It is synchronous and single-threaded.** `main` ends in `rclcpp::spin()` — the ROS 1
`ros::spin()` equivalent, marked `PORT-A` in [`src/coverage_planner.cpp`](src/coverage_planner.cpp) —
and the handler is a plain function returning `bool` (`planPath`). There is no goal, no feedback, no cancel,
no preemption — the caller blocks for the whole plan, and a second caller waits. A replacement that becomes an
action changes the caller's failure modes, even if the geometry is identical.

### Who calls it, and how often

`mower_logic` opens the client at [`mower_logic.cpp:993`](../../mower_logic/src/mower_logic/mower_logic.cpp#L993)
and calls it from `MowingBehavior`. The request is built from the `MowerLogic` config — `outline_count`,
`outline_overlap_count`, `outline_offset → outer_offset`, `tool_width → distance`,
`perimeter_dry_run → perimeter_only`
([`MowingBehavior.cpp:210-220`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L210);
the parameters themselves are on the [`mower_logic` page](../../mower_logic/README.md), defaults in
[`MowerLogic.cfg:13,21-23,27`](../../mower_logic/cfg/MowerLogic.cfg#L13)).

**The caller does an angle search, and that is the dominant cost of this seam.**
[`MowingBehavior.cpp:227-249`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L227) calls
`plan_path` **once every 0.1 radian over 2π — 63 full plans** — scoring each with `evaluate_path`
([`:285-305`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L285), a sum of absolute yaw
changes between consecutive poses), then calls it a **64th time** with the best angle and `silent = false`.
So the planner is asked to plan the same area 64 times before the mower moves, and `silent` exists precisely to
keep those 63 probes from flooding the log and the markers
([`:244`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L244),
the `if (!req->silent)` guards that wrap `planPath`'s logging).

The answer is then hashed: `MowingBehavior.cpp:255-267`
([`:255`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L255)) runs SHA-256 over the **raw
bytes of every `geometry_msgs::Pose` of every returned path** and compares it to the stored checkpoint digest
([`:270-280`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L270)). Any change in point
spacing, point order, or float output changes the digest and the mower restarts the area from pose 0. The
digest/checkpoint semantics belong to the [`mower_logic` page](../../mower_logic/README.md); what belongs here
is that **this node's output ordering and discretisation are load-bearing for that hash**.

`is_outline` has exactly one consumer: with `add_fake_obstacle` on (default off,
[`MowerLogic.cfg:67`](../../mower_logic/cfg/MowerLogic.cfg#L67)), `mower_logic` inserts a nav point at the
start of an outline path to help the approach
([`MowingBehavior.cpp:408-413`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L408)).

### The node's own surface

| | |
|---|---|
| subscribes | **nothing** |
| publishes | `slic3r_coverage_planner/path_marker_array` — `visualization_msgs/msg/MarkerArray`, published with a **`transient_local` QoS profile** (the ROS 2 equivalent of ROS 1's latched advertise, `rclcpp::QoS(100).transient_local()` in `main`), and only when `visualize_plan`; the first marker is a `DELETEALL` |
| service | `slic3r_coverage_planner/plan_path` — created in `main` with the name spelled into it, so the fully-qualified name is unchanged from the ROS 1 line |
| parameters | **one**: `visualize_plan`, default **`true`**, declared on the node (`declare_parameter` in `main`). ROS 1 read it through a private `NodeHandle`; ROS 2 has no private namespace, so it is now `/slic3r_coverage_planner/visualize_plan` |
| `dynamic_reconfigure` | none — this is a plain node, not a plugin, and not configurable at runtime |
| hard-coded | frame `map` (in `planPath` and throughout `createMarkers`), marker namespace `mower_map_service_lines`. **`header.seq` is gone**: `std_msgs/msg/Header` has no `seq` field in ROS 2, so the ROS 1 assignment was deleted rather than replaced |

Launched in the product at [`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py) and in the
simulation at [`sim_mower_logic.launch.py`](../../open_mower/launch/sim_mower_logic.launch.py) (there
`required="true"`, so a planner that dies takes the sim down). **Both of those are ROS 1-line launch files,
kept in the tree as a porting reference**; on this branch the node is started as
`ros2 run slic3r_coverage_planner slic3r_coverage_planner`, and the ROS 2 launch tree does not yet reference
it.

To run it by itself, in a workspace that built this package:

```bash
colcon build --merge-install --packages-up-to slic3r_coverage_planner
ros2 run slic3r_coverage_planner slic3r_coverage_planner &
ros2 service list | grep plan_path
# proving line — the service name is unchanged from the ROS 1 line:
# /slic3r_coverage_planner/plan_path
```

## What the planner does — the behaviour a replacement must reproduce

Not a coverage-optimiser in the robotics sense. It is a **2D slicer**: it reuses the geometry engine that
generates 3D-print toolpaths, pointed at a lawn.

1. **Integer geometry, microns.** Every coordinate goes through `scale_()` / `unscale_()` — libslic3r's
   10⁶-per-metre fixed point — because the work is done by Clipper (the request polygon enters through
   `Point(scale_(pt.x), scale_(pt.y))` in `planPath`). Sub-metre decisions are exact; sub-micron ones do not exist.
2. **Hole hygiene, which is ours, not libslic3r's.** Holes outside the outline are dropped; holes inside holes
   are removed; intersecting holes are merged with a Clipper union and the merge loop **restarts** via
   the `CHECK_INTERSECTIONS` label and its `goto` in `planPath`; a hole that straddles the boundary
   is **subtracted from the outline** and removed from the hole list
   (the `relation(outline_poly,holes[i])==0` branch in `planPath`, which calls
   `substract(outline_poly,holes[i])`). Both boolean helpers degrade loudly rather than failing:
   a union that yields more than one polygon reverts to the subject
   (the `output.size()==1` fallback in `merge()`), and a difference that yields several picks the largest by
   area (the largest-|area| pick in `substract()`). This is the part of the file most likely to have been
   written against real, badly-drawn maps.
3. **Outline loops.** `loops = perimeter_only ? 1 : outline_count`; each loop is an inward offset of the last,
   the first by `outer_offset` and the rest by `distance`; `outline_overlap_count` marks which loops count as
   inside the fill region (the `loops` / `loop_number` / `inner_loop_number` block and its
   `offset(last,-outer_distance)` / `offset(last,-distance)` loop in `planPath`).
4. **Loop nesting and traversal.** Contours and hole loops are nested by containment, area outlines traversed
   outside-in (`traverse_from_right`), obstacle outlines inside-out (`traverse_from_left`) and then point-reversed
   (the `nest loops: holes first` and `nest contour loops` blocks, the `traverse_from_right` /
   `traverse_from_left` calls, and the `std::reverse(poly.points…)` over `obstacle_outlines`, all in `planPath`).
5. **Fill.** `FillRectilinear` for `FILL_LINEAR`, `FillConcentric` otherwise, with `min_spacing = distance`
   (i.e. **line spacing = `tool_width`**) and `angle` as the direction
   (the `fill_type` branch inside the `!perimeter_only` block of `planPath`). Note `fill->link_max_length` is set
   to `scale_(1.0)` when the `Fill` object is initialised and then **overwritten to `0`** a few lines later in the
   same block — a dead assignment that decides whether fill segments get joined,
   and nothing documents which value was intended.
6. **Discretisation to poses.** Everything is resampled with `equally_spaced_points(scale_(0.1))` — **0.1 m** —
   for outlines (the `group[i].equally_spaced_points(…)` call in `determinePathForOutline`) and for fill lines
   (the `line.equally_spaced_points(…)` call in `planPath`); each pose's orientation is the direction to the next
   point (`atan2` of the segment, through `q.setRPY(0.0, 0.0, orientation)`), `z`
   is always 0, and the final pose repeats the previous orientation
   (the "finally, we add the final pose" block, which appears in both `determinePathForOutline` and
   `planPath`'s fill-line loop). Anything that changes 0.1 m changes the digest above.
7. **Loop-to-loop transitions are smoothed, with a collision check.** For each next loop the code picks the
   point nearest the previous end, then tries a "spiral" entry three points further on, and only accepts it if
   the connecting segment does not intersect the next outer polygon
   (the `smooth_transition_idx = (closest_idx + 3) % points.size()` attempt and the
   `next_outer_poly->intersection(connection, &intersection_pt)` check in `determinePathForOutline`).
8. **Obstacles are visited nearest-first, then approached from outside.** A greedy nearest-neighbour ordering
   of obstacle groups by distance to the previous end point (the `std::sort` on distance to `prev_point` that
   fills `ordered_obstacle_outlines` in `planPath`), then each obstacle path is **reversed** so the mower arrives
   at the obstacle's outside edge rather than starting beside it (the `std::reverse(path.path.poses…)` in the
   `ordered_obstacle_outlines` loop). The comment above that block says why, quoted as the two lines it is
   written on — the second clause is the one that names the behaviour:

   ```cpp
   // The order for 3d printing seems to be to sweep across the X and then up the Y axis
   // which is very inefficient for a mower. Order the holes by distance to the previous end-point instead.
   ```

## The dependency: what `slic3r_wrapper` is, and what it costs

- **It is a fork, pinned by commit.** Submodule at `508352ae` ("slic3r_wrapper: port the catkin root
  wrapper to ament_cmake (ROS 2)"), on the fork's `ros2` branch — the branch [`.gitmodules`](../../../.gitmodules)
  names since 2026-12-23 (board task-153); remote
  `https://github.com/astrizhkin/Slic3r`, upstream `slic3r/Slic3r`. The checkout is a **detached HEAD**, so a
  reproducible build depends on that commit still existing on the fork. It does: `git ls-remote` against the
  public fork answers `508352ae…` for its `ros2` ref (measured at the pin, not assumed), so
  `git submodule update --init` works over anonymous HTTPS with no credential. The fork's `master` still sits
  at the previous pin `48ab075c` ("wrap as catkin package").
- **It is old.** `slic3r_wrapper` declares version **1.3.0** ([`../Slic3r/package.xml`](../Slic3r/package.xml))
  — the 2016-era Slic3r line, whose geometry engine we depend on.
- **It is AGPL-3.0**, and so is the planner: the `<license>` element of this package's own
  `package.xml` declares `AGPL-3.0`, and
  [`LICENSE`](LICENSE) is the 661-line Affero text; the wrapper says the same
  ([`../Slic3r/package.xml`](../Slic3r/package.xml), `../Slic3r/LICENSE`). Whatever replaces the planner, the
  licence boundary of anything derived from this code is a question for the owner, not something to answer in
  a migration task.
- **The build cost is real.** `xs/src` holds **278 tracked files and 102,472 lines** of C/C++, of which 35,545
  are `libslic3r` proper; the rest is bundled geometry — `clipper`, `expat`, `poly2tri`, `polypartition`,
  `admesh`, `BSpline`, `miniz`, `ZipArchive`, `exprtk`, plus `boost/nowide` headers. The build produces **nine
  static libraries** (`SLIC3R_STATIC ON` in the fork's `src/CMakeLists.txt`), and the header install is
  admittedly crude — it copies `xs/src/` wholesale, which is what the fork's own catkin wrapper did and what
  its ported root build file [`../Slic3r/CMakeLists.txt`](../Slic3r/CMakeLists.txt) still does, into
  `include/slic3r_wrapper/`; the fork's own two-line README says *"Install phase for headers looks dirty"*.
  The library compiles against the dev image's g++ 13 / CMake 3.28 **without touching the fork**. The fork's
  **application** does not: `src/slic3r.cpp` uses `std::ifstream` without including `<fstream>`, and that is
  reported rather than patched — the fork's root build file adds that subdirectory `EXCLUDE_FROM_ALL` (the
  shape the deleted workspace wrapper used, carried into the fork by the 2026-12-23 port), so the application
  is never compiled here.
- **A clean build needs the network.** A build of this package requires
  `git submodule update --init src/lib/Slic3r`; without it the submodule directory is empty and the pin's
  package is simply absent — the package-state census goes red with its row missing, and this package's
  `find_package(slic3r_wrapper REQUIRED)` fails, both naming the fetch in their own words. (Era: the deleted
  workspace wrapper refused to configure with a message naming that remedy — revival
  `git show 7f9de50:src/lib/slic3r_wrapper/CMakeLists.txt`.) **On this branch the production recipes carry a
  dedicated `slic3r` stage** that initialises the submodule, builds the pin from its own manifest, and hands
  the install prefix to the main build (retargeted 2026-12-23, board task-153); the dev runner just builds
  the whole checkout, where the submodule only has to be populated on the host. The conversion-era state in
  which the planner's stage was commented out is long gone — it returned with the production slic3r stage on
  2026-12-05 (task-271).
- **The version string comes from git.** The fork's build runs `git rev-parse --short HEAD`, so building from a
  tarball or a git-less checkout silently changes it.
- **This package's own build** is `ament_cmake`: `find_package(slic3r_wrapper REQUIRED)` and
  `target_link_libraries(coverage_planner_node … slic3r_wrapper::slic3r_wrapper Boost::system Boost::thread)`.
  The nine static libraries arrive transitively through that target, and `find_package(Boost REQUIRED
  COMPONENTS system thread)` is declared explicitly because ROS 2 does not hand boost over through `rclcpp`
  either. The CMake **target** is `coverage_planner_node`, not the project name —
  `rosidl_generate_interfaces()` already owns a target called `slic3r_coverage_planner` — but its
  `OUTPUT_NAME` is the project name, so the installed executable is still
  `lib/slic3r_coverage_planner/slic3r_coverage_planner`.

### The fact that changes the migration decision

**`slic3r_coverage_planner` is not the only consumer.** `mower_map` links `slic3r_wrapper` directly
([`mower_map/CMakeLists.txt:31`](../../mower_map/CMakeLists.txt#L31),
[`mower_map/package.xml:22,34`](../../mower_map/package.xml#L22)) and uses it for plain polygon work:
`Polygon`/`Point`/`scale_`/`unscale_`, `poly.area()`
([`mower_map_service.cpp:239-245`](../../mower_map/src/mower_map_service.cpp#L239)) and Clipper-based
`poly.simplify(tolerance, out)` with a largest-area fallback for self-intersecting areas
([`:267-300`](../../mower_map/src/mower_map_service.cpp#L267)). It includes exactly one header,
`ClipperUtils.hpp` ([`:23`](../../mower_map/src/mower_map_service.cpp#L23)), and gets the rest transitively.

So replacing this planner with Fields2Cover or `opennav_coverage` **does not remove the vendored AGPL
dependency** — `mower_map` would still need it, or would need its own small rewrite onto bare Clipper. The
distro-availability story for the planner (no ROS 2 package for `opennav_coverage`; Fields2Cover current at
2.1.1, with a v3 line that is a frozen branch — recorded in the team workspace's
`team/research/ros2-migration.md`, which is **not** part of this repository) is only half the decision.

## What a drop-in replacement must match

Item by item, in the order a reviewer can check them:

1. the **service shape** — or an explicit, agreed change to it (async, cancel, feedback), because the caller
   currently blocks;
2. the **64-call budget** — the angle search at `MowingBehavior.cpp:227` calls this node 64 times per area;
   a planner that is 5× slower is not a drop-in, and a replacement that offers its own angle choice makes
   those 63 calls wasted work worth deleting;
3. **digest stability** — output must be deterministic and, if the checkpoint hash is to survive, byte-identical
   in pose order and spacing;
4. **0.1 m resampling** of both outlines and fill lines, orientation from the segment to the next point, `z = 0`;
5. **hole hygiene semantics** — outside holes dropped, holes-in-holes dropped, straddling holes subtracted from
   the outline, and the largest-polygon fallbacks;
6. **outline loop semantics** — `outline_count`, `outline_overlap_count`, `outer_offset`, and the fact that
   `perimeter_only` forces one loop and skips fill;
7. **fill spacing = `tool_width`**, direction = `angle`;
8. **obstacle ordering** — nearest-first between obstacles, each approached from the outside;
9. **`is_outline`** set on outline paths, because `add_fake_obstacle` depends on it;
10. the **latched `path_marker_array`** with its `DELETEALL` first marker, if rviz debugging is to keep working.

## Hazards and open questions

- **No cancel, no timeout.** One slow plan blocks mowing start; 64 of them are the normal case.
- **`FILL_CONCENTRIC` is dead.** The constant exists ([`srv/PlanPath.srv:2`](srv/PlanPath.srv#L2)) and **no
  caller in the tree sets it** — `mower_logic` and `mower_utils`' `planner_test` both use `FILL_LINEAR`
  ([`planner_test.cpp:61`](../../mower_utils/src/planner_test.cpp#L61)). A replacement need not implement it
  unless someone wants it.
- **`link_max_length` is assigned twice** in the fill block of `planPath` — `scale_(1.0)` when the `Fill`
  object is initialised, then `0` before `fill_surface` is called; the second wins.
  Whether joined fill lines were intended is not
  recorded anywhere.
- **`OutlinePoly` is an empty class** (the empty `OutlinePoly` body declared in
  [`src/OutlinePoly.h`](src/OutlinePoly.h)) compiled into the binary (it is listed in the
  `add_executable(coverage_planner_node …)` source list in [`CMakeLists.txt`](CMakeLists.txt)) — residue, not structure.
- **The dev tool is the only other caller.** `mower_utils`' `planner_test`
  ([`planner_test.cpp:25-65`](../../mower_utils/src/planner_test.cpp#L25), launched by
  [`planner_test.launch`](../../mower_utils/launch/planner_test.launch)) pulls a map area and plans with
  hard-coded `outline_count = 4`, `distance = 0.3`. It asserts nothing — and note that the `outline_count`
  **parameter** the launch sets is read and then ignored; that defect is owned by
  [the `mower_utils` page](../../mower_utils/README.md).
- **Is the 64-call search worth its cost, and is `evaluate_path`'s sum-of-|Δyaw| the right objective?** It is
  the only place the system expresses "which mowing direction is better", and it is expressed as a proxy
  computed by repeated full plans.
- **Does the owner want to keep an AGPL-3.0 geometry engine at all**, given that `mower_map` would keep it alive
  even if the planner were replaced?
