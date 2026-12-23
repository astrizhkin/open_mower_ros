# mower_map — the persistence layer, and the grid the planners actually navigate on

**Tier: contract.** This package is the far side of two things wave 1 documented from the near side: the RTCM 1005
gate that decides whether a map can be created at all, and the `xbot_msgs/Map` payload the app draws. It is also
the source of the occupancy grid both navigation costmaps consume. The package had no `README.md`.

## ROS 2 status on this branch (task-263) — read this before the rest

The package is **ported, built, and the node runs and agrees with the ROS 1 baseline.**

| | state |
|---|---|
| manifest, build file | **ament_cmake**, no catkin left, no dual-compat conditional, no second manifest |
| the 13 interfaces (`MapArea` + 12 services) | **built and installed** — typesupport `.so` files and `include/mower_map/mower_map/msg/map_area.hpp` verified present in the install space |
| `mower_map_service` (the node) | **built and installed** at `lib/mower_map/mower_map_service`, behind `option(MOWER_MAP_BUILD_NODE ... ON)` |
| node started **with** its parameters | **runs; exit 0 on SIGINT.** Published grid: `1309x1008`, res `0.100000001`, origin `(-26.447005, -23.567435)`, frame `map`, **1,319,472 cells, 80 distinct values, min 0 max 100**, content md5 `4d945b4c07037f9b65855cc21ec41a8f` |
| the same grid vs the recorded ROS 1 baseline | **`diff_grid.py` exit 0 — `cells differing: 0 of 1319472 (0.0000%)`, geometry identical, empty histogram delta.** The bar was "it agrees", not "it runs" |
| node started **without** its parameters | **exit 2**, with `You need to provide datum_lat and datum_long and datum_height in order to use the absolute mode` |
| product-form simulation start | **the failure marker moved off this package.** It now dies naming `mower_logic`: `package 'mower_logic' not found, searching: ['/ws/install', '/opt/ros/jazzy']`, launch exit 1, 7 processes started, `mower_map_service-7` among them. With the shipped env (teleop on) it still dies on `joy_teleop.py` — a separate gap, unchanged by this port |

**One build step is required and it is not versioned in this repository; the second step of the
wrapper era is gone (2026-12-23, board task-153).** Both used to bite, and the deleted
`src/lib/slic3r_wrapper/CMakeLists.txt` (revival `git show 7f9de50:src/lib/slic3r_wrapper/CMakeLists.txt`)
said the same:

1. `git submodule update --init src/lib/Slic3r` — the submodule is empty in a fresh worktree.
   Era behaviour: the wrapper failed with a `FATAL_ERROR` naming the remedy. Since task-153 the
   pin's own manifest is the package this package consumes, so an unfetched pin instead removes
   it from the build entirely — the package-state census and the `find_package` both go red, and
   both name the fetch.
2. Gone 2026-12-23: no marker. The pin sits on the fork's `ros2` branch, whose root manifest is
   the ament package this build wants. (Era: `src/lib/Slic3r/COLCON_IGNORE` had to exist at build
   time, because the fork's then-`package.xml` declared the **same package name**
   (`slic3r_wrapper`, build type `catkin`), and without the marker colcon died with
   `Duplicate package names not supported: slic3r_wrapper`. The marker lived inside a submodule
   and could not be committed from here; creating it made `git status` report `M src/lib/Slic3r`,
   which is why the clean-tree stamp on this branch used to show exactly one line — it shows none
   since the marker died with the wrapper.)

**Why the node target is behind an option at all, and why it now defaults ON:** it defaulted OFF
while `slic3r_wrapper` was not resolvable in the tree. That reason expired when task-269 merged the
wrapper. The option stays for the mirror-image case — a workspace that does **not** carry a
buildable `slic3r_wrapper` (before 2026-12-23: one without the merged wrapper package; since: one
where the pin was never fetched or built)
can still build the rosidl half with `-DMOWER_MAP_BUILD_NODE=OFF`. The statement is tree-relative in
both directions; "the vendored Slic3r has no ROS 2 build" would be a claim about the project and
would rot.

**The `COLCON_IGNORE` marker of this package could not stay:** at the time the tree's marker set was
derived from each `package.xml`'s build type by `docker/gen-colcon-ignore.sh`, which removed the
marker once a package was ament (that generator was retired on 2026-12-15 by owner ruling, board
task-139; the derivation duty it carried is now colcon's own discovery). A hand-re-added marker made
the reported kept set larger than what `colcon` built. **The trap still has a gate:** that exact
mismatch — a package the state list calls built while a committed marker excludes it — is a hard
EXCLUSION CONFLICT failure of `tools/package_state.py check`.

**What `tools/package_state.py` says:** `mower_map` is recorded as `ros2-code`, which is now accurate.
`xbot_driver_gps` is recorded as `interfaces-only (18 unbuilt source files)`, which is exactly what
that package is. One consequence the flip to built made explicit: the list carries the fork's own
manifest row — today `slic3r_wrapper  ament_cmake  ros2-code  src/lib/Slic3r` (era row, before the
pin moved: `slic3r_wrapper  catkin  ros1-not-built (278 source files)  src/lib/Slic3r`) — and a
worktree that never fetched the submodule **cannot list it**: the census goes red with the row
absent and names `git submodule update --init src/lib/Slic3r`. Since 2026-12-23 (board task-153)
that drift is the intended behaviour of the instrument, not a reproducibility accident.

**The rclcpp port of `src/mower_map_service.cpp` has been compiled, linked, started and compared.**
That sentence used to read "has never been compiled — the first compile is a fresh risk", which
contradicted the table 26 lines below it on this same page. What the compile and the runs found is in
the "Running the node" subsection below and in the epic's raw transcripts; the map-load comparison is
`raw/180-diff-grid-baseline-vs-ros2-capture-…` and the two node-start runs are `raw/140-…` and
`raw/141-…`.

### What the port changed in behaviour, not just in spelling

- **`autoload.bag` is no longer written.** `saveMapToFile("autoload.bag")` ran at the end of
  `readMapFromFile` on **every** load in the ROS 1 code, whether or not anything ever read it. That
  write is gone with the bag writer. An operator using `autoload.bag` as an export has lost it.
- **`append_maps` stays registered and refuses**, with a message naming the reason (rosbag1 has no
  ROS 2 release). A service that silently disappears from the service list is worse than one that
  says no, because a caller cannot tell a removed feature from a broken one. Its request field keeps
  the ROS 1 name `bagfile`.
- **Loading a `.bag` map now fails loudly instead of producing an empty map.**
- **A rosidl service has no boolean success bit.** The ROS 1 handlers returned `false` to fail a
  call (`get_mowing_area` with no such name, `delete_mowing_area` with a bad index,
  `add_mowing_area` when simplification produced nothing usable). There is nothing to return now:
  the failure is logged and the response is left as-is. **Callers must inspect the response.**
- **The three map topics are `TRANSIENT_LOCAL`**, which is what ROS 1's `advertise(..., true)`
  latching became. A subscriber left on the default `VOLATILE` durability will not receive the map
  published before it connected.
- **Parameters are declared untyped** (`dynamic_typing`) and read through helpers that distinguish
  "absent" from "present but the wrong type". Declaring with `rclcpp::PARAMETER_NOT_SET` as the
  default aborts the process; declaring a typed default would turn a wrong-typed override into a
  startup failure, which is not what ROS 1's `getParam` did.
- **The datum call is bounded** (8 s for the service to appear, 5 s for the response) and the client
  has its own callback group on a `MultiThreadedExecutor`; a blocking datum call from inside a
  service callback deadlocks on the default group with a single-threaded executor.
- **`grid_map_filters` is gone from the dependency list.** It was the phantom component already
  recorded in the table below — declared, never included.
- **Three log-output changes, recorded because operators grep these strings — and one of them is a
  change, not a preservation.** `analyzeMap()` casts `area_type` to `int` before streaming it. The
  ROS 1 field was `uint8` too, which catkin generated as `uint8_t`, so the original printed a raw
  **byte**: `Type \x02` becomes `Type 2`. That is a readability fix nobody asked for, and anyone
  diffing log output against a ROS 1 capture should expect it. The `simplifyOnLoad` default is
  streamed without `std::boolalpha` so it still prints `0`/`1` — that one is preservation. And the
  docking-pose line is printed field by field, because ROS 1 generated `operator<<` for message types
  and rclcpp does not.
- **The declared licence is unchanged: `CC BY-NC-SA 4.0`.** It was briefly changed to `MIT` in an
  earlier revision of this port and reverted; the licence question is an owner question and is
  recorded as one below, not answered by a port.

### Running the node, and the two things that went wrong when it first ran

The parameters the product supplies are `map_filename`, `mode`, and in absolute mode `datum_lat`,
`datum_long`, `datum_height` — see `src/open_mower/launch/ros2/open_mower.launch.py`. `areaPerimeterTolerance`,
`mapResolution` and `simplifyOnLoad` are left to the code defaults.

`map_filename` is resolved against the **node's working directory**, and the shipped
`OM_MAP_FILENAME=map.geojson` is relative. The node also **writes `autoload.geojson` into that same
working directory on every load**. So: run with a CWD you own, and pass an absolute path under a
read-only mount. Measured — a run with CWD `/tmp/nodecwd` and
`map_filename=/data/ros_home/map.geojson` left exactly one new file, `autoload.geojson`, in the CWD.
No `autoload.bag`: the bag writer is gone.

Two defects surfaced only when the node was actually started, and neither a compile nor the map test
would have shown them:

- **Shutdown order.** The rclcpp objects (`executor`, `ros_node`, the three publishers, the datum
  client) live at namespace scope because the service callbacks use them directly — a ROS 1 shape.
  `rclcpp::shutdown(); return N;` leaves them alive until static destruction, which runs after the
  context is gone. The node therefore reached its intended "provide datum_*" error and then aborted:
  `terminate called after throwing an instance of 'std::system_error' what(): Invalid argument`,
  exit **134** instead of the intended **2**; started correctly and interrupted with SIGINT it exited
  **139** (SIGSEGV). Fixed by releasing the objects in dependency order before every shutdown. After
  the fix: exit **2** with no parameters, exit **0** on SIGINT with them.
- **The map test would have passed with a crashing node in it.** The grid matched the baseline byte
  for byte *before* this fix existed. That is the concrete reason "it runs" and "it agrees" are two
  claims and neither one is "it compiles".

**Not resolved, and not attributed:** in the product-form launch the map node exits `-6` (SIGABRT)
alongside `mower_comms_sim` and `xbot_positioning`, with FastRTPS shared-memory errors
(`Failed to create segment fastrtps_…: No such file or directory`). Standalone, the same binary
exits 0 on SIGINT in the same image, so this is not demonstrated to be a defect of this port — but
it is not excluded either, and it is recorded rather than explained away.

## The twelve services

All advertised on the global node handle under `mower_map_service/…`
([`src/mower_map_service.cpp:1409-1420`](src/mower_map_service.cpp#L1409)) — note the node is *named* `map_service`
in the launch ([`open_mower.launch.py`](../open_mower/launch/open_mower.launch.py)) while its service and topic
namespace is `mower_map_service/`, so the node name and the namespace disagree.

| service | mutates? | client in this repo |
|---|---|---|
| `add_mowing_area` | yes → writes file | `AreaRecordingBehavior` ([`:135`](../mower_logic/src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L135)) |
| `get_mowing_area` | no | `mower_logic` ([`:994`](../mower_logic/src/mower_logic/mower_logic.cpp#L994)), `mower_utils` |
| `get_mowing_areas` | no | `mower_logic` ([`:995`](../mower_logic/src/mower_logic/mower_logic.cpp#L995)), `mower_utils` |
| `delete_mowing_area` | yes → writes file | **none** |
| `convert_to_navigation_area` | yes → writes file | **none** |
| `append_maps` | yes → writes file | **none** |
| `set_docking_point` | yes → writes file | `AreaRecordingBehavior` ([`:136`](../mower_logic/src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L136)) |
| `get_docking_point` | no | `mower_logic` ([`:1006`](../mower_logic/src/mower_logic/mower_logic.cpp#L1006)), `mower_simulation` |
| `set_nav_point` | in memory only (rebuilds the grid, no write) | `mower_logic` ([`:1011`](../mower_logic/src/mower_logic/mower_logic.cpp#L1011)) |
| `clear_nav_point` | in memory only | `mower_logic` ([`:1012`](../mower_logic/src/mower_logic/mower_logic.cpp#L1012)) |
| `clear_map` | **destructive** → writes file | `mower_logic` ([`:996`](../mower_logic/src/mower_logic/mower_logic.cpp#L996)) |
| `new_map` | **destructive** → writes file | `mower_logic` ([`:997`](../mower_logic/src/mower_logic/mower_logic.cpp#L997)) |

The three with no client are stated **as this repo ships it**; settling whether anything else calls them means
`rosservice list` on a running machine, not a search of this tree.

**Two destructive services, and both are reachable from the phone.** `new_map` clears `areas` and the docking
point and overwrites the file ([`:1314-1328`](src/mower_map_service.cpp#L1314)); `clear_map` does the same without
setting a base point ([`:1303-1311`](src/mower_map_service.cpp#L1303)). The routes to them:

- `HighLevelControlSrv` `COMMAND_NEW_MAP=253` → [`mower_logic.cpp:851`](../mower_logic/src/mower_logic/mower_logic.cpp#L851)
  → the RTCM gate → `new_map`;
- `COMMAND_DELETE_MAPS=255` → [`mower_logic.cpp:836-845`](../mower_logic/src/mower_logic/mower_logic.cpp#L836)
  → `clear_map`;
- MQTT action `mower_logic/new_map` → [`mower_logic.cpp:913-916`](../mower_logic/src/mower_logic/mower_logic.cpp#L913)
  (and the same handler at [`:896-898`](../mower_logic/src/mower_logic/mower_logic.cpp#L896)); the MQTT side is
  documented at [`MQTT.md:181`](../../MQTT.md#L181).

`new_map` is the far side of the gate wave 1 documented: `mower_logic` refuses it unless
`0 < rtcm1005_age_sec < 60` ([`mower_logic.cpp:870-873`](../mower_logic/src/mower_logic/mower_logic.cpp#L870)) and
then passes the base-station latitude, longitude and height into it
([`:878-880`](../mower_logic/src/mower_logic/mower_logic.cpp#L878)). The `NewMapSrv` request is exactly those three
plus a name ([`srv/NewMapSrv.srv:1-7`](srv/NewMapSrv.srv#L1)) — and it is the only one of the twelve with a
response payload (`success`, `message`).

## Storage: two formats, and the load path writes both

**The `rosbag` question, answered with the evidence: a bag is a storage format here, not a fixture.**

- Writing: `saveMapToBagFile` opens a bag and writes three topics — `docking_point`, `base_point`, `areas` — all
  stamped `ros::TIME_MIN` ([`:492-508`](src/mower_map_service.cpp#L492)).
- Reading: `readMapFromBagFile` opens the bag and does `TopicQuery` views over `areas`, `docking_point`,
  `base_point` ([`:740-781`](src/mower_map_service.cpp#L740)).
- Dispatch is by **file extension**: `.bag` or `.geojson`, anything else logs
  *"expected \*.bag or \*.geojson"* and **saves nothing** ([`:715-724`](src/mower_map_service.cpp#L715),
  [`:1009-1025`](src/mower_map_service.cpp#L1009)).
- **Every load writes both formats.** `readMapFromFile` ends with
  `saveMapToFile("autoload.geojson"); saveMapToFile("autoload.bag");`
  ([`:1046-1047`](src/mower_map_service.cpp#L1046)) — and it runs at startup
  ([`:1403`](src/mower_map_service.cpp#L1403)) and on every `append_maps`.

So a field map straddles a **ROS 1-only container**: `rosbag` does not exist for ROS 2, and the code writes a bag
copy of every map on every load whether or not anything reads it. The GeoJSON path
([`saveMapToGeoJsonFile`](src/mower_map_service.cpp#L511), [`readMapFromGeoJsonFile`](src/mower_map_service.cpp#L784))
is the one that survives the migration. **Decided on this branch (coordinator ruling, task-263, and
the owner ruling that followed): stop writing the bag copy.** The bag reader and writer are deleted,
`append_maps` stays registered and refuses with a named reason, and loading a `.bag` fails loudly.
Not ported to rosbag2 — that is a dependency decision for the owner, not a side effect of a port.

**The verdict, stated plainly because the migration estimate depends on it:** a bag is a **storage format** in this
package, not a test fixture. Any deployed machine whose `OM_MAP_FILENAME` ends in `.bag` has its map in a container
with no reader on the other side of the migration, so this package carries a **data-migration** task (convert
`.bag` maps to GeoJSON) in addition to a code port. Machines already on `.geojson` do not. Which ones are which is
a running-machine question — `echo $OM_MAP_FILENAME` — not a repository one.

**Where the files live.** `map_filename` defaults to the **relative** path `map.geojson`
([`:1397`](src/mower_map_service.cpp#L1397)), and the launch sets it from `$(env OM_MAP_FILENAME)`
([`open_mower.launch.py`](../open_mower/launch/open_mower.launch.py)) — **`$(env)` with no default**, so roslaunch
refuses to start if that variable is unset, and the code default is unreachable through the shipped launch. A
relative value resolves against the node's working directory, which is wherever `roslaunch` was started; the two
`autoload.*` files land there too. Per §4.1, this is what the repository says; the actual path on a robot is
`echo $OM_MAP_FILENAME` plus the working directory of the launch.

**Every mutation writes immediately, with no backup and no transaction** — `saveMap()` after add, delete, convert,
append, set-docking, clear-map and new-map ([`:1172, 1226, 1243, 1254, 1266, 1309, 1323`](src/mower_map_service.cpp#L1172)).
A crash during the write, or a filename with an unsupported extension, leaves the in-memory map and the on-disk map
out of step with no recovery path.

## The grid the planners navigate on

`mower_map_service/map` is a **latched** `nav_msgs::OccupancyGrid`
([`:1362`](src/mower_map_service.cpp#L1362)) and it is the `map_topic` of **both** navigation costmaps
([`global_costmap_params.yaml:9`](../open_mower/params/global_costmap_params.yaml#L9),
[`local_costmap_params.yaml:15`](../open_mower/params/local_costmap_params.yaml#L15)). It is rebuilt by `buildMap()`
([`:327-490`](src/mower_map_service.cpp#L327)) after every mutation: polygons are rasterised with
`grid_map::PolygonIterator` into a single `navigation_area` layer
([`:360-405`](src/mower_map_service.cpp#L360)), round-tripped through OpenCV
([`:465-469`](src/mower_map_service.cpp#L465)) and converted with
`GridMapRosConverter::toOccupancyGrid(map, "navigation_area", 0.0, 1.0, msg)`
([`:472`](src/mower_map_service.cpp#L472)).

`set_nav_point` draws a **temporary obstacle** into that grid — a hard-coded eight-vertex polygon around the
requested pose ([`:412-460`](src/mower_map_service.cpp#L412), offsets like `0.6 * left + 0.7 * front`) — and it is
**not persisted**: `setNavPoint`/`clearNavPoint` call `buildMap()` but not `saveMap()`
([`:1280-1301`](src/mower_map_service.cpp#L1280)). A restart removes it silently.

### Which `grid_map` features are actually used

The manifest lists four grid_map packages
([`package.xml:17-20`](package.xml#L17)); the code uses three:

| package | used? | where |
|---|---|---|
| `grid_map_core` | yes | `GridMap`, `Polygon`, `PolygonIterator`, `Length`/`Position`/`Index` ([`:85, 360-405`](src/mower_map_service.cpp#L85)) |
| `grid_map_ros` | yes | `GridMapRosConverter::toOccupancyGrid` ([`:472`](src/mower_map_service.cpp#L472)), `PolygonRosConverter::toLineMarker` ([`:200`](src/mower_map_service.cpp#L200)) |
| `grid_map_cv` | yes | `GridMapCvConverter::toImage` / `addLayerFromImage` ([`:465-469`](src/mower_map_service.cpp#L465)) |
| `grid_map_filters` | **no — phantom component, now removed from the manifest** | was in `find_package(catkin REQUIRED …)` and `package.xml`; never included by any source file. Dropped in the ament conversion, with the reason in the commit message |

So the port surface is rasterisation + one CV round-trip + one OccupancyGrid conversion. The `grid_map` release
question (available for Jazzy, not Lyrical) is stated on the
[merged `xbot_monitoring` page](../lib/xbot_monitoring/README.md); this page adds only that **the OpenCV round-trip
is the removable part** — `buildMap` writes the layer to a `cv::Mat` and reads it straight back
([`:465-469`](src/mower_map_service.cpp#L465)), which is a dependency on `grid_map_cv` and OpenCV for no visible
change in result.

## Datum, base point, and the GPS driver

`setBasePoint` ([`:663-713`](src/mower_map_service.cpp#L663)) stores the base station in a `geometry_msgs::Point`
**as (lon, lat, height)** — `base_point.x = lon`, `base_point.y = lat` ([`:664-666`](src/mower_map_service.cpp#L664))
— and converts to UTM with `RobotLocalization::NavsatConversions::LLtoUTM`
([`:673`](src/mower_map_service.cpp#L673)). **`robot_localization` is a real dependency here**, unlike in
`xbot_positioning`, where it is declared and never used
([the positioning page](../lib/xbot_positioning/README.md)).

It then pushes the datum to the receiver through `xbot_driver_gps/set_datum`
([`:690-708`](src/mower_map_service.cpp#L690)), using the field misspelled **`longitute`** in the service
definition ([`:694`](src/mower_map_service.cpp#L694); the service file itself is covered on the
[merged GPS page](../lib/xbot_driver_gps/README.md)). If the service is absent it warns and skips
([`:709-711`](src/mower_map_service.cpp#L709)); `main` waits 8 s for it at startup
([`:1392-1395`](src/mower_map_service.cpp#L1392)).

Two defects in this function, recorded not fixed:

- **It rethrows on a `GeographicLib::GeographicErr`** ([`:674-676`](src/mower_map_service.cpp#L674)), and its
  caller `newMap` has no `try`/`catch` ([`:1314-1328`](src/mower_map_service.cpp#L1314)). An out-of-range base
  station coordinate arriving through the RTCM 1005 path therefore escapes into the ROS callback queue.
  **Reasoned from the code, not observed on a machine** — settling it means feeding a bad datum to a running node.
- **A log line prints a pointer instead of text**: `… << ex.what() <<+ " LL(" …`
  ([`:675`](src/mower_map_service.cpp#L675)) — the stray `+` applies unary-plus to the string literal, so the
  message renders an address. Cosmetic, but it is the line that would explain a datum rejection.

## Parameters: code default vs shipped value

There is **no `.cfg` file in this package**, so every parameter below is a plain `getParam` and none of it appears
in the 134-parameter census — the census is a floor. And since **no `dynamic_reconfigure` spawner exists anywhere
in the launch tree**, these are fixed at startup.

| parameter | code default | shipped launch | note |
|---|---|---|---|
| `areaPerimeterTolerance` | 0.05 ([`:107`](src/mower_map_service.cpp#L107)) | **commented out** ([`open_mower.launch.py`](../open_mower/launch/open_mower.launch.py)) | out of range `[0-1]` ⇒ `ROS_FATAL` + `return 1` ([`:1345-1347`](src/mower_map_service.cpp#L1345)) |
| `mapResolution` | 0.1 m ([`:108`](src/mower_map_service.cpp#L108)) | **commented out** ([`open_mower.launch.py`](../open_mower/launch/open_mower.launch.py)) | out of range `(0-1]` ⇒ `ROS_FATAL` + `return 1` ([`:1353-1355`](src/mower_map_service.cpp#L1353)) |
| `simplifyOnLoad` | false ([`:109`](src/mower_map_service.cpp#L109)) | not set | see the load-time drop below |
| `mode` | `"absolute"` ([`:1370`](src/mower_map_service.cpp#L1370)) | `absolute` unless `OM_USE_RELATIVE_POSITION` ([`open_mower.launch.py`](../open_mower/launch/open_mower.launch.py)) | absolute mode **requires** `datum_lat/long/height` or the node exits with code 2 ([`:1378-1382`](src/mower_map_service.cpp#L1378)) |
| `datum_lat/long/height` | none | `$(env OM_DATUM_LAT/OM_DATUM_LONG/OM_DATUM_HEIGHT)` ([`open_mower.launch.py`](../open_mower/launch/open_mower.launch.py)) | `$(env)`, no default |
| `map_filename` | `map.geojson` ([`:1397`](src/mower_map_service.cpp#L1397)) | `$(env OM_MAP_FILENAME)` ([`open_mower.launch.py`](../open_mower/launch/open_mower.launch.py)) | `$(env)`, no default |

Three of these exit the process rather than degrading: a bad tolerance, a bad resolution, or absolute mode without
a datum. Since the node is launched unconditionally in `open_mower.launch`, that is a bringup failure with a
one-line cause.

**A silent data-loss path on load.** `readMapFromBagFile` pushes an area only if
`areaPerimeterTolerance == 0 || !simplifyOnLoad || simplifyArea(...)`
([`:753`](src/mower_map_service.cpp#L753)) — so with simplification enabled, an area that `simplifyArea` rejects is
**dropped without a word**. With the shipped default (`simplifyOnLoad = false`) the short-circuit skips
simplification entirely, so this only bites a machine that turns it on.

## Build and dependency notes

- **`nlohmann/json` now comes from the distro package**, `find_package(nlohmann_json REQUIRED)` against
  `nlohmann-json3-dev` (3.11.3-1 on noble), linked as `nlohmann_json::nlohmann_json`. It used to be
  fetched from GitHub at build time by `FetchContent`, pinned to v3.11.3 — the same upstream version
  the distro ships — which made every build of this package depend on network access during
  compilation. A build that phones home cannot be built in a depot.
- **Undeclared dependencies, now declared:** `tf2_geometry_msgs` and `visualization_msgs` were
  included by the source and missing from the manifest; `nlohmann` was linked and undeclared. All are
  in `package.xml` now, along with `rcl_interfaces` (needed for the untyped parameter descriptor).
- **`slic3r_wrapper` / `ClipperUtils.hpp`:** the consumer contract is written into `CMakeLists.txt` —
  the header must be **flat on the include path** (`xs/src/libslic3r/` is the include directory), and
  the unqualified names `Polygon`, `Point`, `Polygons`, `scale_`, `unscale` used by `area()` and
  `simplifyArea()` resolve only because `xs/src/libslic3r/libslic3r.h` ends with
  `using namespace Slic3r;`. **That is a source-level constraint:** packaging the classes behind a
  qualified alias changes this package's code, not just its link line. **The authoritative statement
  of what that dependency is and what it costs is the merged
  [`slic3r_coverage_planner` page](../lib/slic3r_coverage_planner/README.md)** — including that it
  comes from the `src/lib/Slic3r` **git submodule**, that the submodule is empty in a fresh worktree,
  and that `mower_map` is a second consumer of it. The consequence this page adds: the map service's
  polygon handling is entangled with the coverage planner's vendored Clipper, so a migration that
  drops or replaces the Slic3r submodule **still has to solve map geometry**, not only planning.
  **On this branch that entanglement is what blocks the node from building at all.**
- **Licence:** [`package.xml:7`](package.xml#L7) declares **CC BY-NC-SA 4.0** and the package ships **no `LICENSE`
  file** — the same finding as [`mower_msgs`](../mower_msgs/README.md), tracked as an owner question there; not
  restated and not fixed here.
- The app-facing `MapArea` twin lives in `xbot_msgs` with the same three fields and **no constants**; the values are
  defined only here ([`msg/MapArea.msg:1-4`](msg/MapArea.msg#L1)). That divergence is owned by the
  [`xbot_msgs` page](../lib/xbot_msgs/README.md) and not re-argued here.

## ROS 2

Written before the port landed; kept because the questions are still open, with the answers this
branch reached marked.

- The **OccupancyGrid is the interface to navigation**, and Nav2 gets its map from a map server rather
  than a costmap parameter — so this package either grows a map-server front end or is wrapped by one.
  **Still open.** This branch keeps publishing the grid on the same topic names with the same latching
  semantics (`TRANSIENT_LOCAL`); it does not add a map server.
- **`rosbag` has no ROS 2 equivalent**, and the code wrote a bag copy of every map on every load.
  **Answered and acted on:** the bag reader and writer are deleted, `append_maps` refuses with a named
  reason, and `autoload.bag` is no longer written. Existing field maps in `.bag` form have no reader on
  the other side; GeoJSON does. The data-migration question for any machine whose `OM_MAP_FILENAME`
  ends in `.bag` is unchanged and still needs `echo $OM_MAP_FILENAME` on the machine.
- **`grid_map` is available for some target distros and not others.** **Answered for the pinned dev
  image:** `grid_map_core` / `_cv` / `_ros` / `_msgs` are installed at the pinned version, and the
  narrow usage in the table above compiles against them. The hand-written rasteriser is not needed.
  Note the include layout: `grid_map_core` headers sit under a doubled directory while `grid_map_cv`
  and `grid_map_ros` sit under a single one — ament's include dirs cover both, and the existing
  `#include` lines resolve unchanged.
- The **exit-on-bad-parameter** behaviour and the **`$(env)`-with-no-default** launch wiring are both
  unchanged by the port and both remain bringup failures. **Confirmed on this branch:** the exit codes
  are preserved (`1` for an out-of-range tolerance or resolution, `2` for absolute mode without a
  datum or an unknown mode).
