# mower_map — the persistence layer, and the grid the planners actually navigate on

**Tier: contract.** This package is the far side of two things wave 1 documented from the near side: the RTCM 1005
gate that decides whether a map can be created at all, and the `xbot_msgs/Map` payload the app draws. It is also
the source of the occupancy grid both navigation costmaps consume. The package had no `README.md`.

## The twelve services

All advertised on the global node handle under `mower_map_service/…`
([`src/mower_map_service.cpp:1409-1420`](src/mower_map_service.cpp#L1409)) — note the node is *named* `map_service`
in the launch ([`open_mower.launch:18`](../open_mower/launch/open_mower.launch#L18)) while its service and topic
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
is the one that survives the migration. **Owner decision this page does not make:** stop writing the bag copy, or
keep it as an export.

**The verdict, stated plainly because the migration estimate depends on it:** a bag is a **storage format** in this
package, not a test fixture. Any deployed machine whose `OM_MAP_FILENAME` ends in `.bag` has its map in a container
with no reader on the other side of the migration, so this package carries a **data-migration** task (convert
`.bag` maps to GeoJSON) in addition to a code port. Machines already on `.geojson` do not. Which ones are which is
a running-machine question — `echo $OM_MAP_FILENAME` — not a repository one.

**Where the files live.** `map_filename` defaults to the **relative** path `map.geojson`
([`:1397`](src/mower_map_service.cpp#L1397)), and the launch sets it from `$(env OM_MAP_FILENAME)`
([`open_mower.launch:21`](../open_mower/launch/open_mower.launch#L21)) — **`$(env)` with no default**, so roslaunch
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
| `grid_map_filters` | **no — phantom component** | in `find_package(catkin REQUIRED …)` ([`CMakeLists.txt:27`](CMakeLists.txt#L27)) and `package.xml:19`, never included |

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
| `areaPerimeterTolerance` | 0.05 ([`:107`](src/mower_map_service.cpp#L107)) | **commented out** ([`open_mower.launch:19`](../open_mower/launch/open_mower.launch#L19)) | out of range `[0-1]` ⇒ `ROS_FATAL` + `return 1` ([`:1345-1347`](src/mower_map_service.cpp#L1345)) |
| `mapResolution` | 0.1 m ([`:108`](src/mower_map_service.cpp#L108)) | **commented out** ([`open_mower.launch:20`](../open_mower/launch/open_mower.launch#L20)) | out of range `(0-1]` ⇒ `ROS_FATAL` + `return 1` ([`:1353-1355`](src/mower_map_service.cpp#L1353)) |
| `simplifyOnLoad` | false ([`:109`](src/mower_map_service.cpp#L109)) | not set | see the load-time drop below |
| `mode` | `"absolute"` ([`:1370`](src/mower_map_service.cpp#L1370)) | `absolute` unless `OM_USE_RELATIVE_POSITION` ([`open_mower.launch:22-23`](../open_mower/launch/open_mower.launch#L22)) | absolute mode **requires** `datum_lat/long/height` or the node exits with code 2 ([`:1378-1382`](src/mower_map_service.cpp#L1378)) |
| `datum_lat/long/height` | none | `$(env OM_DATUM_LAT/OM_DATUM_LONG/OM_DATUM_HEIGHT)` ([`open_mower.launch:24-26`](../open_mower/launch/open_mower.launch#L24)) | `$(env)`, no default |
| `map_filename` | `map.geojson` ([`:1397`](src/mower_map_service.cpp#L1397)) | `$(env OM_MAP_FILENAME)` ([`:21`](../open_mower/launch/open_mower.launch#L21)) | `$(env)`, no default |

Three of these exit the process rather than degrading: a bad tolerance, a bad resolution, or absolute mode without
a datum. Since the node is launched unconditionally in `open_mower.launch`, that is a bringup failure with a
one-line cause.

**A silent data-loss path on load.** `readMapFromBagFile` pushes an area only if
`areaPerimeterTolerance == 0 || !simplifyOnLoad || simplifyArea(...)`
([`:753`](src/mower_map_service.cpp#L753)) — so with simplification enabled, an area that `simplifyArea` rejects is
**dropped without a word**. With the shipped default (`simplifyOnLoad = false`) the short-circuit skips
simplification entirely, so this only bites a machine that turns it on.

## Build and dependency notes

- **`nlohmann/json` is fetched from the internet at build time**, pinned to v3.11.3 by `FetchContent`
  ([`CMakeLists.txt:6`](CMakeLists.txt#L6)) and linked as `nlohmann_json::nlohmann_json`
  ([`:187`](CMakeLists.txt#L187)). An air-gapped or proxy-only build needs that URL reachable — a different route
  from the pinned `ExternalProject_Add` the GPS driver uses for NemaTode
  ([merged GPS page](../lib/xbot_driver_gps/README.md)).
- **Undeclared dependencies:** `tf2_geometry_msgs` ([`:55`](src/mower_map_service.cpp#L55)) and
  `visualization_msgs` ([`:26`](src/mower_map_service.cpp#L26)) are included but not in
  [`package.xml`](package.xml#L13); nlohmann is linked but not declared as a catkin/rosdep dependency.
- **`slic3r_wrapper` / `ClipperUtils.hpp`:** `mower_map` includes
  [`ClipperUtils.hpp`](src/mower_map_service.cpp#L23) and depends on `slic3r_wrapper`
  ([`package.xml:22`](package.xml#L22), [`CMakeLists.txt:31`](CMakeLists.txt#L31)). **The authoritative statement of
  what that dependency is and what it costs is the merged
  [`slic3r_coverage_planner` page](../lib/slic3r_coverage_planner/README.md)** — including that it comes from the
  `src/lib/Slic3r` **git submodule** and that `mower_map` is a second consumer of it. The consequence this page
  adds: the map service's polygon handling is entangled with the coverage planner's vendored Clipper, so a
  migration that drops or replaces the Slic3r submodule **still has to solve map geometry**, not only planning.
- **Licence:** [`package.xml:7`](package.xml#L7) declares **CC BY-NC-SA 4.0** and the package ships **no `LICENSE`
  file** — the same finding as [`mower_msgs`](../mower_msgs/README.md), tracked as an owner question there; not
  restated and not fixed here.
- The app-facing `MapArea` twin lives in `xbot_msgs` with the same three fields and **no constants**; the values are
  defined only here ([`msg/MapArea.msg:1-4`](msg/MapArea.msg#L1)). That divergence is owned by the
  [`xbot_msgs` page](../lib/xbot_msgs/README.md) and not re-argued here.

## ROS 2

- The **OccupancyGrid is the interface to navigation**, and Nav2 gets its map from a map server rather than a
  costmap parameter — so this package either grows a map-server front end or is wrapped by one.
- **`rosbag` has no ROS 2 equivalent**, and the code writes a bag copy of every map on every load
  ([`:1046-1047`](src/mower_map_service.cpp#L1046)). Existing field maps in `.bag` form have no reader on the other
  side; GeoJSON does. That is the migration question nobody has asked yet, and the answer above is the evidence for
  it.
- **`grid_map` is available for some target distros and not others**; the actual usage is narrow (table above), so
  a hand-written rasteriser is a live option rather than a last resort.
- The **exit-on-bad-parameter** behaviour and the **`$(env)`-with-no-default** launch wiring are both unchanged by
  the port and both remain bringup failures.
