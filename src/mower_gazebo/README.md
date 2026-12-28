# mower_gazebo — the gazebo sim side of the mower

Status: **M3a sensors + z-debt Option B** (board task-158 M1 skeleton + task-160 M2 pose
mirror + task-164 M3a, `team/epic/epic-3-gazebo/PLAN-v2.md` §1): the gazebo-ON posture runs
the gz server + **pose_mirror** (mirrors the mower graph's applied pose into the Gazebo
`mower` model; since M3a the model carries REAL chassis collision — owner Option B, world
contact: it rests at half-height, measured in `acceptance/T164/raw/04`) and injects the five
ToF sensor blocks (depth-camera primitive, 54x42 zones at full res — ST VL53L9CX class,
datasheet DS14879 rev 9, `PLAN-v2` §6; pin-measured config record `acceptance/T164/raw/09`)
via the model template, one-way GZ→ROS clouds via `ros_gz_bridge`, and the
**tof_cloud_adapter** that publishes the D-3 wire `/mower/tof_<i>/points` (frame `tof_<i>`).
The sim URDF also lands the kdl root-inertia fix (R160 F-3 — inertial moved to an identity
leaf; see the drift section — this is the SECOND named sim-vs-hardware divergence).

What ships here:

- `urdf/urdf-sim.xml` — the **sim URDF**: a complete copy of the STRIGA hardware URDF plus the
  five `tof_0..4` links/joints at the exact `uss_0..4` transforms (owner Q3: the five ToF
  lidars sit "on a same places 5x uss now").
- `launch/sensors.launch.py` — the include target of the product graph's `gazebo` posture.
  M3a: starts the gz server (`gz sim -s -r --headless-rendering`, packaged world) + pose_mirror
  + the ONE bridge process (`ros_gz_bridge parameter_bridge`, rows rendered from
  `config/bridge.yaml`) + `tof_cloud_adapter` (+ optional operator GUI client / rviz with the
  `config/mower_gazebo.rviz` preset skeleton, both non-default — task-168: `gui:=true` now
  starts the OWNER client `gz sim -v4 --render-engine-gui ogre`, verbosity level
  `OM_GZ_GUI_V` default 4; it needs DISPLAY+X11, headless its death is one launch ERROR
  line and the graph runs on — `team/epic/epic-3-gazebo/GUI-VIEWING.md` Kit D + acceptance/T168). The bridge stays ONE-WAY
  GZ→ROS and carries NOTHING but the five clouds — NO clock/TF/odom bridge (plan §2 step 5;
  wall-time posture, `acceptance/T158` §7).
- `src/pose_mirror.cpp` + `include/mower_gazebo/pose_geometry.hpp` — the mirror node: single
  pose source `/xbot_positioning/odom_3d_out` (frames + quaternion validated, impossible poses
  rejected), `T_world_model = T_world_map × T_map_base_link` applied at spawn and every update
  (T_world_map: x/y/yaw identity default, parameters for the fixed-offset case — the Z slot's
  default reads `OM_GZ_T_WORLD_MAP_Z` from the environment, and the **default posture is
  world floor == map floor: the datum default is 0.0 UNCHANGED** (owner refinement, board
  task-165, 2026-12-28, superseding the pairing draft). The launch tree asserts the mower at
  its claimed height (`OM_SIM_INITIAL_POSE_Z` default **+0.5** — "the mower is asserted half
  a metre above"), the mirror's z is **physics-owned after the first stream sample** (each
  re-assert carries the entity's own stream-truth z, never a forced plane), and the model
  **free-drops and rests flush on the world floor via the collision contacts** — the
  owner-visible "drops half a metre and rests"; the flush rest plane +0.025 =
  `z_rest_offset` is measured (T164 raw/04/16/17), and the drop trajectory is T165 leg1.
  The datum knob is set **only when the built world floor differs from the map plane**:
  `OM_GZ_T_WORLD_MAP_Z = (world floor height in map frame) − sim start z`, which bounds the
  fall by asserting the mower flush on that floor (M6 geojson-built world → difference 0 →
  stays 0.0; that is also the M6 world-generator note). Bench instance: the field
  localization carries ~30 m site elevation in the map z, so bench sets the pair
  `OM_SIM_INITIAL_POSE_Z=30.0` + `OM_GZ_T_WORLD_MAP_Z=-30.0` — composed z lands flush, no
  drop (raw/47 spawned at 30 m when neither said anything), persistent
  gz-transport client, 30 Hz one-in-flight keep-latest `set_pose`, verification on the
  **world pose stream** (the Boolean reply is a diagnostic, never the gate — U-4 rule),
  applied-pose pair published (ROS stamp + gz sim time), restart = rediscover/recreate/
  resume at the current pose. It also carries the M2 **model loader**: renders
  `models/mower.sdf.in` from the transient `robot_description` (fails clearly if a requested
  mount is absent), spawns once via the UserCommands create service. M3a adds: **sensor-block
  injection** at the `__TOF_SENSORS__` sentinel (poses resolved from the active
  robot_description's `base_to_tof_<i>` origins; parameters `sensors`/`tof_*`), the **F-6
  presence watchdog** (entity-absent-in-a-LIVE-stream, pure logic in
  `include/mower_gazebo/presence.hpp`; create refusals and absence events counted in
  `~/status`), and a ~2 Hz create-attempt throttle (the T160 raw/30 mini-storm lesson).
- `src/tof_cloud_adapter.cpp` + `include/mower_gazebo/stamp_match.hpp` — the D-4 relay (QoS: RELIABLE keep_last(5) end to end — measured rule: the bridge publishes
  the bridged clouds reliable at this pin and a best-effort end never pairs with it, raw/45-47):
  rewrites the bridge's measured gz-entity-path frame_id (`mower/base_link/tof_<i>` at this
  pin, raw/09) to `tof_<i>`, renames to the D-3 name `/mower/tof_<i>/points`, re-stamps with
  the ROS stamp of the latest applied pose AT/BEFORE the gz capture (unmatched/stale dropped
  with counters, sim-clock reversal clears the pairing), corrects `is_dense` (gz lies at
  this pin — raw/09), sensor-data QoS end to end. No gz linkage.
- `models/mower.sdf.in` — the mower model TEMPLATE (single rigid link, labelled 20.0 kg
  placeholder inertial — the mass decision record is in its comment +
  `acceptance/T160/FINDINGS.md` §6). M3a (owner Option B, world contact): carries the chassis
  **collision** (same primitive as the visual and the sim URDF: 0.60×0.60×0.25 @ 0 0 0.1) and
  the `__TOF_SENSORS__` injection sentinel; the M2 "no collisions" paragraph is superseded in
  the file itself, and the measured rest/teleport numbers are `acceptance/T164/raw/04`
  (+ time-series + re-settle + flush-hold: raw/16/17). The mirror therefore commands the
  FLUSH rest plane, not z=0: parameter `z_rest_offset` (default 0.025 = the collision box's
  own half-gap) — naive z=0 streamed at product cadence pins the chassis ~24 mm INTO the
  ground (raw/16 PHASE B) and needs ~23 s to climb back (raw/16 PHASE C); flush-commanded
  spawn holds dead flat (raw/17: n=2297, spread 0.00000).
- `test/test_pose_geometry.cpp` — the pose-geometry contract test (plan §1 row 8): the compose
  product, the identity default, the fixed-offset arithmetic M6 must reproduce, and the
  reject-impossible validation. `test/test_m3_logic.cpp` — the M3a seam test (F-6 presence
  edges + D-4 stamp-pairing/staleness/reversal). Both header-only logic, no gz linkage, so
  they run in every build environment.
- `worlds/obstacles.sdf` — starter world (physics/user-commands/scene-broadcaster/sensors-ogre2,
  ground **with collision** (measured, raw/04 — Option B rests on it), light, one wall, one
  offset box). Random seeded obstacles: M4; geojson world: M6.
- `config/bridge.yaml` — the ONLY bridge table in the product graph: five one-way GZ→ROS
  cloud rows (names = the pin's default gz naming; rename is the adapter's job). D-3.
- `config/nav2_local_costmap_gazebo.yaml` — the SANCTIONED sim-only costmap overlay
  (PLAN-v2 D-7): appends ObstacleLayer + the five D-3 observation sources; wired ONLY on the
  gazebo-ON posture by `open_mower/launch/include/_move_base.launch.py` — the hardware yamls
  are byte-unchanged by construction (the OFF posture re-appends the base file itself).
- `config/mower_gazebo.rviz` — preset SKELETON (TF + the five clouds); full preset M5.

## Runbook (R3 rule: every gz invocation runs in the SOURCED ROS environment)

- Combined posture (the guarded one): `OM_HW_SIMULATION=True ros2 launch open_mower open_mower.launch.py gazebo:=true`
  — the `gazebo` arg refuses the hardware profile rc1 (`gazebo-on-hardware-profile`) before any
  node starts, and includes this package's entry ONLY in the enabled branch.
  Owner's window posture (task-168): add `gui:=true` — starts the GUI client with the owner's
  args (`gz sim -v4 --render-engine-gui ogre`); needs DISPLAY+X11 (the bench compose carries
  DISPLAY + ~/.Xauthority), and headless its death is one launch ERROR line, graph unaffected.
- Debug posture (same container, a mower graph ALREADY running — never start a second graph):
  `ros2 launch mower_gazebo sensors.launch.py [world:=… world_name:=obstacles gui:=false rviz:=false sensors:=0,1,2,3,4]`
- The gazebo-ON expectation set (D-10 — lives EPIC-side, never in the pinned gazebo-OFF lists):
  nodes `gz_sim_server`, `pose_mirror`, `mower_gz_bridge`, `tof_cloud_adapter`; on the wire the
  five D-3 clouds `/mower/tof_<i>/points` (frame `tof_<i>`), pose_mirror's applied-pose pair
  feeds the adapter's §2.6 re-stamping; the overlay is live only with the product-form start
  (`gazebo:=true`), and that posture now auto-selects the sim URDF (`_move_base` M3a note —
  OM_EXT_URDF pre-set still wins); pose_mirror publishes `~/applied_pose` (map-frame,
  stamped with the SOURCE ROS stamp), `~/applied_pose_gz` (gz sim time), `~/ready`,
  `~/applied_pose_age`, `~/status` (the counter line: sent/dropped/verify/lag/RTF inputs —
  raw numbers, not verdicts). The model's presence is judged ONLY on the gz world pose stream
  `/world/<world>/pose/info` (`gz topic -e` on the same sourced env, container), never on
  `gz model --list` / scene introspection (U-4 rule).
- gz versions at this pin (recorded, do not carry): gz-sim 8.11.0 vendored, gz-transport 13.x,
  gz-msgs 10.x — the dev-pin/twin pairing evidence is `acceptance/T160/raw/03–10`.

## The two-URDF drift (why this file exists twice, and what keeps them joined)

The hardware line reads `src/open_mower/params/hardware_specific/STRIGA/urdf.xml` — a
**params-tree** file, mounted as data (`PARAMS_PATH`), and the owner's copy under
`striga-container*/mower_params*` is read-only. The sim graph needs the same robot **plus**
the `tof_*` frames, reachable as an installed package asset (`OM_EXT_URDF` compatibility
leg, board task-158 (D)). Merging them would make the shipping params file carry sim-only
frames; that was not chosen — so there are two files, and they drift unless someone says so.

**Re-sync procedure (run it whenever either file's mounts move):**

1. From the hardware file, read the live `<origin .../>` line of each
   `base_to_uss_0..4` joint (commented `<!--origin .../-->` alternates are calibration
   history — ignore them; they are deliberately not mirrored).
   **Two named divergences are already licensed** (M3a, board task-164): the `tof_*` block,
   and the kdl root-inertia fix — the sim file's root `base_link` has NO `<inertial>`; the
   20.0 kg sits on an identity leaf `chassis_mass` (kdl_parser refuses a root inertia; the
   dummy-root alternative would collide with the map→base_link chain xbot owns; full record
   at the edit site + `acceptance/T164`). Step 3's "diff is just that block" reading becomes
   "…plus the inertial relocation". Propagating the fix to the HARDWARE file is an owner
   decision (the warning fires there too — logged as a carry), never a silent copy-back.

2. The sim file's `base_to_tof_i` joints must carry the identical line, byte for byte.
   The check M1 used is exactly that line-for-line diff —
   `grep -A4 'base_to_uss_[0-4]' …` against `grep -A4 'base_to_tof_[0-4]' …`, five `EQUAL`
   answers; raw proof: `team/epic/epic-3-gazebo/acceptance/T158/raw/` capture 11.
3. Any non-mount change to the hardware URDF (new link, changed visual) is copied into the
   sim file wholesale **above** the `tof` block; the `tof` block stays appended at the end so
   the diff of the two files is always just that block plus this file's provenance comment.

A standing re-sync **check** script (a tool that fails when the five origin lines diverge) is
the natural next step and is logged as an M-later candidate (board task-158 wording); until
it exists, step 2 is the procedure and the raw/11 capture form is the test.

## Rules this package lives under

- M1 posture (historical): `CMakeLists.txt` ran `find_package(ament_cmake)` ONLY — that is what
  let the gz-free dev-pin chain build the assets-only package. M2 changed it BY RULING: the dev
  recipe (docker/dev/Dockerfile, one apt step) declares `ros-jazzy-gz-transport-vendor` +
  `ros-jazzy-gz-msgs-vendor` (lead ruling 2026-12-26, option (a) of the BLOCKED-choice in
  `acceptance/T160` FINDINGS §5), so the chain COMPILES `pose_mirror` every run and
  `find_package(gz-transport13 REQUIRED)` goes RED, not quiet, where gz is absent.
- Headless prod never builds or resolves it: `docker/Dockerfile` excludes `mower_gazebo`
  from the kept set and the main build (`--packages-ignore`); the desktop twin **ships** it.
  The pair-round install delta this creates is recorded in
  `team/epic/epic-3-gazebo/acceptance/T158/FINDINGS.md` (prod delta ZERO unchanged by M2 — the
  exclusion stands, `acceptance/T160` gate record).
- No `COLCON_IGNORE` marker is committed here or anywhere in the tree — the package-state
  census hard-fails one on a package it lists as built.
