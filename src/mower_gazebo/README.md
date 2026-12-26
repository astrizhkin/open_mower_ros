# mower_gazebo — the gazebo sim side of the mower

Status: **M2 pose mirror** (board task-158 M1 skeleton + board task-160 M2, `team/epic/epic-3-gazebo/PLAN-v2.md` §1 M2): the gazebo-ON posture now runs the gz server + the **pose_mirror** node (first C++ of the epic), which mirrors the mower graph's applied pose into a Gazebo model of `mower` — kinematic only, no physics-driven motion of the model. The five ToF sensor blocks (depth-camera primitive, 54x42 zones at full res — ST VL53L9CX class, datasheet DS14879 rev 9, `PLAN-v2` §6) attach in M3.

What ships here:

- `urdf/urdf-sim.xml` — the **sim URDF**: a complete copy of the STRIGA hardware URDF plus the
  five `tof_0..4` links/joints at the exact `uss_0..4` transforms (owner Q3: the five ToF
  lidars sit "on a same places 5x uss now").
- `launch/sensors.launch.py` — the include target of the product graph's `gazebo` posture.
  M2: starts the gz server (`gz sim -s -r --headless-rendering`, packaged world) + pose_mirror
  (+ optional operator GUI client / rviz, both non-default). NO bridge of any kind in M2 —
  gz publishes NO TF/odom/clock into ROS (plan §2 step 5; wall-time posture, `acceptance/T158` §7).
- `src/pose_mirror.cpp` + `include/mower_gazebo/pose_geometry.hpp` — the mirror node: single
  pose source `/xbot_positioning/odom_3d_out` (frames + quaternion validated, impossible poses
  rejected), `T_world_model = T_world_map × T_map_base_link` applied at spawn and every update
  (T_world_map = identity default, parameters for the fixed-offset case), persistent
  gz-transport client, 30 Hz one-in-flight keep-latest `set_pose`, verification on the
  **world pose stream** (the Boolean reply is a diagnostic, never the gate — U-4 rule),
  applied-pose pair published (ROS stamp + gz sim time), restart = rediscover/recreate/
  resume at the current pose. It also carries the M2 **model loader**: renders
  `models/mower.sdf.in` from the transient `robot_description` (fails clearly if a requested
  mount is absent), spawns once via the UserCommands create service.
- `models/mower.sdf.in` — the mower model TEMPLATE (single rigid link, visible box placeholder,
  NO collisions, NO plugins, labelled 20.0 kg placeholder inertial — the mass decision record
  is in its comment + `acceptance/T160/FINDINGS.md` §6).
- `test/test_pose_geometry.cpp` — the pose-geometry contract test (plan §1 row 8): the compose
  product, the identity default, the fixed-offset arithmetic M6 must reproduce, and the
  reject-impossible validation. No gz linkage, so it runs in every build environment.
- `worlds/obstacles.sdf` — starter world (physics/user-commands/scene-broadcaster/sensors-ogre2,
  ground, light, one wall, one offset box). Random seeded obstacles: M4; geojson world: M6.
- `config/` — placeholder for the M3 bridge table (see [config/README.md](config/README.md)).

## Runbook (R3 rule: every gz invocation runs in the SOURCED ROS environment)

- Combined posture (the guarded one): `OM_HW_SIMULATION=True ros2 launch open_mower open_mower.launch.py gazebo:=true`
  — the `gazebo` arg refuses the hardware profile rc1 (`gazebo-on-hardware-profile`) before any
  node starts, and includes this package's entry ONLY in the enabled branch.
- Debug posture (same container, a mower graph ALREADY running — never start a second graph):
  `ros2 launch mower_gazebo sensors.launch.py [world:=… world_name:=obstacles gui:=false rviz:=false sensors:=0,1,2,3,4]`
- The gazebo-ON expectation set (D-10 — lives EPIC-side, never in the pinned gazebo-OFF lists):
  nodes `gz_sim_server`, `pose_mirror`; pose_mirror publishes `~/applied_pose` (map-frame,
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
