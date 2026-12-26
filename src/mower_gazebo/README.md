# mower_gazebo — the gazebo sim side of the mower

Status: **M1 skeleton** (board task-158, `team/epic/epic-3-gazebo/PLAN-v2.md` §1 M1): launch
entry + sim assets only, nothing compiles, nothing runs yet. The gz server, the spawn and the
ROS↔gz bridge fill in M2; the five ToF sensor blocks (depth-camera primitive, 54x42 zones at
full res — ST VL53L9CX class, datasheet DS14879 rev 9, `PLAN-v2` §6) attach in M3.

What ships here:

- `urdf/urdf-sim.xml` — the **sim URDF**: a complete copy of the STRIGA hardware URDF plus the
  five `tof_0..4` links/joints at the exact `uss_0..4` transforms (owner Q3: the five ToF
  lidars sit "on a same places 5x uss now").
- `launch/sensors.launch.py` — the include target of the product graph's `gazebo` posture.
  M1 placeholder: declares its argument surface, starts nothing.
- `worlds/obstacles.sdf` — starter world (physics/user-commands/scene-broadcaster/sensors-ogre2,
  ground, light, one wall, one offset box). Random seeded obstacles: M4; geojson world: M6.
- `config/` — placeholder for the M3 bridge table (see [config/README.md](config/README.md)).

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

- `CMakeLists.txt` runs `find_package(ament_cmake)` ONLY — that is what lets the dev-pin
  chain build this package with zero gz on the image (see the CMake comment).
- Headless prod never builds or resolves it: `docker/Dockerfile` excludes `mower_gazebo`
  from the kept set and the main build (`--packages-ignore`); the desktop twin **ships** it.
  The pair-round install delta this creates is recorded in
  `team/epic/epic-3-gazebo/acceptance/T158/FINDINGS.md`.
- No `COLCON_IGNORE` marker is committed here or anywhere in the tree — the package-state
  census hard-fails one on a package it lists as built.
