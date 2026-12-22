# mower_logic — ROS 2 port notes (task-278)

This package was ported from catkin/Noetic to ament_cmake/Jazzy. The build-system change is
mechanical and reviewable in the diff. Three changes are **not** verifiable by reading the diff,
because they replace something the reference implementation did with a different mechanism. Each is
stated here with its evidence, at the commit that introduced it.

Working evidence (scripts, harnesses, run logs) lives under
`team/epic/epic-1-ros2/artifacts/task-278/` in the epic workspace, not in this repository.

---

## 1. Plan digest: CryptoPP → OpenSSL (proved, and the proof found a difference)

**What changed.** The mowing plan is hashed so a restart can tell whether the plan it is about to
follow is the plan the checkpoint was written for. The reference used `CryptoPP::SHA256` +
`CryptoPP::HexEncoder`. `libcrypto++` is not in the pinned ROS 2 dev image and has no rosdep key in
the released set, so the digest is computed with OpenSSL's EVP interface
(`include/mower_logic/plan_digest.h`).

**What is held fixed.** Same algorithm (SHA-256), same input bytes (the raw memory of every
`geometry_msgs::Pose` of every path, in plan order), same encoding (hex, no separator). The layout
the input bytes depend on is pinned by `static_assert`s in the header: `sizeof(Pose) == 56`, offsets
0/8/16/24/32/40/48.

**The proof.** `digest_ab.cpp` runs the reference block — copied from
`git show 0d0a23d:src/mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp`, loop body unchanged
— and `mower_logic::planDigest()` over the same 750 poses **in one process**, so the comparison is
byte-for-byte on one input rather than an assumption that two libraries agree. Run in the pinned ROS
2 dev image (`9d7b0eeb20d8`, `--platform linux/amd64`) with `libcrypto++-dev` 8.9.0 installed **for
the harness only** — the product does not link CryptoPP and `package.xml` does not declare it.

```
poses: 750   sizeof(Pose)=56   expected=56
offsets: pos.x=0 pos.y=8 pos.z=16 ori.x=24 ori.y=32 ori.z=40 ori.w=48
reference (CryptoPP) : 26D49853D71F11653A9C7EA6346E09ECF1A0DDB9087DA0E26767E81549101EA6
port      (OpenSSL)  : 26D49853D71F11653A9C7EA6346E09ECF1A0DDB9087DA0E26767E81549101EA6
bytes equal          : YES
empty plan reference : E3B0C44298FC1C149AFBF4C8996FB92427AE41E4649B934CA495991B7852B855
empty plan port      : E3B0C44298FC1C149AFBF4C8996FB92427AE41E4649B934CA495991B7852B855
AB_RC=0
python hashlib   : 26D49853D71F11653A9C7EA6346E09ECF1A0DDB9087DA0E26767E81549101EA6
matches C++ side : YES        (digest_ab.py — a third, independent implementation)
```

**What the proof caught.** The first port emitted **lower-case** hex and the comparison said `NO`:
CryptoPP's `HexEncoder` emits **upper-case**. The digest string is stored in the checkpoint and
compared against a freshly computed one to decide resume-or-replan, so its spelling is part of the
contract. Fixed in commit `9912096` (fix(mower_logic): emit the plan digest in upper-case hex).

**Side finding, recorded not acted on.** The reference source writes `byte` unqualified, which
compiled against Noetic's CryptoPP but does not compile against 8.9.0, where it is `CryptoPP::byte`.
Another reason the dependency is dropped rather than carried.

**What this does NOT prove.** That the pose *bytes* the two lines hash are equal in a live run —
that needs the same plan from the same planner on both lines, and a mowing comparison is blocked
(§5). What is proved is implementation equivalence on identical input plus the layout asserts.

---

## 2. actionlib + mbf_msgs → rclcpp_action + nav2_msgs (side by side)

There is no `actionlib` and no `mbf_msgs` on Jazzy (measured in the pinned image:
`ros-jazzy-actionlib` absent, only `actionlib-msgs`; `mbf_msgs` absent). The replacement is
`rclcpp_action` against nav2's own actions, behind the thin adapters in
`include/mower_logic/nav_adapters.h` — no behaviour tree, no nav2 bring-up copied in.

### Actions

| | reference (ROS 1) | this port (ROS 2) |
|---|---|---|
| follow a path — name | `/move_base_flex/exe_path` | `/follow_path` |
| follow a path — type | `mbf_msgs/ExePathAction` | `nav2_msgs/action/FollowPath` |
| follow a path — goal | `path`, `tolerance_from_action`, `dist_tolerance`, `angle_tolerance`, `controller` | `path`, `controller_id`, `goal_checker_id`, `progress_checker_id` |
| follow a path — result | `path`, `error_code (uint32)`, `error_string` | `std_msgs/Empty result`, `error_code (uint16)`, `error_msg` |
| follow a path — feedback | `distance_to_goal`, `speed` | `distance_to_goal`, `speed` |
| drive to a pose — name | `/move_base_flex/move_base` | `/compute_path_to_pose` (then `/follow_path`) |
| drive to a pose — type | `mbf_msgs/MoveBaseAction` | `nav2_msgs/action/ComputePathToPose` + `FollowPath` |
| drive to a pose — goal | `target_pose`, `max_replans`, `progress_time`, `controller`, `planner`, `tolerances_from_topic`, `start_tol`, `goal_tol`, `cdist_tol` | `goal`, `start`, `planner_id`, `use_start` (then the FollowPath goal above) |
| drive to a pose — result | `outcome (uint32)`, `error_code (uint32)` | `path`, `planning_time`, `error_code`, `error_msg` (then the FollowPath result) |

**Goal fields dropped, and why they are not a behaviour change here:** `angle_tolerance`,
`dist_tolerance`, `tolerance_from_action`, `max_replans`, `progress_time`,
`tolerances_from_topic`, `start_tol`, `goal_tol`, `cdist_tol`. nav2's `FollowPath` has no such
fields — tolerances live in the *goal checker* configured on the controller host
(`src/open_mower/params/nav2_controller_server.yaml`, `mower_goal_checker.controller_name:
FTCPlanner`), and the FTC plugin never read them on the ROS 1 line. The drop is marked in the
source where each was removed.

**Result-code semantics differ and the adapter bridges them:** nav2 does not abort a failed goal, it
**finishes it with `error_code != 0`**. The adapter maps that to `ABORTED`, which is what the
behaviours polled for. Without that mapping a failed path would look like success.

### Services

| reference | this port |
|---|---|
| `/move_base_flex/FTCPlanner/planner_get_progress` | `FTCPlanner/planner_get_progress` |

The ROS 2 FTC plugin registers `<plugin instance>/planner_get_progress` on its controller_server host
(`src/lib/ftc_local_planner/src/ftc_planner.cpp`, `create_service(name_ + "/planner_get_progress")`).
The **docking** instance is `DockingFTCPlanner`, so its progress service is
`/DockingFTCPlanner/planner_get_progress` — this corrects plan §12.3, which named
`/DockingPlanner/…`. Every other service name the node calls is unchanged
(`slic3r_coverage_planner/plan_path`, `mower_map_service/*`, `xbot_positioning/*`,
`xbot/register_actions`, `mower_service/*`); all are now launch parameters with those defaults.

### Consumers checked against the name change

- `src/open_mower/launch/ros2/include/_move_base.launch.py` — remaps `controller_server`'s
  `follow_path` → `/follow_path` and `planner_server`'s `compute_path_to_pose` →
  `/compute_path_to_pose`, which is what makes the node's root-level names match the servers.
- `src/open_mower/params/nav2_controller_server.yaml` — `controller_plugins: ["FTCPlanner",
  "DockingFTCPlanner"]`, so the progress-service instance name above is the one that exists.
- `src/mower_simulation` — starts `controller_server` / `planner_server` through the same include.
- **Stale names my port makes dead, not fixed by me (launch tree is another task's):**
  `src/open_mower/launch/ros2/uss_slowdown_sim.launch.py:48-49` still records
  `/move_base_flex/exe_path/goal`, `/move_base_flex/FTCPlanner/global_plan`,
  `/move_base_flex/GlobalPlanner/plan`; and `src/open_mower/launch/ros2/include/_record.launch.py:22`
  excludes `/move_base_flex/global_costmap/costmap_updates` and
  `/move_base_flex/GlobalPlanner/potential`. Those topics do not exist on this branch.

**No type was invented.** Every type named above exists in the tree: `nav2_msgs` 1.3.14 is in the
pinned image and its `FollowPath` / `ComputePathToPose` definitions are quoted from the installed
`.action` files.

---

## 3. The checkpoint store: ROS 1 bag → rosbag2 (product-visible format change)

**What changed.** The mowing checkpoint — "where I got to in this area" — was written with the ROS 1
`rosbag` C++ API to a single file `checkpoint.bag`. That API does not exist on Jazzy. The store is
now the rosbag2 C++ API (`include/mower_logic/checkpoint_store.h`), which writes a **storage
directory** named `checkpoint` (a `metadata.yaml` plus one or more chunk files; mcap is the default
storage on Jazzy).

**The store is replaced on every write, and it has to be.** The reference's
`bag.open(path, bagmode::Write)` truncated the file, and `MowingBehavior::checkpoint()` re-opens the
same path on every checkpoint — measured legal on ROS 1: three successive `rosbag.Bag(path, "w")`
opens on one path all succeed in the pinned reference image `fc4fe13be727…`. rosbag2's `Writer`
refuses an existing store directory (`Bag directory already exists (checkpoint), can't overwrite
existing bag`), and `checkpoint()` ignores the return value, so the first version of this port wrote
one checkpoint per fresh environment and failed every one after it — a restart resumed at the first
checkpoint of the first session, not the last position reached. `writeCheckpoint()` now removes the
store before opening it.

**Is it proved?** Yes, by a harness, and the harness has a negative control.
`team/epic/epic-1-ros2/artifacts/task-278/m6_checkpoint_roundtrip.cpp` calls the product's own
`writeCheckpoint()` and `readCheckpoint()` with no test double between them, compares all five
fields, writes a second checkpoint to the same store and checks the read returns the **last** one.
`--corrupt` changes one expected field on purpose and the run must report DIFFERENT and exit 1 — it
does, so the pass is not vacuous. A third instrument sits beside them: the same harness, built
against the header pinned at `0d857ec` with the include order proved from the generated
`compile_commands.json`, **fails the second write** (`Bag directory already exists (checkpoint)`,
harness exit 2) — `m6-defect-control-0d857ec-dev-278e-recreated-2026-12-06.log` in the same
directory, which is what makes the pass mean something. Transcript of the pass:
`m6-roundtrip-5df0f42-2026-12-05.log` in the same directory — that transcript was **re-stamped on
the host from `0d857ec` to `5df0f42` on 2026-12-06** (its mtime predates the fix commit by fifteen
seconds, but the pass it reports cannot come from `0d857ec`: the defect-control run just named is
that tree's answer; see `m6-roundtrip-stamp-correction-2026-12-06.md`, same directory). It also
carries the on-disk shape
(`metadata.yaml` with `storage_identifier: mcap`, chunk `checkpoint_0.mcap`) and `ros2 bag info`
against both the real store name and the name this page used to claim. What it does **not** prove is
a round-trip across a real interrupted mowing session — see §5.

**What happens to a checkpoint written by the reference.** It is **not read** by this port, and this
port's store is not readable by the reference. There is no format bridge and none is claimed. On the
first mowing session after the cutover on a machine that still has an old `checkpoint.bag`,
`restore_checkpoint()` finds no `checkpoint` store, logs it, and the area is started from the
beginning — the same code path the reference already took for a corrupt or missing checkpoint. The
mower re-plans and re-mows the area. Nothing writes to or deletes the old file; it is inert, not
migrated. Honouring an old checkpoint across the upgrade would be a separate change (read the ROS 1
bag once, seed the new store) and is not in this port.

**What did not change.** The topic name (`checkpoint`), the message name (`mower_logic/CheckPoint`),
the field order, the field types (`int32`, `string`, `int32`, `string`, `float32`) and what each
field means.

**One contract change inside the message, forced by the toolchain.** The five field names were
camelCase in the ROS 1 message. rosidl refuses a field name that is not `[a-z][a-z0-9_]*` — the cold
build failed at interface generation, not at compile:

```
Error processing 'int32 currentMowingPath' of 'mower_logic/CheckPoint':
'currentMowingPath' is an invalid field name.  It should have the pattern
'^(?!.*__)(?!.*_$)[a-z][a-z0-9_]*$'
```

So they are spelled in snake_case (`current_mowing_path`, `current_mowing_area_name`,
`current_mowing_pose_index`, `current_mowing_plan_digest`, `current_mowing_angle_increment_sum`).
There is no way to keep the old spelling and still generate the message; this is not a stylistic
rename. Consumer check: `grep -rn "CheckPoint|currentMowing" src/` outside `src/mower_logic` is
empty — no other package in the tree reads this message, so nothing downstream breaks. Commit
`9b79d48` carries it separately from the rest of the port for exactly that reason.

This is plan §12.4 option (a), and §12.4 says the choice is recorded here, at the mower_logic port.

---

## 4. Parameters: the contract, and the four deliberate changes

`cfg/MowerLogic.cfg` is kept in the tree as the record; it is no longer fed to a generator
(`dynamic_reconfigure` has no Jazzy release). The live declarations are
`mower_logic::declareParameters()` over the binding tables in
`include/mower_logic/MowerLogicConfig.h`: **61 parameters — 15 int, 33 double, 11 bool, 2 string —
with the same names, types and defaults as the `.cfg`.** The census instrument agrees:
`src/mower_logic/cfg/MowerLogic.cfg  migrated  61 pinned / 61 in tree`, and
`census.py --expect` and `plain_reads.py --expect` both exit 0 — measured at the port, when that pair
sat at `tools/config_census/` inside this tree; the owner ruling of 2026-12-21 (board task-150) moved
the instruments, the pin and the artifact to `team/epic/epic-1-ros2/tools/config_census/`, where the
round driver runs them against the worktree. The exit-0 statement above is the port's measurement; the
path it named is the instrument's then-home, not its current one.

Deliberate changes, each a product change and each named:

1. **The 33 `min`/`max` bounds in the `.cfg` are not re-enforced.** A ROS 2 parameter declaration
   has no range; out-of-range values are accepted. A value of a type this node cannot parse is a
   different matter and is not accepted — see item 4.
2. **The dynamic_reconfigure push is gone.** `mower_logic` re-reads its own parameters through a
   set-parameters callback; `monitoring` pulls the 61 values from `/mower_logic` on a 1 s timer
   instead of being pushed them. **What "pulls" means is a fetch-and-cache poll, and that shape is
   load-bearing, not tidiness.** On each tick `pollParameters()` harvests the responses that have
   *already* arrived — `harvestNames()` for the target's own declared names, `harvest()` for the
   values — hands the result to `refreshLogicConfig()`, and only then issues the next round with
   `requestParameters()`. The two clients, `commsParams` and `logicParams`, are
   `rclcpp::AsyncParametersClient`: they return futures that this node's own executor completes, and
   every read site — `logicParamBool`, `logicParamInteger`, `logicParamNumber`, `logicParamString`,
   `commsParam`, `commsParamBool` — returns an entry of the value cache through `cachedBool`,
   `cachedInteger`, `cachedNumber` or `cachedString`. **No callback in
   `src/mower_logic/src/monitoring/monitoring.cpp` waits on a service.** The only waits in the file
   are the four `rclcpp::spin_until_future_complete` calls in `main`, taken *before*
   `executor->add_node(n->get_node_base_interface())` — the one place a wait on this node is legal,
   because rclcpp's helper adds the node to a temporary executor and removes it again.
   `main` runs that startup fetch in two rounds for the reason in item 3: the value batch has to be
   restricted to names the target declares, so the names are asked for and taken first.
   **A timing consequence, because a consumer can be fooled by it:** the declared-name list must arrive
   before the value batch can be sent, so the fetched values land on the **second or third poll tick**.
   The first latched `xbot_monitoring/sensors/<id>/info` publish carries the compiled limits and is
   replaced seconds later; reading that first publish as "what the deployment configured" is wrong.

   **What the read was before, and what it measured — the old behaviour is why a healthy-looking graph
   had a silent relay in it.** The first port of this file read each value through a
   `rclcpp::SyncParametersClient` constructed *with this node*, one blocking round-trip per name, from
   the `config_timer` callback and from the sensor existence checks in every `mower/status` callback.
   A blocking client spins the node it was handed: `spin_node_until_future_complete` calls
   `executor.add_node(node_ptr)`, and that same header warns the helper "does not work recursively;
   can't call spin_node_until_future_complete inside a callback executed by an executor". The node was
   already owned by the `SingleThreadedExecutor` in `main()`, `Executor::add_node` answers the
   duplicate with `std::runtime_error`, the throw escapes the callback, and `std::terminate` makes it
   signal 6. In a product-form start of the simulation variant the launch reported it in its own lines
   — transcript
   `team/epic/epic-1-ros2/artifacts/task-295/raw/10-graph-start-before-c71c46d-660114194b14-dev-296-2026-12-06.log`:

   ```
   [ERROR] [monitoring-14]: process has died [pid 99, exit code -6, cmd '/opt/open_mower_ros/install/mower_logic/lib/mower_logic/monitoring --ros-args -r __node:=monitoring'].
   [monitoring-14] terminate called after throwing an instance of 'std::runtime_error'
   [monitoring-14]   what():  Node '/monitoring' has already been added to an executor.
   ```

   The abort is on the parameter-read path and is reached about two seconds in — the first tick of the
   1 s config timer — not minutes later. **And `respawn=True` on the `monitoring` entry in
   `launch/ros2/open_mower.launch.py` hides it.** The replacement instance, sampled at the end of an
   independent run of the same graph, was in the node list with its parameter services and **no
   publishers and no subscriptions** — that node-info block is quoted in
   `team/epic/epic-1-ros2/reviews/task-295-monitoring-executor.md` — and the line this poll prints when
   it does answer, `Monitoring received new mower_logic config`, appears **0 times** in the before-runs.
   So the latched limits the app reads stayed at the compiled table —
   `om_v_battery`'s `max_value` is `battery_full_voltage`, whose compiled default is `0.0` — and a node
   count that looked right contained a relay that published nothing. A node that stops at a parameter
   service presents exactly like that: parameter services come with the node, everything else comes
   after.

   **What the fix has been measured on, and what it has not.** It is measured with an install space
   built from the branch in the pinned ROS 2 dev image on this host, simulation variant
   (`OM_HW_SIMULATION=True`, `OM_TELEOP_ENABLED=False`). It is **not** measured in any shipped image:
   the production image built from the integration branch before this change carries the pre-fix
   binary, and nothing on this page should be read as saying the shipped mower is fixed. The
   image-side re-measurement and the remaining hardening items are on
   `team/epic/epic-1-ros2/reviews/task-295-monitoring-executor.md` and board task-298.
3. **`monitoring`'s cross-node reads change name shape.** ROS 1 had a global parameter server, so
   `monitoring` read `/mower_comms`-hosted parameters by path. ROS 2 parameters belong to a node, so
   they are read through the async client built for the node named by `comms_node_name`
   (default `/mower_comms`), and because ROS 2 parameter names cannot contain `/`,
   `mower_xesc/min_motor_rpm` is read as `mower_xesc.min_motor_rpm`. Leaf names and defaults are
   unchanged (`has_motor_temp` true, `max_pcb_temp` 0, `motor_current_limit` 0.0,
   `min_motor_rpm_critical` 2300, `min_motor_rpm` 2800, `max_motor_rpm` 3800, `max_motor_temp` 0.0,
   `min_motor_temp` 0.0). On the deployed parameter set every one of those keys is commented out in
   `comms_params.yaml`, so the deployed behaviour is the defaults either way.
   **Two things about that read are properties of the parameter service, not of this node.** It is not
   one request per name: `commsParam` / `commsParamBool` register the name in `commsWanted` and read
   `commsValues`; `requestParameters()` sends at most one batch per target per tick. And the batch is
   restricted to names the target declares — `harvestNames()` takes the target's `list_parameters`
   answer into `commsDeclared` / `logicDeclared` and `batchFor()` sends the intersection — **because a
   `get_parameters` request naming even one name the target has not declared is answered with an empty
   list, not a partial one.** An undeclared name keeps its default, which is the answer the per-name
   blocking read returned for it too. `/mower_comms` is not built on this branch, so the xesc names
   resolve to their defaults through that same path. The rule binds every cross-node reader, so it is
   written once, on [the parameter-surface page](../open_mower/params/README.md), rather than copied
   around the tree.
4. **The launch tree's string spelling is accepted, not rejected.** The launch substitutes these
   values from the environment, so they arrive as strings
   (`src/open_mower/launch/ros2/open_mower.launch.py:71`
   `"automatic_mode": om_env.defaulted("OM_AUTOMATIC_MODE", "0")`). A strictly typed declaration
   rejects that at declaration time and the node dies at startup with signal 6 — measured:

   ```
   [mower_logic-8] terminate called after throwing an instance of
                   'rclcpp::exceptions::InvalidParameterTypeException'
   [mower_logic-8]   what():  parameter 'automatic_mode' has invalid type: Wrong parameter type,
                              parameter {automatic_mode} is of type {integer}, setting it to
                              {string} is not allowed.
   [ERROR] [mower_logic-8]: process has died [pid 54, exit code -6, ...]
   ```

   The declarations therefore carry `dynamic_typing` and `readConfig()` coerces a string to the
   declared type, logging it: `parameter 'enable_mower' arrived as the string "True"; read as boolean
   true.` Names, types and defaults are unchanged; what changed is that a value the deployment wrote
   as a string is used instead of killing the node. ROS 1's parameter server typed these from YAML and
   never showed the node a string, so there is no ROS 1 behaviour to compare against.

   **Coercion is not permission to guess (review finding F2).** The first version of this port logged
   an ERROR for a value it could not parse, kept the built-in default, and started anyway. In its own
   product-graph run that fired on seven battery and charge voltages at once — 136 ERROR lines,
   because the change callback re-read the whole set — and the node mowed with
   `battery_empty_voltage = 0.0`, the threshold that decides when the mower docks to charge. The cause
   is external and real: the owner's env file writes an inline comment
   (`striga-container/striga.env:204` `OM_BATTERY_EMPTY_VOLTAGE=40 #2.5*16`, and the same shape at
   `mower.env:119`), `docker run --env-file` keeps the comment as part of the value, and the strict
   parse rejects a value whose tail is not a number. Truncating it to `40` would be worse than
   refusing it, so the parse stays strict — but the answer to an unparseable value is now:

   - **at startup**: name every such parameter with the value as it arrived, and exit **6**. The node
     does not run.
   - **at runtime** (`ros2 param set`): refuse the change — the set-parameters callback returns
     `successful = false` with the parameter and value in the reason, and neither the store nor
     `last_config` moves.

   One case is deliberately *not* fatal: the empty string. That is what
   `src/open_mower/launch/ros2/om_env.py`'s `optional()` returns for a name the deployment left
   unset, reproducing roslaunch's `$(optenv NAME)`, and the launch says so in its own log
   ("substituting the empty string, as roslaunch does"). An empty string means **not supplied**, and
   the default is the right answer; refusing to start over it would break a case the reference
   handled. A non-empty string that does not parse is the case that stops the node. The three cases
   are separated in `mower_logic::ConfigRead::rejected` and `mower_logic::isUnsetSpelling()`.

5. **`ignore_charging_current` is read from `/mower_logic` by `monitoring`** — it is not one of the
   61 `.cfg` parameters; it is a parameter the launch passes to `mower_logic` (default `false`) and
   `monitoring` reads across nodes. It is listed here so the parameter table's 61-vs-47 difference is
   not read as a missing parameter.
   **The mismatch is open, and it belongs to the launch/node pair rather than to either fix.** The
   target does not declare the name — it is absent from `/mower_logic`'s own `list_parameters` answer —
   and a `get_parameters` request naming it, alone or beside declared names in either order, is answered
   with an empty list; `get_parameter_types` is voided the same way. That is what made every batch this
   node sent come back empty, and it is why the batch is now intersected. After the intersection the
   name is dropped quietly and the reader keeps its compiled default: **`OM_IGNORE_CHARGING_CURRENT` set
   in the deployment has no effect today, and nothing logs the fact.** Whether `mower_logic` declares it
   or the launch stops supplying it — and whether one WARN per target names wanted-minus-declared — is
   board **task-298**, which is open; the launch tree already flags the mismatch in its own comment in
   the `logic` parameter dict.

6. **Service-call waits are unbounded, as the reference's — and that is the contract.**
   (Review finding F1; the bound it removes was introduced by this port, in the commit labelled
   mechanical, and was not declared here or on the package page.)

   `include/mower_logic/service_call.h` waits for a service response with **no time bound**. The
   only exits are: the response arrives, the node context goes away (shutdown), or the server
   disappears while the request is outstanding. The reference's `ros::ServiceClient::call()` blocked
   with no timeout (`0d0a23d:src/mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp:229` and
   `:246`), and the port now matches that.

   Why the bound mattered. `MowingBehavior`'s angle search issues **63** coverage-planning calls —
   `for(double test_angle = 0; test_angle < M_PI*2; test_angle += 0.1)`, counted from the loop's own
   bounds — plus the final one, **64 per mowing area**. A plan that answers later than a 10 s cap is
   not slow on this port, it is failed: the angle is silently skipped in the search, so the chosen
   mowing angle can be wrong, and on the final call the area is abandoned with
   `Error during coverage planning`. On the reference the same call waited.

   Measured, not asserted — `team/epic/epic-1-ros2/artifacts/task-278/f1_service_wait_ab.cpp` is one
   source built twice, against the capped header and the fixed header, calling a planner peer that
   answers after 15 s. The capped build returns no response at ~10 s on all three calls; the fixed
   build returns a response at ~15 s on all three. The same harness with `--interrupt-after` shows
   the unbounded wait still ending on a context shutdown, which is the property the bound was never
   needed to provide.

   Two bounds in this package are **kept**, and are declared here rather than left implicit:
   the startup service/action existence waits (`wait_for_service` / `waitServer`, 60 s each, the
   reference's own `waitForExistence(60 s)`), and the action **goal-send ack** wait in
   `include/mower_logic/nav_adapters.h` (`waitFuture`, 10 s). The second is a different family: the
   reference's actionlib `sendGoal()` does not wait at all, while `rclcpp_action` hands back a future
   for the acceptance, so the port waits for the acceptance to set the same state. A bound on a local
   handshake is not a bound on a computation. **The 10 s ack value is not measured against a live
   `controller_server` — that is named as unverified.**

   If a bound is ever wanted on a service call it is a product decision with a measured allowance per
   service — `slic3r_coverage_planner/plan_path` on a real area is the call that would need the
   number — not a default in a helper that every call site inherits.

---

## 5. What this port does NOT claim

- **No mowing comparison.** The simulation publishes blade rpm 0 while claiming mowing is enabled,
  so a blade emergency fires ~10 s into any mowing simulation. A full mowing run against the
  reference is not meaningful yet and is not claimed. Where that stops verification: the digest is
  proved on identical input (§1) but not against a live plan from both lines; the checkpoint store is
  proved to round-trip **in isolation** — by the harness named in §3, with a negative control, not
  across a real interrupted session. That claim used to be unsupported: it was written before any
  harness existed. The harness is the correction, and the sentence is kept here so the reader knows
  which half is proved and which is not.
- **No hardware variant.** Everything measured is in the pinned amd64 dev image.
- **No arm64.** `:jazzy` resolves to an arm64 image on this host; every run here pins
  `--platform linux/amd64` and the image id.
- **Nothing downstream of unported packages.** `mower_comms` and `xbot_monitoring` are still catkin
  and not built on this branch, so behaviour that depends on them is not verified.

---

## 6. Docs this port invalidates

- `src/mower_logic/README.md` — describes the dynamic_reconfigure GUI workflow
  (`rqt_reconfigure`) and the ROS 1 build.
- `src/mower_logic/src/mower_logic/behaviors/README.md` — describes the ROS 1 behaviour wiring,
  including the `move_base_flex` action names.

Both still describe the reference. They were not rewritten here; the port's contract is this file.

---

## 7. The shutdown pattern: what was measured, and where the second timing could not be measured

The pattern this port follows: bounded waits, and before every exit path release the executor, then the
subscriptions and publishers, then the parameter callback and service server, then the clients and the
action adapters, then the node. The failure mode it removes is a node that resumes inside a wait after
the signal handler invalidates the context, keeps creating entities on that context, throws an uncaught
`RCLError` and dies with signal 6.

`finish()` is the single exit path in `mower_logic.cpp`; `run()` is wrapped by `main()` with a catch for
`RCLError` and `std::exception`, both routed through it.

**Case A — interrupt during the bounded startup wait. Measured twice, in two different waits.**

Standalone, no graph. The node is inside its first startup wait when SIGINT arrives; it is run as
`/ws/install/lib/mower_logic/mower_logic` so the exit code is the node's own, not a wrapper's:

```
[INFO] [mower_logic]: [mower_logic] Got all services
[INFO] [mower_logic]: [mower_logic] Subscribed to all topics
[INFO] [mower_logic]: [mower_logic] Waiting for a status message
[INFO] [rclcpp]: signal_handler(SIGINT/SIGTERM)
NODE_RC_A=1
```

Exit code **1** — the node's own `finish(1)`. The wait loop re-checked the context and came out. No
`RCLError`, no abort.

In the product graph, same timing, a different wait (service/action discovery):

```
[mower_logic-8] [INFO] [rclcpp]: signal_handler(SIGINT/SIGTERM)
[mower_logic-8] [ERROR] [mower_logic]: [mower_logic] startup interrupted by an rcl error:
                rcl node's context is invalid
[ERROR] [mower_logic-8]: process has died [pid 68, exit code 4, ...]
```

Exit code **4** — the catch, then `finish(4)`. The same graph, one commit earlier, gave
`exit code -6` for this node. That before/after is the shutdown-pattern proof: the exception still
happens, it is no longer uncaught, and the releases run.

**Case B — interrupt after startup completed. NOT measured, and here is what stops it.**

The node never reaches the end of its startup on this branch, in any configuration tried. Startup ends
at `[mower_logic]  Got all servers, we can mow`, which needs the map service, the planner, the mower
service and both navigation action servers alive. In the product simulation graph they are not:

```
[mower_comms_sim-1]   what():  failed to initialize rcl: Couldn't parse params file:
                               '--params-file /data/mower_params/comms_params.yaml'.
                               Error: Cannot have a value before ros__parameters at line 6
[xbot_positioning-6]  what():  ... '--params-file /data/mower_params/localization.yaml'.
                               Error: Cannot have a value before ros__parameters at line 8
[twist_mux-10]        what():  ... twist_mux_topics.yaml. Error: Sequences can only be values and not
                               keys in params. Error at line 9
[ERROR] [mower_map_service-7]: process has died [pid 67, exit code 2, ...]
[ERROR] [slic3r_coverage_planner-9]: process has died [pid 74, exit code -6, ...]
```

The first two are mechanism B from task-275: the deployed parameter files are ROS 1 YAML without a
`ros__parameters:` header, so `rcl_init` throws `RCLInvalidROSArgsError` and the node aborts. Wrapping
those files in `/**: ros__parameters:` for a measurement attempt moved the error but not the outcome —
the files need a real conversion, which is the deployed-parameters task, not this one.

**The third death in that block is a different mechanism, and the paragraph above was wrong to include it.**
The multiplexer's table is an in-tree file, not a deployed one, and when that log was written it was ROS 1
shaped in two ways at once: **no** `twist_mux: ros__parameters:` selector envelope, and its inputs
written as a **sequence** of `-` entries under `topics:`. The parser's own pointer — `Error at line 9` — is
the first `-` under `topics:`, which is why that message names sequences rather than the missing header; the
other half has its own words, `Cannot have a value before ros__parameters`, and the conversion had to fix
both. The file now carries the envelope, one map entry per input under `topics:` (`navigation`, `antislip`,
`uss`, `logic`) and `use_stamped: false` — the switch that decides the message type on the graph's only
velocity path, coupled to nav2's `enable_stamped_cmd_vel`; both are written on
[the parameter-surface page](../open_mower/params/README.md). The quoted log above is kept byte-for-byte as
the run that produced it, `Error at line 9` included: those are the parser's words about a file that no
longer has that shape, not a citation this page stands on.

`mower_comms` and `xbot_monitoring` are still catkin and not built at all.

So the interrupt-after-startup timing stays unmeasured rather than simulated. What would unblock it, in
order: the deployed parameter files converted for ROS 2; `mower_map_service` and
`slic3r_coverage_planner` starting without dying; and the blade-rpm simulation defect (mowing enabled
while blade rpm reads 0 → blade emergency ~10 s in). Until then no mowing comparison is claimed.

## 8. Build evidence: which compile claims rest on a captured log, and which are inference

Several commit messages on this branch end with a colcon summary line. They are not all the same kind
of statement, and one of them was not what it appeared to be.

`56b18b9` ends: `Incremental build: Summary: 1 package finished [1min 8s], BUILD_RC=0.` That summary
line is `build-mower_logic-14.log`, whose mtime is **19:35:02**; `56b18b9` was committed at
**19:43:12**, and no `build-mower_logic-15.log` exists. So the last *captured* compile of this package
before that commit is of the tree at `cf2f89e`, not of the sources `56b18b9` changed.

Stated plainly, because the alternative is letting a reader infer it: **the compile of `56b18b9`
and of each individual intermediate commit after it is a per-commit inference.** The compile of
the **tip tree** is not inference any more — it is a capture, the second cold pass listed below.
What once stood in for that evidence was a line attributed to the wrong run: `Finished <<<
mower_logic [0.80s]` is not from a tip run at all — it is `runner-tip-8101b99.log`, an
**incremental** run at the round-1 tip `8101b99` (`Summary: 15 packages finished [5.47s]`, no
host stamp), a no-op in a different tree. A no-op line from another tree is not a compile log,
and it was not stamped with the SHA it was made to describe.

What is on the record, as captures:

- a cold `./docker/branch-check.sh` run at the merge commit `9e03b05`, 11 steps, every step exit 0,
  `Summary: 15 packages finished` — `runner-cold-9e03b05-dev278c-2026-12-05.log`;
- cold runs at `c4a0d4f` and at this branch's tip, each with the SHA stamped from the host
  **before** the build and kept in the log's own header —
  `runner-cold-c4a0d4f3a7302aa5e38fb88e8a9276c6a1d9995d-2026-12-05.log`
  (`Finished <<< mower_logic [1min 16s]`) and
  `runner-cold-0c6f8203ee977e8c5f650936f979977d26e6b161-2026-12-05.log`
  (`Finished <<< mower_logic [1min 39s]`). Both compile trees that contain everything from
  `56b18b9` forward, so those sources compile; what remains inference is narrower than the old
  sentence said — no capture exists of an **individual** intermediate commit, alone, built by
  itself.

The correction is procedural and it is the contract's own rule (rule 18: the developer owns compile
verification): stamp the SHA before the build, keep the log, and do not let a summary line from an
earlier tree stand in for a compile of the tree a commit actually contains. Where that was not done,
say so rather than leaving the quote to be read as something it is not.
