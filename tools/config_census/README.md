# `tools/config_census` — the pinned reconfigure surface, and a checker for it

**Tier: contract tooling.** This directory observes the packages it censuses. It contains no code from them
and changes none of them.

```bash
python3 tools/config_census/census.py            # per-file table + total
python3 tools/config_census/census.py --expect   # exit 1 if the tree moved off the pinned numbers
python3 tools/config_census/census.py --json tools/config_census/census.json
python3 tools/config_census/check_drift.py --selftest          # prove the checker can fail
python3 tools/config_census/check_drift.py --node mower_logic  # live graph (never run yet - see Status)
```

Stdlib-only Python. No pip, no rospy — the live path shells out to `rosparam`.

---

## ⚠ This is a FLOOR, not a count of the configuration surface

**Read this before quoting the number 134 anywhere.** The census pins the **`dynamic_reconfigure`** surface. It
does not pin the configuration surface, and three things sit below the floor:

1. **Packages that mix a reconfigure server with plain `nh.param` reads are undercounted.** The two navigation
   layers have **27** parameters between them, not the **17** their `.cfg` files declare.
2. **Packages with no `.cfg` at all are invisible to it:** `mower_msgs`, `xbot_msgs`, `xbot_positioning`,
   `mower_map`, `odrive_base`, `odrive_msgs`, `odrive_node`, `odrive_ros_control`, `xbot_remote`, `mower_utils`,
   `mower_comms`, `mower_map_service`. `xbot_remote` reads **zero** parameters — it creates a private node handle and never reads from
   it. On the pre-port file that handle is `paramNh("~")` at `xbot_remote.cpp:92`; **that identifier and that line
   both move when the port lands**, so the claim being made is "no parameter is read", not "this name exists".
   Quoting the ROS 1 spelling on a ROS 2 branch is a stale anchor waiting to happen.
3. **No `dynamic_reconfigure` spawner exists anywhere in the launch tree** — a grep for
    `dynamic_reconfigure` across every `.launch` and `.py` returns nothing. **That part is confirmed; the inference
    drawn from it was not.** An earlier draft said every value therefore arrives from yaml at startup. **It does
    not** - the grep was scoped to `.launch` and `.py`, and the programmatic writers are `.cpp`, so the grep could
    not have seen them:

    | | site | what it does |
    |---|---|---|
    | **writer** | `src/lib/xbot_monitoring/src/xbot_monitoring.cpp:322` | `setConfiguration(config)` - the app's config path |
    | **writer** | `src/mower_comms/src/mower_comms.cpp:976` | `if (dirty) reconfigClient->setConfiguration(...)` - the board path |
    | reader | `src/mower_logic/src/monitoring/monitoring.cpp:309` | client + callback, no `setConfiguration` |
    | reader | `src/mower_comms/src/uss_slowdown.cpp:308` | client + callback, no `setConfiguration` |
    | reader | `src/mower_comms/src/uss_slowdown_costmap.cpp:434` | client + callback, no `setConfiguration` |

    **Five programmatic clients of `/mower_logic`, two of which write.** A drift report on a running system must not
    attribute a difference to yaml when the app or the board produced it, and **the capture is time-dependent** -
    the same build reports different `set_at_startup` counts depending on whether `mower_comms` has pushed. Record
    the time of capture and whether the app or the board had connected; `check_drift.py` prints this on every report.

    The runtime GUI path is also wider than the first draft said: `rqt_reconfigure` appears in **three** live
    places, not one: `src/open_mower/launch/remote_rviz.launch:3` (**ungated** - it starts whenever rviz does),
    `src/open_mower/launch/test_playback.launch:38` and `src/open_mower/launch/uss_slowdown_sim.launch:106`
    (both behind an `arg` defaulting to false), with a fourth commented out at
    `src/mower_simulation/launch/_mower_simulation.launch:12`. `check_drift.py` reports **how many live values
    differ from the `.cfg` default** rather than assuming the server was configured - a value equal to its default
    is indistinguishable from a value nobody set, and that distinction is the whole point of the checker.

**Corrected during review of my own citations:** an earlier draft of this page said the `rqt_reconfigure` path was
`test_playback.launch:38` only. It is not — `remote_rviz.launch:3` is ungated. The claim that mattered (no spawner)
survived the check; the enumeration did not.

## The number, and the method that produces it

**134 parameters across 7 `.cfg` files.**

| file | params |
|---|---|
| `src/mower_logic/cfg/MowerLogic.cfg` | 61 |
| `src/lib/ftc_local_planner/cfg/FTCPlanner.cfg` | 35 |
| `src/lib/navigation_layers/range_sensor_layer/cfg/RangeSensorLayer.cfg` | 14 |
| `src/mower_simulation/cfg/MowerSimulation.cfg` | 8 |
| `src/lib/hoverboard-driver/config/Hoverboard.cfg` | 7 |
| `src/lib/navigation_layers/social_navigation_layers/cfg/ProxemicLayer.cfg` | 6 |
| `src/lib/navigation_layers/contact_sensor_layer/cfg/ContactSensorLayer.cfg` | 3 |
| **total** | **134** |

**Method: count `\.add(` excluding `add_group`.** A `gen.add` grep gives **102 and is wrong** — 32 parameters come
from group generators (`grp_pid` 12, `grp_cp` 6, `grp_bot` 6, `grp_recovery` 4, `grp_obstacles` 4).
`FTCPlanner.cfg` has 35 parameters and only **3** `gen.add` calls. The fixture records both numbers under
`method_evidence` so the correction cannot be re-lost.

Type split: 86 `double_t`, 30 `bool_t`, 16 `int_t`, 2 `str_t`. One name, `enabled`, appears in three different
`.cfg` files — three separate servers, not one parameter.

## How the files are discovered — and the bug this avoids

`.cfg` files are found by reading the **`generate_dynamic_reconfigure_options(...)`** blocks in each package's
`CMakeLists.txt`, **not** by globbing a `cfg/` directory.

**A `cfg/` glob silently drops one file: `src/lib/hoverboard-driver/config/Hoverboard.cfg` lives in `config/`.**
That is 7 parameters missing, and the total — 127 — still looks plausible next to a number you half-remember.
This was found while writing the generator, not after: the first version used the glob and the per-file table came
out with six rows.

**Discovering the files from the `generate_dynamic_reconfigure_options()` blocks in `CMakeLists.txt` is the only
method that finds all seven.** If you count this surface any other way — a glob, a `grep -r`, a file listing —
state which way you used, because the difference is exactly 7 parameters and nothing about the result looks wrong.

**The same trap applies to the worktree layout.** This generator walks `<repo>/src`. A git worktree placed *inside*
`src/` makes it see every `.cfg` twice and silently doubles the census. Keep worktrees outside the source tree.

## The classification column is empty on purpose

`census.json` carries `classification_column.writer_reader_both: null` with a note. **Do not fill it in casually.**
It is filled by `task-35`, when the owner decides config arbitration. Until then, an unowned parameter is a
finding, not a blank.

## Status of the checker — stated honestly

- **Run and observed:** `census.py --expect` → per-file counts and the total match, exit 0.
  `check_drift.py --selftest` → injects one value drift, one missing parameter and one extra parameter into a copy
  of the fixture and reports **3 differences**; the mutation targets are taken *from* the fixture, so the test
  cannot rot when a parameter is renamed. A no-drift control reports **0 differences** and exits 0.
- **Never run:** the live path (`--node mower_logic`). It needs a started graph, which needs the dev harness
  (`task-4`) merged. **Until it is run against a real server, "the checker reports 0 drift against a running
  `mower_logic`" is a claim, not a result.**
- **Known limitation:** `diff()` matches live keys by bare parameter name, which is correct for one node's
  namespace at a time (`--node`, or `--offline` with a captured flat map). Pointing it at a whole-graph capture
  without `--cfg` would compare names across servers that are not the same parameter.

## The 27 navigation-layer parameters — now measured, not asserted

The fixture states that the two navigation layers have **27** parameters between them, not the **17** a `.cfg`
count implies. Until `task-105` that figure was hand-derived and the tool could not check it. It can now:

```bash
python3 tools/config_census/plain_reads.py --expect
```

```
range_sensor_layer   : 6 plain nh.param reads   + 14 in the .cfg
contact_sensor_layer : 4 plain nh.param reads   +  3 in the .cfg
                    17 (.cfg) + 10 (plain reads) = 27 per-layer slots
```

**27 counts per-layer slots, not distinct names.** `ns`, `topics`, `debug_publisher` and `transform_tolerance_` are
read by **both** layers, and `enabled` is declared in **both** `.cfg` files, so the number of distinct names across
the two packages is **22**. Quoting 27 as a count of distinct parameters would be wrong, and the tool prints both
figures so nobody has to remember which is which.

**The checker is observed to fail.** Deleting one `nh.param` line from `contact_sensor_layer.cpp` makes it report
`got 3 expected 4`, `combined got 26 expected 27`, and exit 1. The source was restored and verified byte-identical
afterwards — **no code in either layer was changed by this task.**

**What the pattern would miss, and it says so on every run:** `ros::param::get`, `getParam`, `lookupParam`,
`param<T>`, and `.param()` with a non-literal name. All five counts print as `none present` today; if one appears,
the output stops being a total and becomes a floor.

### A trap found while building this, in the same family as the `cfg/` glob

Scoping the `.cfg` half with a substring filter — `"navigation_layers" in path` — **also matches
`social_navigation_layers`**, a third package with 6 parameters, and turns 17 into **23**. 23 next to a remembered
27 looks like a near miss rather than a scope error. The scope is now derived from the package directory of each
declared target, and the trap is named in the code comment.

## Files

| file | what it is |
|---|---|
| [`census.py`](census.py) | the generator; `EXPECTED_PER_FILE` is the pinned table — if the tree disagrees, **the tree is reported**, and changing the table is a deliberate act that must be justified in a commit message |
| [`census.json`](census.json) | the pinned fixture: 134 entries with name, type, default, min/max, level, description, the `.cfg` it came from and which generator added it |
| [`check_drift.py`](check_drift.py) | live-vs-fixture diff: missing, extra, type drift, value drift, plus default-vs-set provenance |
| [`plain_reads.py`](plain_reads.py) | counts the parameters the layers read **without** a `.cfg`, and asserts 17 + 10 = 27; prints the read forms its pattern would miss |
