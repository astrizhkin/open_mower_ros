# `tools/config_census` — the pinned reconfigure surface, and a checker for it

**Tier: contract tooling.** This directory observes the packages it censuses. It contains no code from them
and changes none of them.

```bash
python3 tools/config_census/census.py            # per-file table + both reported totals
python3 tools/config_census/census.py --expect   # the check: 0 clean · 1 drift · 2 malformed fixture
python3 tools/config_census/census.py --json tools/config_census/census.json
python3 tools/config_census/check_drift.py --selftest          # prove the checker can fail
python3 tools/config_census/check_drift.py --node mower_logic  # live graph (never run yet - see Status)
```

Stdlib-only Python. No pip, no rospy — the live path shells out to `rosparam`.

---

## The fixture pins two things, and they are not one number

**Ruling: `team/epic/epic-1-ros2/plan.md` §11.7 (architect, 2026-12-03, task-154) — the team directory, not this
repo; the re-pin is board task-155.** It is not re-decided here.

Until task-155 the fixture pinned **bare per-file counts and one total**. That fixture was wrong twice over,
and it had already been red for two files before the FTC controller port landed:

* **A count can only fall as ports land.** Discovery follows
  `generate_dynamic_reconfigure_options()` blocks in `CMakeLists.txt`; every port that removes one (correctly —
  `dynamic_reconfigure` has no Jazzy release) correctly un-discovers a file. So any pinned total is re-broken by
  correct future work, and a check that must be edited to pass after every port stops being a check.
* **A rename hides inside a constant total.** Drop one parameter name, add another: the count is unchanged and
  a count-only fixture stays green. Names are the contract §4b transcribes; counts are not.

**Pattern, named:** *a total that can only shrink as work lands is not a regression test, it's a countdown.*
Two fixtures in this directory were built that way, and the second one was hiding inside the first —
`plain_reads.py` used to re-derive its `.cfg` half from census **discovery**, so the same fact was asserted in
two places with neither one authoritative.

So the pins are now, in [`fixture.py`](fixture.py) — **one source of truth, imported by both tools**:

| pin | what it is | how it is asserted |
|---|---|---|
| **the record** | for every `.cfg` the tree holds, discovered or not, the **set of parameter names** | the file exists and still parses to exactly that name set — missing and extra names are both named |
| **the live surface** | a **state per file**, not a total: `live-dr` / `migrated` (the port that removed the codegen block is named) / `absent` (package not on this branch) | the set of files **discovered** from `generate_dynamic_reconfigure_options()` blocks equals the set pinned `live-dr` — **both directions** |

**Totals are reported output, never assertions.** `census.py` prints the live-surface figure and the record
figure side by side, and says so on every run.

**Both consumers run the same check (task-167).** `plain_reads.py --expect` calls `census.check()` — the same
function `census.py --expect` calls — and asserts its result, so the state-vs-discovery invariant has **one
implementation**, not two that can drift apart the way two copies of the numbers did. Both now use the same exit
split as the sibling gates: **0 pass · 1 the answer is no · 2 could not ask** (a malformed fixture asserts nothing,
so it cannot certify the tree). Before this, `plain_reads.py` *printed* the state and never asserted it: the
realistic port mistake — delete a `generate_dynamic_reconfigure_options()` block, forget to flip the state — took
`census.py --expect` red and left `plain_reads.py --expect` **exit 0**, while both navigation-layer READMEs pointed
a human at the one that passed. The drift messages also stopped guessing a cause: they name the observed
condition and both candidate causes, because "the codegen block was re-added" is false when the state was simply
flipped ahead of the port, and "a port removed the block" is false when the fixture is run against a pre-port ref.

At `ros2_dev @ b422162` the two figures are **not** the same number, and that is the point:

```
live dynamic_reconfigure surface : 4 files, 88 parameters
record (every .cfg in the tree, discovered or not): 7 files, 134 parameters
pinned states: 4 live-dr, 3 migrated, 0 absent
```

| file | state | names | why that state |
|---|---|---|---|
| `src/mower_logic/cfg/MowerLogic.cfg` | `live-dr` | 61 | |
| `src/lib/navigation_layers/range_sensor_layer/cfg/RangeSensorLayer.cfg` | `live-dr` | 14 | |
| `src/lib/hoverboard-driver/config/Hoverboard.cfg` | `live-dr` | 7 | |
| `src/lib/navigation_layers/social_navigation_layers/cfg/ProxemicLayer.cfg` | `live-dr` | 6 | |
| `src/lib/ftc_local_planner/cfg/FTCPlanner.cfg` | `migrated` | 35 | M4.1 / task-37 — re-parented onto `nav2_core::Controller` (`194fa9a`, merged into `ros2_dev` at `c8334c2`); live declarations are `FTCPlanner::declare_parameters()` |
| `src/mower_simulation/cfg/MowerSimulation.cfg` | `migrated` | 8 | M2.3 — the simulation comms node is not built on this branch (`876b27b`) |
| `src/lib/navigation_layers/contact_sensor_layer/cfg/ContactSensorLayer.cfg` | `migrated` | 3 | M2.3 — interfaces-only build (`d8ffe36`); the block was REMOVED, not commented out |

**Quoting "134" as the configuration surface is now wrong by construction** — it is the *record*, the sum of
every `.cfg` the tree still holds, three of which no longer generate a reconfigure server. The live
`dynamic_reconfigure` surface at this tip is 88 across 4 files, and it will keep shrinking as ports land.
Quote the state table, not a total.

### How a port uses this

In the **same commit** that removes a `generate_dynamic_reconfigure_options()` block, flip that file's
`"state"` to `MIGRATED` in [`fixture.py`](fixture.py) and name the port in `"port"`. Nothing else moves. If you
delete a `.cfg`, delete its entry — `census.py --expect` will tell you the file is gone before you decide it.
If you get it wrong in either direction, the check says which:

* block removed, state not flipped → `pinned live-dr but no generate_dynamic_reconfigure_options() block names it`
* state flipped, block still there (or re-added) → `pinned migrated but a generate_dynamic_reconfigure_options() block names it again`
* a parameter renamed → `name set moved: pinned N, tree N` plus the exact names on each side

## ⚠ This is a FLOOR, not a count of the configuration surface

**Read this before quoting any number from this directory.** The census pins the **`dynamic_reconfigure`**
surface — as name sets and states, not as a total. It does not pin the configuration surface, and three things
sit below the floor:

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

## The method that produces the name sets

**Count `\.add(` excluding `add_group`.** A `gen.add` grep gives **102 and is wrong** — 32 parameters come
from group generators (`grp_pid` 12, `grp_cp` 6, `grp_bot` 6, `grp_recovery` 4, `grp_obstacles` 4).
`FTCPlanner.cfg` has 35 parameters and only **3** `gen.add` calls. The fixture records both numbers under
`method_evidence` so the correction cannot be re-lost.

Type split across the 134 **record** entries: 86 `double_t`, 30 `bool_t`, 16 `int_t`, 2 `str_t`. One name,
`enabled`, appears in three different `.cfg` files — three separate servers, not one parameter. (That split is a
property of the record; it is not a statement about the live surface.)

## How the live half is discovered — and the bug this avoids

A file is on the **live** surface when an **uncommented** `generate_dynamic_reconfigure_options(...)` block in
some package's `CMakeLists.txt` names it — **not** by globbing a `cfg/` directory.

**A `cfg/` glob silently drops one file: `src/lib/hoverboard-driver/config/Hoverboard.cfg` lives in `config/`.**
That is 7 parameters missing, and the total — 127 — still looks plausible next to a number you half-remember.
This was found while writing the generator, not after: the first version used the glob and the per-file table came
out with six rows.

**Reading the `generate_dynamic_reconfigure_options()` blocks is the only method that finds all four live files.**
If you count this surface any other way — a glob, a `grep -r`, a file listing — state which way you used, because
the difference is exactly 7 parameters and nothing about the result looks wrong.

The **record** half is deliberately *not* discovery-driven: it iterates `fixture.py`'s own file list, so a
migrated `.cfg` stays censused with no codegen block. That list changes only when a file is added or deleted,
which is rare and deliberate.

**The same trap applies to the worktree layout.** This generator walks `<repo>/src`. A git worktree placed *inside*
`src/` makes it see every `.cfg` twice and silently doubles the census. Keep worktrees outside the source tree.

## The classification column is empty on purpose

`census.json` carries `classification_column.writer_reader_both: null` with a note. **Do not fill it in casually.**
It is filled by `task-35`, when the owner decides config arbitration. Until then, an unowned parameter is a
finding, not a blank.

## Status of the checker — stated honestly

* **Run and observed (task-155, 2026-12-03, `ros2_dev @ b422162`, own worktree, native python 3.11 and the
  pinned ROS 2 dev image's python 3.12.3 — same output both):**
  * **the old fixture, red before any edit:** `census.py --expect` → **123 vs 134** at `77c80b4` (2 files not
    discovered) and **88 vs 134** at `b422162` (3 files not discovered), exit 1 both. `plain_reads.py --expect`
    → **14 + 10 = 24 vs 27**, exit 1. Both instruments were red at the tip; the second one was red *because of*
    the first.
  * **the record did not move:** all 7 `.cfg` files at the tip parse to name sets **identical** to the ones the
    old `census.json` already pinned (35/7/3/14/6/61/8 = 134). The re-pin restates the same record as names +
    state; it does not re-number it.
  * **new check green:** `census.py --expect` exit 0 (4 live-dr / 3 migrated / 0 absent, 134 names pinned, 88
    live); `plain_reads.py --expect` exit 0 (17 + 10 = 27); `check_drift.py --selftest` exit 0 (3 injected
    differences detected, clean control 0).
  * **new check red on a planted rename — in both directions of the pin:**
    * rename `obstacle_radius` → `obstacle_radius_v2` in a **copy** of `ContactSensorLayer.cfg` (a `migrated`
      record file): `census.py --expect` exit 1 **and** `plain_reads.py --expect` exit 1, each naming the exact
      name on each side. One planted defect takes both instruments down — that is what one source of truth means
      in practice.
    * rename `"p"` → `"p_gain"` in a **copy** of `Hoverboard.cfg`: the file still parses to **7** parameters, so
      the old count-only fixture would have been **green** on exactly this mutation. The name-set pin reports it,
      exit 1.
    * re-add `generate_dynamic_reconfigure_options(cfg/ContactSensorLayer.cfg)` to a copy of that package's
      `CMakeLists.txt`: exit 1, `pinned migrated but a … block names it again`.
    * comment out `Hoverboard`'s block **without** flipping the state: exit 1, `pinned live-dr but no … block
      names it`.
    * empty one pinned name set in a copy of `fixture.py`: exit **2**, `FIXTURE IS MALFORMED … this file now
      asserts nothing` — a pin that asserts nothing is not allowed to certify the tree.
    * **control:** with the copies restored, both instruments are green again.
  * **How the probes were kept off the real tree:** every mutation happened in a copy of the worktree under
    `striga/scratch/task-155/probe`, which was deleted afterwards; the real tree was never written to. Verified
    by `sha256sum -c` on the four probe targets (`ContactSensorLayer.cfg`, its `CMakeLists.txt`,
    `Hoverboard.cfg`, its `CMakeLists.txt`) — all `OK` — and by `git status --porcelain`, which lists only the
    four tool files this task owns. **No product code, no `.cfg`, no `CMakeLists.txt` was changed.**
  * **One probe was vacuous and is reported as such:** the first attempt at the rename probe used double quotes
    in the `sed` pattern while `ContactSensorLayer.cfg` uses single quotes, so nothing was mutated and the probe
    reported green. It is not evidence. The corrected probe asserts the mutation landed before it trusts the
    result.
* **Never run:** the live path (`--node mower_logic`). It needs a started graph. **Until it is run against a real
  server, "the checker reports 0 drift against a running `mower_logic`" is a claim, not a result.**
* **Known limitation:** `diff()` matches live keys by bare parameter name, which is correct for one node's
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

**Where the `.cfg` half comes from (task-155):** from [`fixture.py`](fixture.py) — the same pinned name sets
`census.py` checks — and then re-parsed from the tree, so a rename in a `.cfg` reddens this tool too. Before
task-155 it came from census **discovery**, which is why the M2.3 port turned this figure into **24** while both
layer READMEs still quoted 27. The 27 is still asserted, because it is a per-layer **slot** contract those
READMEs quote; what changed is that it is now derived from one pin instead of a second, derived copy.

**27 counts per-layer slots, not distinct names.** `ns`, `topics`, `debug_publisher` and `transform_tolerance_` are
read by **both** layers, and `enabled` is declared in **both** `.cfg` files, so the number of distinct names across
the two packages is **22**. Quoting 27 as a count of distinct parameters would be wrong, and the tool prints both
figures so nobody has to remember which is which.

**The checker is observed to fail.** Deleting one `nh.param` line from `contact_sensor_layer.cpp` makes it report
`got 3 expected 4`, `combined got 26 expected 27`, and exit 1. The source was restored and verified byte-identical
afterwards — **no code in either layer was changed by that task.**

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
| [`fixture.py`](fixture.py) | **the pin, and the only place it exists**: per file, a migration `state` (`live-dr` / `migrated` + the named port / `absent`) and the pinned parameter **name set**. `census.py` and `plain_reads.py` both import it. If the tree disagrees, **the tree is reported**; changing a name set or a state is a deliberate act that must be justified in a commit message |
| [`census.py`](census.py) | the generator and the two-pin check. `--expect` exits 0 clean, 1 drift, 2 malformed fixture. Totals are printed, never asserted |
| [`census.json`](census.json) | the generated fixture: `pinned` (state + port + names per file), `totals_reported` (live vs record), and 134 record entries with name, type, default, min/max, level, description, the `.cfg` it came from and which generator added it |
| [`check_drift.py`](check_drift.py) | live-vs-fixture diff: missing, extra, type drift, value drift, plus default-vs-set provenance. Reads `parameters` / `total_parameters` from `census.json` |
| [`plain_reads.py`](plain_reads.py) | counts the parameters the layers read **without** a `.cfg`, and asserts 17 + 10 = 27 — with the `.cfg` half read from `fixture.py`, not re-derived from discovery. Since task-167 it also runs **the same whole-fixture check `census.py --expect` runs** (`census.check()`), so it refuses a malformed fixture with exit 2 instead of reporting name-set drift as if it were a verdict |
