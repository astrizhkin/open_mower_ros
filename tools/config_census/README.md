# `tools/config_census` — the pinned reconfigure surface, and a checker for it

**Tier: contract tooling.** This directory observes the packages it censuses. It contains no code from them
and changes none of them.

```bash
python3 tools/config_census/census.py            # per-file table + both reported totals
python3 tools/config_census/census.py --expect   # the check: 0 clean · 1 drift · 2 malformed fixture
python3 tools/config_census/census.py --json tools/config_census/census.json
# check_drift.py is not in this directory any more (task-256, TEAM.md §5 rule 19: the runner invokes
# it at no step). It lives in the harness area and names the tree's census.json explicitly:
python3 team/tools/config_census/check_drift.py --selftest \
    --census-json wt-<id>/tools/config_census/census.json   # prove the checker can fail
python3 team/tools/config_census/check_drift.py --node mower_logic  # live graph (never run yet - see Status)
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

**That label names a worktree, not a commit — corrected by re-measurement (task-246, 2026-12-04).** Those
three lines are what the **re-pinned** fixture prints on top of that SHA: task-155 ran in its own worktree at
`b422162` with the re-pin applied, and the re-pin reached `ros2_dev` later, at `ccf1a65` (the merge of
`task/155-config-census-repin @ fccab89`). At the **committed** `b422162` tree there is no `fixture.py` at all
(`git ls-tree b422162 tools/config_census/` names five files, not six), and the count-only fixture that *is*
there is **red** — my own runs at a `git archive` export of that commit: `census.py --expect` →
`total got 88 expected 134`, exit **1**; `plain_reads.py --expect` → `combined got 24 expected 27`, exit **1**
(`team/epic/epic-1-ros2/artifacts/task-246/raw/census-at-b422162-arch-246-2026-12-04.log`,
`…/plain-reads-at-b422162-arch-246-2026-12-04.log`). That is the same red the Status section below records for
the old fixture, re-confirmed at the commit rather than repeated from it.

**Every figure in this section belongs to a tree, and the tree has to travel with the figure.** The same
instrument at the trees this page has to be true on prints different sets — all runs are
`python3 -B tools/config_census/census.py --expect`, all **exit 0**. The first line is the **tip** and is my own
run at `ros2_dev @ bf1a47d` — that SHA read from the forge over anonymous HTTPS (`git ls-remote --heads`) at run
time, not copied from any page — native at an export of that commit and again in my own worktree after merging it
in, transcripts byte-identical. The pair was also run native **and** in the pinned ROS 2 dev image
(Python 3.12.3, `x86_64`) at `863d133`, byte-identical between the two; `census.py`, `plain_reads.py`,
`fixture.py` and `census.json` hash equal at `bf1a47d` and `863d133`, so the image result is about the tip as
well. The remaining lines are my own re-runs at `git archive` exports of those commits, not figures carried over
from the earlier revision of this page:

```
ros2_dev @ bf1a47d                       3 live-dr / 4 migrated / 0 absent · 134 names pinned, 74 discovered live
ros2_dev @ 863d133                       3 live-dr / 4 migrated / 0 absent · 134 names pinned, 74 discovered live
ros2_dev @ 9f46e70                       4 live-dr / 3 migrated / 0 absent · 134 names pinned, 88 discovered live
task/193-costmap-layer-port @ f7873ee    3 live-dr / 4 migrated / 0 absent · 134 names pinned, 74 discovered live
```

**The tip moved while this task was in flight: `863d133` → `bf1a47d`** (task-244's merge, the runner's new step 9).
Both are measured, and the census transcript at one is byte-identical to the other — `task-244` touched
`AGENTS.md` pages, `docker/branch-check.sh` and a new launch tool, no census input. That is the same failure this
section is about, one level up: a label like "the current tip" is a moving address, so every line above names the
SHA it was run at, and the page re-reads the tip rather than trusting the number in its own task description.

transcript: `team/epic/epic-1-ros2/artifacts/task-246/raw/census-at-bf1a47d-arch-246-2026-12-04.log` (native,
`EXIT=0`) · `…/task-246/raw/census-at-863d133-arch-246-2026-12-04.log` (native, `EXIT=0`) ·
`…/task-246/raw/container-pair-at-863d133-arch-246-2026-12-04.log` (the same two instruments in the pinned image,
`EXIT=0` each) · `…/task-246/raw/census-at-9f46e70-arch-246-2026-12-04.log` (`EXIT=0`) ·
`…/task-246/raw/census-at-f7873ee-arch-246-2026-12-04.log` (`EXIT=0`).

### Every figure this page carries, with the tree that prints it

`tools/AGENTS.md` quotes the current tip and names the older trees beside the older figures. This is the page
where that split is **measured**, so a reader who arrives from that page finds one story rather than two sets of
numbers. One row per tree; the last column says whether the figure is from a run I made at that tree or
inherited. (That page's census block points at "the two-tree table in `config_census/README.md`" — it is now a
seven-row table. The AGENTS page was re-quoted by another session and is not this page's to edit, so the reference
resolves here and its wording lags.)

| tree (branch @ SHA) | reachable from — `git merge-base --is-ancestor`, re-checked 2026-12-04 | `census.py --expect` | `plain_reads.py --expect` | artifact gate | exits | the figures are |
|---|---|---|---|---|---|---|
| **`ros2_dev @ bf1a47d`** — **the tip at run time**, forge-confirmed; it moved from `863d133` while this task ran | `ros2_dev` | `3 live-dr / 4 migrated / 0 absent; 134 names pinned, 74 discovered live` | `17 + 6 = 23`, 20 distinct names | present, green | 0 · 0 | **measured here** — native at an export of that commit, and again at my branch tip `fb637ea` (which merges `bf1a47d`); the two transcripts are byte-identical |
| `ros2_dev @ 863d133` — the tip earlier the same day, and the tree the pinned-image run was made at | `ros2_dev` | `3 live-dr / 4 migrated / 0 absent; 134 names pinned, 74 discovered live` | `17 + 6 = 23`, 20 distinct names | present, green | 0 · 0 | **measured here** — native and in the pinned image, byte-identical |
| `ros2_dev @ 9f46e70` | `ros2_dev` | `4 live-dr / 3 migrated / 0 absent; 134 names pinned, 88 discovered live` | `17 + 10 = 27`, 22 distinct names | present, green | 0 · 0 | **measured here** — `git archive` export of that commit |
| `ros2_dev @ e4ece25` | `ros2_dev` | `4 live-dr / 3 migrated / 0 absent; 134 names pinned, 88 discovered live` | `17 + 10 = 27`, 22 distinct names | **no gate line at this tree** — task-227's gate is not in this commit | 0 · 0 | **measured here** |
| `ros2_dev @ 4f61083` | `ros2_dev` | `4 live-dr / 3 migrated / 0 absent; 134 names pinned, 88 discovered live` | `17 + 10 = 27`, 22 distinct names | no gate line at this tree | 0 · 0 | **measured here** — this is the tree the "unchanged from the earlier measurement" sentence below rests on |
| `task/193-costmap-layer-port @ f7873ee` — the layer branch's pre-merge tip. **The branch ref is gone** (not in `git branch --contains`, not in `git ls-remote --heads`); the commit is an ancestor of `ros2_dev` since the merge at `9f18765` | `ros2_dev` | `3 live-dr / 4 migrated / 0 absent; 134 names pinned, 74 discovered live` | `17 + 6 = 23`, 20 distinct names | present, green | 0 · 0 | **measured here** |
| `ros2_dev @ b422162` | `ros2_dev` | **red**: `total got 88 expected 134` — this commit has no `fixture.py` at all, only the old count-only fixture | **red**: `combined got 24 expected 27` | not present | **1 · 1** | **measured here** — and it is why the `4 live-dr / 3 migrated` figures this page carries for `b422162` are labelled **inherited**: they are task-155's *worktree* (that SHA plus the re-pin), not that commit |

transcripts for the rows: `…/task-246/raw/census-at-bf1a47d-arch-246-2026-12-04.log`,
`…/plain-reads-at-bf1a47d-arch-246-2026-12-04.log`, `…/census-at-fb637ea-arch-246-2026-12-04.log`,
`…/plain-reads-at-fb637ea-arch-246-2026-12-04.log`, `…/census-at-e4ece25-arch-246-2026-12-04.log`,
`…/plain-reads-at-e4ece25-arch-246-2026-12-04.log`, `…/census-at-4f61083-arch-246-2026-12-04.log`,
`…/plain-reads-at-4f61083-arch-246-2026-12-04.log`, `…/plain-reads-at-9f46e70-arch-246-2026-12-04.log`,
`…/plain-reads-at-f7873ee-arch-246-2026-12-04.log`, `…/census-at-b422162-arch-246-2026-12-04.log`,
`…/plain-reads-at-b422162-arch-246-2026-12-04.log` — every one ends with its own `EXIT=` line, and the exit
codes in the table are read from those lines.

Two things the table says that the prose around it did not. **The `27` family and the `23` family are not two
readings of one tree**: every tree that still has the ROS 1 `nh.param` read sites prints `27`, every tree the
layer port has reached prints `23`, and the current tip is in the second family. **And a tree label can name a
worktree rather than a commit** — the `b422162` row is that case, and it is only visible by running the
instrument at the commit.

The **record** did not move: 134 names across the same 7 files, every name set identical on every tree in the
table, `census.py` reporting `no drift` at each of them **except `b422162`** — where the report is red because
that instrument asserts a *discovered total* (`88` vs `134`), not because any name set moved; the same 7 files
parse to the same 134 names there too. What moved is one file's **state** — `RangeSensorLayer.cfg` is
`live-dr` at `ros2_dev @ 9f46e70` and `migrated` at the layer branch and at the current tip, because the port
landed on `ros2_dev` with the merge at `9f18765` — so the live surface is 88 on the pre-merge trees and 74 from
the merge onward. Neither number is the "right" one; each is what the instrument prints where it was run.

**A tree label is an address, and feature-branch addresses move.** Every SHA this page cited for the layer
branch on 2026-12-03 — `c34fb25`, `8c9082a`, `773ce71`, `6393ddf` — was reachable when it was written down and
was **reachable from no branch when this page was re-read on 2026-12-04**: the developer re-anchored the branch
(its `merge-base` with `ros2_dev` is now `4f61083`), and the old commits were orphaned. **Before relying on a
cited SHA, re-check it at read time — `git cat-file -e <sha>^{commit}` and `git merge-base --is-ancestor <sha>
<branch>` — and name the branch beside the SHA.** When history moves, map it with `git patch-id --stable`
rather than matching commit subjects: patch identity survives a rebase, addresses do not. The map for this
branch, measured 2026-12-04 (orphaned address → the commit that carries the same content, then on
`task/193-costmap-layer-port @ f7873ee`):

| cited 2026-12-03, now unreachable | its content is now | what it is |
|---|---|---|
| `773ce71` | `2b96c25` | the `RangeSensorLayer.cfg` `live-dr` → `migrated` flip |
| `6393ddf` | `b1cae12` | deletion of the layer-owned debug grid |
| `c34fb25` | `0f93557` | the branch tip then — README hazard-note removal |
| `8c9082a` | `f339ddd` | the layer READMEs' mechanism rewrite |

**Re-checked again on 2026-12-04 by task-246, and two things moved under the labels.** The four orphaned
addresses are **still reachable from no branch** (`git branch --contains` empty for each; the objects still
exist, so the map still resolves them). But the layer branch **merged**: `9f18765` (branch `ros2_dev`) is a
merge whose second parent is `f7873ee`, so `f7873ee` and every commit the map points at — `2b96c25`, `b1cae12`,
`0f93557`, `f339ddd` — are now **ancestors of `ros2_dev`**, confirmed with `git merge-base --is-ancestor`.
**The branch ref itself is gone**: `task/193-costmap-layer-port` is in no `git branch --contains` output and is
not in `git ls-remote --heads`, so a label of the form `task/193-costmap-layer-port @ f7873ee` no longer names a
live branch — it names a commit that is reachable from `ros2_dev`. That is the good outcome of the rule: the
figures keep their tree label, and the label still resolves to an address.

Every SHA this page cites — plus `f175945`, the tip `tools/AGENTS.md` quotes its own figures at, and
`a643976`, the commit that introduced `fixture.py` — with the branch each is reachable from:
`git merge-base --is-ancestor <sha> ros2_dev`, measured by me 2026-12-04 in a worktree at the tip:

| SHAs | reachable from |
|---|---|
| `bf1a47d` (the tip at run time), `863d133` (the tip earlier the same day), `f175945`, `9f18765`, `f7873ee`, `2b96c25`, `b1cae12`, `0f93557`, `f339ddd`, `9f46e70`, `e4ece25`, `4f61083`, `1c25110`, `b7bb9c5`, `d8ffe36`, `876b27b`, `194fa9a`, `c8334c2`, `77c80b4`, `b422162`, `ccf1a65`, `fccab89`, `a643976`, `d90952f`, `237cbab` | **`ros2_dev`** (ancestor) |
| the tip of **`task/246-census-readme-tip-line`** — the branch carrying this page's edit (named by branch, not by SHA, because its own tip moves with every fixup to the page) | **that branch** only — not `ros2_dev`, until the coordinator integrates it |
| `c34fb25`, `8c9082a`, `773ce71`, `6393ddf` | **no branch** — the objects exist, `git branch --contains` is empty; the map above is what makes them citable |

**Measured numbers keep their tree label even when the tree becomes unreachable — the map is what keeps the
label findable.** This is a contract rule (`TEAM.md` §7.4): feature-branch history is rewritten during review,
and on 2026-12-03 four "current tips" went stale between being written and being read across the epic's record
set, which had to be bridged with exactly this kind of map.

The table below is the state **as `census.py --expect` prints it at `ros2_dev @ 9f46e70`** — my own re-run at
that commit, exit 0, transcript in the table above; the rows that read differently at the tip
(`ros2_dev @ bf1a47d`, and at `863d133` before it) say so inside their own cells. At the tip the layer branch's
older reading **is**
`ros2_dev`'s own, because that branch merged at `9f18765`.

| file | state | names | why that state |
|---|---|---|---|
| `src/mower_logic/cfg/MowerLogic.cfg` | `live-dr` | 61 | |
| `src/lib/navigation_layers/range_sensor_layer/cfg/RangeSensorLayer.cfg` | `live-dr` at `ros2_dev @ 9f46e70` · `migrated` at `task/193-costmap-layer-port @ f7873ee` **and at the tip `ros2_dev @ bf1a47d` (and at `863d133`)** | 14 | the **name set is the same on every tree** — 14 names, `no drift` at each (re-checked by me at `9f46e70`, `f7873ee`, `863d133` and `bf1a47d`). Only the state differs, and `census.py --expect` prints the state of the tree it is run on. The flip is `2b96c25` on `task/193-costmap-layer-port` (not an ancestor of `ros2_dev` as of `9f46e70`; **it is one now** — the branch merged at `9f18765`, so `2b96c25` is an ancestor of `ros2_dev` as of the tip; this page cited it as `773ce71` until a re-anchor orphaned that address — the map above resolves it): the codegen block is gone because `dynamic_reconfigure` has no Jazzy release, and the live declarations are that layer's own `declareBounded()` / `declarePlain()` calls |
| `src/lib/hoverboard-driver/config/Hoverboard.cfg` | `live-dr` | 7 | |
| ~~`src/lib/navigation_layers/social_navigation_layers/cfg/ProxemicLayer.cfg`~~ | ~~`live-dr`~~ | ~~6~~ | **deleted 2026-12-15** — the package was removed whole by owner ruling (task-137); the fixture entry went with it per its docstring's deletion rule (the red that preceded is at `team/epic/epic-1-ros2/acceptance/T137/raw/10-census-red-before-entry-removal.txt`); the row struck same-day per the task-136 pattern |
| `src/lib/ftc_local_planner/cfg/FTCPlanner.cfg` | `migrated` | 35 | M4.1 / task-37 — re-parented onto `nav2_core::Controller` (`194fa9a`, merged into `ros2_dev` at `c8334c2`); live declarations are `FTCPlanner::declare_parameters()` |
| `src/mower_simulation/cfg/MowerSimulation.cfg` | `migrated` | 8 | M2.3 — the simulation comms node is not built on this branch (`876b27b`) |
| `src/lib/navigation_layers/contact_sensor_layer/cfg/ContactSensorLayer.cfg` | `migrated` (same on every tree in the table above) | 3 | the **fixture's own `port` reason**, rewritten at `b7bb9c5` (merged at `ros2_dev @ 4f61083`) so every clause names the tree it holds on: the codegen block was REMOVED, not commented out (`d8ffe36`), *when* the package still built its interfaces only — at `ros2_dev @ 1c25110` it is interfaces-only and the layer is not loaded on Jazzy; from `2b96c25` (on `task/193-costmap-layer-port`; cited as `773ce71` until the re-anchor — see the map) it is a built `nav2_costmap_2d::Layer` plugin, loaded and initialised in that branch's bring-up; `dynamic_reconfigure` has no Jazzy release either way, so the `.cfg` stays in the tree as the record. **This cell used to paraphrase the pre-rewrite sentence — "interfaces-only build (`d8ffe36`); the block was REMOVED, not commented out" — and that sentence is false on the layer branch, where the layer is built and loaded** — and since the merge at `9f18765` it is false on `ros2_dev` too. The reason is **not** printed by either instrument: `census.py --expect` and `plain_reads.py --expect` print the `state`, never the `port` text, so this sentence reaches a human from [`fixture.py`](fixture.py) — and from the generated [`census.json`](census.json), which carries a copy of it. **All three trees now carry the same reason for this row:** the entry is byte-identical at `ros2_dev @ 9f46e70` and `task/193-costmap-layer-port @ f7873ee` (measured 2026-12-04: the entry block hashes equal, sha256 `e8730fab…`) and at the tip `ros2_dev @ bf1a47d` (re-checked by me the same day: the entry block read out of `fixture.py` at `9f46e70`, `f7873ee` and `863d133` hashes equal — sha256 `e003d7df…` over my slice, a different slice of the same entry, which is why the prefix differs from `e8730fab…` — and `fixture.py` as a whole is byte-identical at `863d133` and at the tip `bf1a47d`, sha256 `71497500152e…`), because the branch's re-anchor moved its base from `ros2_dev @ 1c25110` to `4f61083`, past `b7bb9c5` — the rewritten sentence is on every tree now. **The reason text itself cites `773ce71`, which is unreachable**: the dead address sits inside the instrument's own reason string on all of them (`fixture.py` names it twice at `9f46e70` and twice at `863d133` and at the tip); the map above resolves it to `2b96c25`, and re-pointing it is a tree change, not a page change |

**Quoting "134" as the configuration surface is wrong by construction** — it is the *record*, the sum of
every `.cfg` the tree still holds, three of which no longer generate a reconfigure server at
`ros2_dev @ 9f46e70` and four at `task/193-costmap-layer-port @ f7873ee` and at the current tip
`ros2_dev @ 863d133`. The live `dynamic_reconfigure` surface `census.py --expect` prints is **88 across 4 files**
on the pre-merge trees and **74 across 3 files** from the merge at `9f18765` onward — the current tip included,
measured by me — and it will keep shrinking as ports land. Quote the state table — and the tree — not a total.

**What the layer branch's own runs do, and do not, prove about those two `migrated` rows.** On
`task/193-costmap-layer-port` (tip `f7873ee` as of 2026-12-04; the branch has since merged into `ros2_dev` at
`9f18765`, and those runs were made **before** the merge, at the branch's own tip — nothing about a running
graph has been re-measured on `ros2_dev` by me or by this page) both plugins are built, loaded and initialised
on that branch's bring-up graph — **inherited from the epic's review of that branch and the developer's runs
behind it, which measured earlier addresses of the same branch**; the patch-id map above is what ties those
runs to the current tip. **Only the range layer's grid has ever been sampled** — the developer's probe and the
reviewer's own re-run both read cells in it. **No published grid of the contact layer has been sampled by
anyone**: its *presence* is proven, its *content* is not. That limit is inherited from the epic's review of
that branch (`team/epic/epic-1-ros2/reviews/task-193-costmap-layer-port.md` — the team directory, not this
repo); nothing this page's author ran touched a live graph. A census row saying a parameter **mechanism**
migrated is not evidence about what a layer writes into a costmap, and this page does not claim it is.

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
   layers have **27** parameters between them, not the **17** their `.cfg` files declare — measured at
   `ros2_dev @ 9f46e70` (re-measured 2026-12-04; the figure is unchanged from the earlier measurement at
   `4f61083`, and I re-ran both commits myself — both print `17 + 10 = 27`). The same instrument at
   `task/193-costmap-layer-port @ f7873ee` prints **23**, where those reads are ROS 2 `declare_parameter` calls
   rather than `nh.param`, and it prints **23 at the tip `ros2_dev @ bf1a47d` too** (and at `863d133`) — my own
   runs, exit 0, because the port reached `ros2_dev` with the merge at `9f18765`. The undercount is the same shape
   on every tree; the figure is not, and which figure you get is now a question about the tree, not about the
   branch.
2. **Packages with no `.cfg` at all are invisible to it:** `mower_msgs`, `xbot_msgs`, `xbot_positioning`,
   `mower_map`, `odrive_base`, `odrive_msgs`, `odrive_node`, `odrive_ros_control`, `xbot_remote`, `mower_utils`,
   `mower_comms`, `mower_map_service`. `xbot_remote` reads **zero** parameters — it creates a private node handle and never reads from
   it. In the pre-port ROS 1 file that handle was the `paramNh("~")` construction; the ported file has no
   such handle at all, **so the identifier and its location both moved when the port landed** — the claim
   being made is "no parameter is read", not "this name exists".
   Quoting the ROS 1 spelling on a ROS 2 branch is a stale anchor waiting to happen.
3. **No `dynamic_reconfigure` spawner exists anywhere in the launch tree** — a grep for
   `dynamic_reconfigure` across every `.launch` and `.py` returns nothing. **That part is confirmed; the inference
   drawn from it was not.** An earlier draft said every value therefore arrives from yaml at startup. **It does
   not** - the grep was scoped to `.launch` and `.py`, and the programmatic writers are `.cpp`, so the grep could
   not have seen them:

    | | site | what it does |
    |---|---|---|
    | **writer** | `xbot_monitoring.cpp`, the `setParameter` action handler | `mower_logic_reconfig_client->setConfiguration(config)` - the app's config path |
    | **writer** | `mower_comms.cpp`, after the config-response switch | `if (dirty) reconfigClient->setConfiguration(mower_logic_config)` - the board path |
    | reader | `monitoring.cpp`, `main()` | `dynamic_reconfigure::Client` on `/mower_logic` + callback, no `setConfiguration` |
    | reader | `uss_slowdown.cpp`, startup | client + callback, no `setConfiguration` |
    | reader | `uss_slowdown_costmap.cpp`, startup | client + callback, no `setConfiguration` |

    **Five programmatic clients of `/mower_logic`, two of which write.** A drift report on a running system must not
    attribute a difference to yaml when the app or the board produced it, and **the capture is time-dependent** -
    the same build reports different `set_at_startup` counts depending on whether `mower_comms` has pushed. Record
    the time of capture and whether the app or the board had connected; `check_drift.py` prints this on every report.

    The runtime GUI path is also wider than the first draft said: `rqt_reconfigure` appears in **three** live
    places, not one: the `rqt_reconfigure` node in `src/open_mower/launch/remote_rviz.launch` (**ungated** - it
    starts whenever rviz does), the `rqt_reconfigure` nodes in `src/open_mower/launch/test_playback.launch` and
    `src/open_mower/launch/uss_slowdown_sim.launch` (both behind an `arg name="rqt_reconfigure"` defaulting to
    false), with a fourth commented out in
    `src/mower_simulation/launch/_mower_simulation.launch`. `check_drift.py` reports **how many live values
    differ from the `.cfg` default** rather than assuming the server was configured - a value equal to its default
    is indistinguishable from a value nobody set, and that distinction is the whole point of the checker.

**Corrected during review of my own citations:** an earlier draft of this page said the `rqt_reconfigure` path was
`test_playback.launch` only. It is not — the `rqt_reconfigure` node in `remote_rviz.launch` is ungated. The claim that mattered (no spawner)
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

* **Re-run at the tip (task-246, 2026-12-04, `ros2_dev @ bf1a47d` — the tip read from the forge over
  anonymous HTTPS (`git ls-remote --heads`) at run time; it had moved from `863d133` earlier the same day):**
  `census.py --expect` exit **0** —
  `3 live-dr / 4 migrated / 0 absent; 134 names pinned, 74 discovered live`, artifact-gate line present;
  `plain_reads.py --expect` exit **0** — `17 (.cfg) + 6 (plain reads) = 23`, 20 distinct names. Run native at an
  export of `bf1a47d` and again in my own worktree after merging that tip in, byte-identical transcripts; the pair
  was also run native and in the pinned ROS 2 dev image (python 3.12.3, `x86_64`) at `863d133`, byte-identical
  there too. The same pair,
  exit **0** each, at `git archive` exports of `9f46e70`, `e4ece25`, `4f61083` and `f7873ee`; exit **1** each at
  `b422162`, where the fixture is still the pre-re-pin one (see the note under the first figure block).
  Transcripts: `team/epic/epic-1-ros2/artifacts/task-246/raw/` — `census-at-<sha>-arch-246-2026-12-04.log` and
  `plain-reads-at-<sha>-arch-246-2026-12-04.log` per tree, plus
  `container-pair-at-863d133-arch-246-2026-12-04.log`. **Not run by me:** the live path (`--node mower_logic`),
  every planted-failure shape, and `check_drift.py --selftest` — those stay below as recorded, inherited.
* **Run and observed (task-155, 2026-12-03, `ros2_dev @ b422162`, own worktree — that is, the re-pin applied on
  top of `b422162`; at the commit itself the old fixture is still in place and red, as the first sub-bullet below
  records and as I re-ran at the commit — native python 3.11 and the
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

## The navigation-layer parameters outside a `.cfg` — measured, not asserted, and per-tree

The two navigation layers read parameters their `.cfg` files never declared, so a `.cfg` count alone undercounts
them. **How many, and what the combined per-layer figure is, depends on the tree the tool runs against** — and the
tool prints it, so nobody has to remember it. Until `task-105` the figure was hand-derived and the tool could not
check it. It can now:

```bash
python3 tools/config_census/plain_reads.py --expect
```

What that command prints, copied from its own output, at each of the trees this page has to be true on. The
first block is `863d133`, the tip when the run was made, and is my own run — native (Python 3.11.2) and in the
pinned ROS 2 dev image (Python 3.12.3, `x86_64`), byte-identical between the two; the other two blocks are my
own re-runs at `git archive` exports of those commits. **All exit 0.**

```
ros2_dev @ 863d133
  src/lib/navigation_layers/range_sensor_layer/src/range_sensor_layer.cpp
    non-.cfg names=4 expected=4   (parameter sites matched in the source: 18)
  src/lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp
    non-.cfg names=2 expected=2   (parameter sites matched in the source: 5)
  combined per-layer parameter slots: 17 (.cfg) + 6 (non-.cfg) = 23
  so: 23 per-layer SLOTS, but 20 distinct NAMES across the two packages
  no drift: 17 (.cfg, pinned in fixture.py and re-parsed from the tree) + 6 (plain reads) = 23, as pinned; and the whole-fixture state check (7 files examined) is clean.

ros2_dev @ 9f46e70
  src/lib/navigation_layers/range_sensor_layer/src/range_sensor_layer.cpp
    reads=6 expected=6
  src/lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp
    reads=4 expected=4
  combined per-layer parameter slots: 17 (.cfg) + 10 (plain reads) = 27
  so: 27 per-layer SLOTS, but 22 distinct NAMES across the two packages
  no drift: 17 (.cfg, pinned in fixture.py and re-parsed from the tree) + 10 (plain reads) = 27, as pinned; and the whole-fixture state check (7 files examined) is clean.

task/193-costmap-layer-port @ f7873ee
  src/lib/navigation_layers/range_sensor_layer/src/range_sensor_layer.cpp
    non-.cfg names=4 expected=4   (parameter sites matched in the source: 18)
  src/lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp
    non-.cfg names=2 expected=2   (parameter sites matched in the source: 5)
  combined per-layer parameter slots: 17 (.cfg) + 6 (non-.cfg) = 23
  so: 23 per-layer SLOTS, but 20 distinct NAMES across the two packages
  no drift: 17 (.cfg, pinned in fixture.py and re-parsed from the tree) + 6 (plain reads) = 23, as pinned; and the whole-fixture state check (7 files examined) is clean.
```

transcript: `team/epic/epic-1-ros2/artifacts/task-246/raw/plain-reads-at-863d133-arch-246-2026-12-04.log`
(native, `EXIT=0`) · `…/task-246/raw/container-pair-at-863d133-arch-246-2026-12-04.log` (the pinned image,
`EXIT=0` for each instrument) · `…/task-246/raw/plain-reads-at-9f46e70-arch-246-2026-12-04.log` ·
`…/task-246/raw/plain-reads-at-f7873ee-arch-246-2026-12-04.log`. The `9f46e70` and `f7873ee` blocks are the
same figures the previous revision of this page carried — re-derived from the instrument at those commits,
not copied forward from it. **The tip has since moved to `bf1a47d`, and the same block prints there**: my run at
that commit (`…/task-246/raw/plain-reads-at-bf1a47d-arch-246-2026-12-04.log`, `EXIT=0`) is byte-identical to the
`863d133` one, which is what the inputs predict — `plain_reads.py`, `fixture.py` and both layer sources hash equal
at the two tips.

**The version of this page before this change printed a hand-formatted table here instead of the instrument's own
lines** — `6 plain nh.param reads` / `4 plain nh.param reads` / `17 (.cfg) + 10 (plain reads) = 27 per-layer
slots`. That was one tree's figure, dressed up to look like the tool's output, and the layer branch prints a
different one. **Quote an instrument by copying it, and name the tree you copied it from.**

The trees are not merely different numbers: the **pattern changed with the port**. On `ros2_dev @ 9f46e70` — and
at `e4ece25` and `4f61083`, which I ran too — the layers still use the ROS 1 `nh.param` spelling, so the tool
sees only the non-`.cfg` half — a `.cfg` parameter is reached by generated code, not by a call the pattern can
see. On the layer branch the port deleted that spelling, the pattern grew to ROS 2 `declare_parameter` /
`declareBounded()` / `declarePlain()` and a literal-name `get_parameter`, and now sees **both** halves at the
same call site — **and that is what `ros2_dev` prints now**: the `863d133` block above — byte-identical at the tip
`bf1a47d` — is in the
`non-.cfg names=` form, and its transcript carries the `ros2 declare` / `ros2 get_parameter` site lines, because
the port has been on this branch since the merge at `9f18765`. The tool says so in its own output there, and the
figure it **asserts** stays the non-`.cfg` half either way.

**Where the `.cfg` half comes from (task-155):** from [`fixture.py`](fixture.py) — the same pinned name sets
`census.py` checks — and then re-parsed from the tree, so a rename in a `.cfg` reddens this tool too. Before
task-155 it came from census **discovery**, which is why the M2.3 port turned this figure into **24** while both
layer READMEs still quoted 27. The combined figure is still asserted — **27 at `ros2_dev @ 9f46e70` (and at
`e4ece25` and `4f61083`), 23 at `task/193-costmap-layer-port @ f7873ee`, and 23 at the tip
`ros2_dev @ bf1a47d` (and at `863d133` before it)** — because it is a per-layer **slot** contract those READMEs
quote; what changed is that it is now derived from one pin instead of a second, derived copy.

**The slot figure is not a count of distinct names, on any tree.** At `ros2_dev @ 9f46e70` `ns`, `topics`,
`debug_publisher` and `transform_tolerance_` are read by **both** layers and `enabled` is declared in **both**
`.cfg` files, so 27 slots are **22** distinct names. At `task/193-costmap-layer-port @ f7873ee` task-193's port
dropped the two `ns` reads (27 → 25) and `b1cae12` on that same branch (cited as `6393ddf` until the re-anchor —
see the map) deleted the layer-owned debug publisher, removing `debug_publisher` from both layers' read sites
(25 → 23), so 23 slots are **20** distinct names — and there the tool's own note says its name list is the
**whole declared surface** of the two layers, not just the non-`.cfg` half, because the ROS 2 declaration sites
declare both. **The current tip prints the same pair — 23 slots, 20 distinct names — because it is that tree now**
(my run at `863d133`, exit 0). Quoting either slot figure as a count of distinct parameters would be wrong; the
tool prints both numbers on every run. **The feature branch has two of its own figures across its own history:**
`17 + 8 = 25` with 21 names at `8c9082a` and `17 + 6 = 23` with 20 names at `c34fb25` — both measured by this
page's author on 2026-12-03, both exit 0; **both commits are still reachable from no branch** (re-checked
2026-12-04: the objects exist, `git branch --contains` is empty for each), and their content is `f339ddd` and
`0f93557` — which **are** ancestors of `ros2_dev` now, since the merge at `9f18765` (the map above) — and the
`23` / `20` figure was **re-measured at the reachable tip `f7873ee` on 2026-12-04, exit 0**, and again by me at
that commit and at both tips `863d133` and `bf1a47d`, exit 0. A sentence about "the feature branch's number" needs a
commit in it — and that commit needs a reachability check at read time.

**The checker is observed to fail — re-run by this page at both current trees on 2026-12-04** (inherited: those
two plants were run by the previous revision's author; I ran no plant in this task, and the failure shapes below
are quoted from that record, not re-measured by me). Deleting one
read line from `contact_sensor_layer.cpp` in a **scratch copy** of each tree: at `ros2_dev @ 9f46e70` it reports
`contact_sensor_layer.cpp got 3 expected 4`, `plain total got 9 expected 10; combined got 26 expected 27`, exit
**1**; at `task/193-costmap-layer-port @ f7873ee` it reports `contact_sensor_layer.cpp got 1 expected 2`,
`non-.cfg total got 5 expected 6; combined got 22 expected 23`, exit **1** — the same shape the 2026-12-03 run
at the then-tips printed (`4f61083`, still reachable; `c34fb25`, now unreachable — map above). The scratch
copies were deleted afterwards; **no code in either layer was changed in any tree this page owns**
(`git status --porcelain` empty in the author's worktree).

### The artifact's plain-read block is derived now — and the limit of the gate that checks it

As of `ros2_dev @ 9f46e70` (task-230, `d90952f`, merged 2026-12-04), the `plain_reads_measured` block in
[`census.json`](census.json) is **computed from the pins** — `fixture.py`'s pinned name sets for the `.cfg`
half, `plain_reads.py`'s `EXPECTED_TOTAL` for the other — instead of being hand-typed. The old literal is gone:
measured 2026-12-04 by reading both revisions with `git show`, `census.py` at `237cbab` (the tip before the
merge) carried `"navigation_layers_per_layer_slots": 27` as a literal at `:458`, and at `9f46e70` the field is
`slots = cfg_half + plain_half`, with no such literal anywhere in the file.

Why that mattered: the **artifact gate** — added by task-227, on `task/193-costmap-layer-port` since its tip
`f7873ee` and on `ros2_dev` since `9f46e70` — compares the committed `census.json` against what `census.py`
generates now, and the fabricated `27` passes that gate wherever the generator still restates it, because both
sides agree. **The gate catches staleness — artifact ≠ generator — never fabrication: two sides agreeing on a
wrong figure passes it.** Measured 2026-12-04, that was live on the layer branch: at `f7873ee` the
gate is exit 0 and the committed `census.json` says `27 / 17 / 10` (read with `git show`), while
`plain_reads.py --expect` on that same tree asserts and prints `17 + 6 = 23` — the artifact states a figure
false of its own tree and the artifact gate cannot see it. **I re-ran that pair at that commit myself on
2026-12-04 and it reproduces exactly** (`…/task-246/raw/census-at-f7873ee-arch-246-2026-12-04.log` — gate line
present, `EXIT=0` — and `…/plain-reads-at-f7873ee-arch-246-2026-12-04.log` printing `17 + 6 = 23`, `EXIT=0`).
The fix on `ros2_dev` removed the fabricated input; it did not give the gate the ability to detect one, and the
merge resolution below is what carried the fix across.

The trust chain, stated because a reader cannot infer it:

1. **artifact == generator** — the artifact gate, inside `census.py --expect` (runner step 3). Proving line at
   `ros2_dev @ 9f46e70`, measured 2026-12-04: `generated artifact tools/config_census/census.json matches what
   this tool generates now (regenerated, not restated)` — the same line prints at both tips, `863d133` and
   `bf1a47d`, in my own runs.
2. **block == pins** — by construction: one code path computes the block from the `fixture.py` +
   `plain_reads.py` pins.
3. **pins == tree** — only `plain_reads.py --expect` checks this (runner step 4). The artifact gate never does.

A reader relying on `census.json` figures is relying on link 3 being green, not on the artifact gate. Both
links are observed red on plants. A planted **wrong pin** (`EXPECTED_TOTAL 10 → 11`) reddened `census.py
--expect` (exit 1, naming `navigation_layers_per_layer_slots`, `plain_read_half`, `provenance`, `undercounted`)
and `plain_reads.py --expect` (exit 1, `plain total got 10 expected 11`) — measured by task-230 at `d90952f`,
**inherited**, logs under the epic's `artifacts/task-230/raw/`. A planted **stale artifact** (one number
changed, `cfg_half 17 → 18`, in a scratch copy's `census.json`) reddens `census.py --expect` with exit **1**:

```
STALE ARTIFACT: <tree>/tools/config_census/census.json does not match what census.py generates now.
  plain_reads_measured -> differs at: ['cfg_half', 'provenance']
```

— measured by this page 2026-12-04 in a scratch copy of `9f46e70`; the path the tool prints is the absolute
path of the tree it ran in. **Both plants above are inherited from the previous revision of this page: I re-ran
no plant in this task.** Every run I made is on an unmodified tree or an unmodified `git archive` export of a
commit.

**Integration flag — resolved, and the resolution read from the merge rather than inferred.** This paragraph was
written in the future tense: *when* `task/193-costmap-layer-port` merges into `ros2_dev`, `census.py` **will
conflict** — the gate code is byte-identical on both sides (cherry-picked), and the resolution is to keep the
**derived** block from `9f46e70`; the layer branch still carries the literals. It merged at `9f18765` (branch
`ros2_dev`; its second parent is `f7873ee`), and the merge commit's own message records the conflict in
`tools/config_census/census.py`. **What the resolution kept, read out of the merge commit with `git show`:**
`census.py` at `9f18765` computes `slots = cfg_half + plain_half` and carries no `27` literal, and its
`census.json` says `cfg_half 17 / plain_read_half 6 / slots 23 / unique names 20` — the derived block won and the
layer branch's literals did not survive. At both tips — `863d133` and `bf1a47d` — the committed artifact says the
same, and the gate's green line prints in my own runs there. **What that does not buy:** the gate still cannot detect a
figure the generator itself computes wrongly — the limit stated above is unchanged by the merge.

**What the pattern would miss, and it says so on every run:** `ros::param::get`, `getParam`, `lookupParam`,
`param<T>`, and `.param()` with a non-literal name. All five counts print as `none present` today; if one appears,
the output stops being a total and becomes a floor.

### A trap found while building this, in the same family as the `cfg/` glob

Scoping the `.cfg` half with a substring filter — `"navigation_layers" in path` — **also matched
`social_navigation_layers`**, a third package with 6 parameters, and turned 17 into **23**. 23 next to a remembered
27 looks like a near miss rather than a scope error. The scope is now derived from the package directory of each
declared target, and the trap is named in the code comment. (That third package was itself deleted on 2026-12-15
by owner ruling, task-137 — the trap text stays, in past tense, because it belongs to the path shape.)

**And a second way to be fooled by the same number:** 23 is also what this tool prints **honestly**, at
`task/193-costmap-layer-port @ f7873ee` and at the tip `ros2_dev @ bf1a47d`. A scope error and a different
tree can print the same figure — which is exactly why the tree belongs in the sentence.

## Files

| file | what it is |
|---|---|
| [`fixture.py`](fixture.py) | **the pin, and the only place it exists**: per file, a migration `state` (`live-dr` / `migrated` + the named port / `absent`) and the pinned parameter **name set**. `census.py` and `plain_reads.py` both import it. If the tree disagrees, **the tree is reported**; changing a name set or a state is a deliberate act that must be justified in a commit message |
| [`census.py`](census.py) | the generator and the two-pin check. `--expect` exits 0 clean, 1 drift, 2 malformed fixture. Since `9f46e70` it also runs the **artifact gate**: the committed `census.json` must match what the tool generates now, else `STALE ARTIFACT …` exit 1 — staleness only, never fabrication (see the trust chain above). Totals are printed, never asserted |
| [`census.json`](census.json) | the generated fixture: `pinned` (state + port + names per file), `totals_reported` (live vs record), and 134 record entries with name, type, default, min/max, level, description, the `.cfg` it came from and which generator added it. Its `plain_reads_measured` block is **derived from the pins** since `9f46e70` (task-230), not hand-typed |
| `check_drift.py` — **not in this directory** (harness area, `team/tools/config_census/`) | live-vs-fixture diff: missing, extra, type drift, value drift, plus default-vs-set provenance. Reads `parameters` / `total_parameters` from the `census.json` you name with `--census-json`; with no census to read it exits **2**, it does not report a clean tree |
| [`plain_reads.py`](plain_reads.py) | counts the parameters the layers read **outside** a `.cfg`, and asserts the combined per-layer figure **of the tree it is run on** — `17 + 10 = 27` at `ros2_dev @ 9f46e70` (and at `e4ece25`, `4f61083`), `17 + 6 = 23` at `task/193-costmap-layer-port @ f7873ee` and at the tip `ros2_dev @ bf1a47d` (and at `863d133`;
all re-measured 2026-12-04) — with the `.cfg` half read from `fixture.py`, not re-derived from discovery. Since task-167 it also runs **the same whole-fixture check `census.py --expect` runs** (`census.check()`), so it refuses a malformed fixture with exit 2 instead of reporting name-set drift as if it were a verdict |
