# tools/ — agent guide

The standing check instruments that are not ROS nodes: stdlib-only Python that reads the tree and says
whether it agrees with itself. What the directory is, for a human: [README.md](README.md).

Run them from the **repository root inside the container — which is `/ws`, and is not where the
image's shell starts**: the shell begins at `/`, so every block below opens with `cd /ws`. Run from
`/` and `python3` cannot open the file and exits **2** (`can't open file '//tools/check_manifests.py'`)
— the same code the instruments use for *"could not ask"*, so a wrong directory looks like a broken
tool. Note also that these instruments walk **the directory that contains the script**, not your
working directory (`check_manifests.py:16`), so they never answer about the wrong tree silently.
The container form is owned by [docker/AGENTS.md](../AGENTS.md) and is not repeated here.

**The exit convention, shared by everything on this page: 0 green · 1 the answer is no · 2 could not
ask.** A check that examined nothing exits 2, never 0. Every instrument prints how much it examined
before it prints a verdict; read that number, because a check that examined zero things is an unrun
test wearing a green coat.

## The instruments this page owns

```bash
cd /ws                                     # the image's shell starts at /
python3 -B tools/check_manifests.py
# exit 0. proving line (at ros2_dev @ f175945, branch ros2_dev; unchanged since e4ece25):
# manifests examined: 29, invalid: 0
# transcript: raw/gates-at-f175945-arch-243-2026-12-04.log
# exit 2 when the examined count is zero. Run in a tree that holds no package.xml it prints, verbatim:
# CHECK ERROR: no package.xml found under /ws — refusing to report a result
# transcript: raw/12-check-manifests-empty-tree-e4ece25-dev-204-2026-12-03.log

python3 -B tools/package_state.py check
# exit 0. proving line (at ros2_dev @ f175945, branch ros2_dev; unchanged since e4ece25):
# CHECK PASS: package-state list matches the tree (29 packages)
# transcript: raw/gates-at-f175945-arch-243-2026-12-04.log
# exit 1 on drift, and hard-fails on an EXCLUSION CONFLICT: a package the state list calls built
# while a COLCON_IGNORE marker excludes it.

python3 -B tools/config_census/census.py --expect
# exit 0. proving lines (both, at ros2_dev @ f175945, branch ros2_dev — re-run 2026-12-04 by task-243;
# the figures moved when the costmap layer port merged at 9f18765 (branch ros2_dev): RangeSensorLayer.cfg
# lost its codegen block, flipping live-dr → migrated, so the live half shrank 88 → 74. The older
# figures (4 live-dr / 3 migrated, 88 discovered live) stay true at the trees that printed them —
# e4ece25 and 9f46e70, branch ros2_dev — and the census page's own tree-to-figure table (one row per
# tree, each figure measured at that tree or labelled inherited) is in config_census/README.md):
# no drift: every discovered file is pinned live-dr, every migrated file is undiscovered and still parses to its pinned name set, and no name set moved. (3 live-dr / 4 migrated / 0 absent; 134 names pinned, 74 discovered live)
# transcript: raw/census-at-f175945-arch-243-2026-12-04.log
# generated artifact tools/config_census/census.json matches what this tool generates now (regenerated, not restated)
# transcript: raw/census-at-f175945-arch-243-2026-12-04.log
# the second line is the ARTIFACT GATE (task-227's; on ros2_dev since 9f46e70): the committed census.json
# must match what this tool generates now. Failure shape, exit 1 — measured 2026-12-04 by changing one
# number (cfg_half 17 → 18) in a scratch copy's census.json, never in a real tree:
# STALE ARTIFACT: /root/dsh-workspace/striga/scratch/task-231/plantA/tools/config_census/census.json does not match what census.py generates now.
# transcript: raw/plant-stale-artifact-9f46e70-arch-231.log
# The path in that line is the scratch tree the plant ran in — the tool prints the absolute path of
# the tree it is checking. The gate catches staleness (artifact ≠ generator), never fabrication: a
# wrong figure the generator itself computes passes it. Whether the pins match the tree is the next
# block's job — the trust chain is in config_census/README.md.

python3 -B tools/config_census/plain_reads.py --expect
# exit 0. proving line (at ros2_dev @ f175945, branch ros2_dev — re-run 2026-12-04 by task-243. The
# second half counts the layers' non-.cfg read sites; the layer port at 9f18765 (branch ros2_dev)
# rewrote them, 10 → 6. The old `17 + 10 = 27` stays true at e4ece25 and 9f46e70, branch ros2_dev):
# no drift: 17 (.cfg, pinned in fixture.py and re-parsed from the tree) + 6 (plain reads) = 23, as pinned; and the whole-fixture state check (7 files examined) is clean.
# transcript: raw/plain-reads-at-f175945-arch-243-2026-12-04.log

python3 -B tools/image_recipe_check.py --dockerfile docker/dev/ros2/Dockerfile --image <ref-or-id>
# exit 0. proving line (at ros2_dev @ f175945, branch ros2_dev, run inside the pinned image
# sha256:14ec69b28c4e… — self mode, arch x86_64; unchanged since e4ece25):
#    ASSERTED  every declared package is installed in the image: 14 of 14 found, 0 missing
# transcript: raw/image-recipe-at-f175945-arch-243-container.log
# exit 2 = CANNOT ASK: the recipe parsed to zero packages, or no image was named on a docker host.
```

Two things about the census pair, because they are the reason both exist: they assert the **same**
fixture invariant — per-file parameter **name sets** plus a per-file **migration state** — and a
malformed fixture is refused with **exit 2** by both, so a broken instrument cannot certify the tree.
**Totals are reported, never asserted**: a total that can only shrink as ports land is a countdown, not
a regression test. Quoting the pinned total as "the configuration surface" is wrong — the live surface
is a different number and both are printed.

## The quote gate — pages ↔ transcripts, both directions

`quote_gate.py` (task-218, on `ros2_dev` since `715b738`) checks the **pages**, not the tree: it
enumerates every quoted output line in the agent pages it is pointed at — by default the wave-1 set
named in the script, replaced with `--pages` — fence lines, `# ` proving comments, inline output spans
— and traces each to the transcript **the page itself names**, then reports transcripts no page cites.
The old quote check ran one direction only — "is this hand-typed string in some transcript?"
— which could never ask whether the page actually contains what it claims, so a fabricated quote passed,
and it confirmed generic lines against unrelated logs.

```bash
# run from the WORKSPACE root — the directory holding BOTH the repo checkout and `team/`:
# the transcripts are not in the repo, so this instrument cannot run from /ws alone
python3 -B wt-<id>/tools/quote_gate.py --tree wt-<id> \
  --artifacts team/epic/epic-1-ros2/artifacts/task-204/raw \
  --artifacts team/epic/epic-1-ros2/artifacts/task-212/raw \
  --artifacts team/epic/epic-1-ros2/acceptance/task-213/logs \
  --artifacts team/epic/epic-1-ros2/artifacts/task-223/raw \
  --artifacts team/epic/epic-1-ros2/artifacts/task-231/raw \
  --artifacts team/epic/epic-1-ros2/artifacts/task-240/raw \
  --artifacts team/epic/epic-1-ros2/artifacts/task-243/raw
# exit 0. proving lines (measured 2026-12-04 by task-243, native, at ros2_dev @ f175945 (branch
# ros2_dev), with this page's census block re-quoted at that tip — the counts belong to the page
# state they were measured on and move as pages gain or lose quoted lines):
# examined quotes: 49  (fence 10 / proving-comment 24 / inline 15)
# attributed to a named transcript: 42   unattributed (existence-checked only): 7   failures: 0
# VERDICT: PASS — every quoted line traced to a transcript; both directions reported. exit 0
# transcript: raw/quote-gate-pass1-f175945-arch-243-2026-12-04.log
```

**The `--artifacts` list is part of the command, not optional decoration: it must cover every transcript
directory the pages cite.** Drop one and a correctly traced quote fails anyway: measured 2026-12-04,
dropping `acceptance/task-213/logs` turned the launch page's `Q08`-attributed quote into
`FAIL-DANGLING-CITATION ... the page names a transcript that is not among the loaded files:
team/epic/epic-1-ros2/acceptance/task-213/logs/Q08-gate-no-stubs.log`, exit **1**. That is positional
attribution working as designed — the gate refuses to confirm a quote against a transcript it was never
given — but it reads like the instrument being wrong when the truth is the caller is short one argument.
(The instrument's author warns this shape can also surface as a false `FAIL-FABRICATED`; which label
appears depends on whether the named file is unloaded or the line is simply in no loaded log.)

**Exit convention as everywhere on this page: 0 traced · 1 the answer is no · 2 could not ask** (no
transcripts loaded, a page missing, or zero quotes examined). The failure names, exit 1:

- **`FAIL-WRONG-EVIDENCE`** — the quote exists, but not in the transcript the page names; it was found
  in a different one.
- **`FAIL-FABRICATED`** — the quote is in no loaded transcript at all.
- **`FAIL-DANGLING-CITATION` / `DANGLING-CITATION`** — the page cites a transcript that is not loaded:
  either the evidence is gone or an `--artifacts` directory was omitted.
- **`UNATTRIBUTED-OK`** — the quote exists somewhere but the page names no source: reported, not
  silently passed.

Direction B reports, it does not fail: transcripts cited by **no** page are listed with counts — a
transcript is not required to be quoted.

**What it cannot see — state it, do not lean past it:** whether a quoted line was actually **produced by
the command the page claims**. It proves page↔named-transcript **string agreement, not causation** — a
transcript can contain the same line from an echo, another command, or the harness. An instrument that
checks text cannot certify history. Attribution is positional (same fence / within 3 lines of it / same
line), and matching is substring (`grep -F` semantics), so a fragment of a longer transcript line
matches.

**It is deliberately not wired into `docker/branch-check.sh`, and nobody should "fix" that:** the
transcripts live in `team/`, outside the repository, and the runner mounts only the tree; and the
runner's declared step count is pinned by other branches' evidence. It is a standing instrument **you**
run, not a gate that runs you.

**Where the planted failures went:** the task-218 author keeps `wt-218` because the reproduction commands
in its evidence page reference it, and the plant trees are reproducible from a committed script —
`team/epic/epic-1-ros2/artifacts/task-218/raw/plant-red-proof-9f46e70-dev-218-2026-12-04.sh` — not left
on disk. If a reader wonders where a planted failure is, the answer is in the evidence page
(`team/epic/epic-1-ros2/artifacts/task-218/9f46e70-developer-quote-gate-bidirectional-2026-12-04.md`),
not in `scratch/`.

## What this page does not cover

- **The launch-side instruments are not here and not runnable from here.** `dep_crosscheck.py`,
  `expected_nodes.py`, `env_parity.py` and `ready_gate.py` live in
  [`../src/open_mower/launch/tools/`](../src/open_mower/launch/tools/) and are owned by
  [../src/open_mower/launch/AGENTS.md](../src/open_mower/launch/AGENTS.md). Ownership follows the
  directory the file lives in; a page claiming all of them is how the same commands get several
  owners and start drifting.
- **`image_recipe_check.py` compares exactly one recipe.** It reads the `--dockerfile` you hand it, and
  the branch-verification runner hands it `docker/dev/ros2/Dockerfile`. **The production recipe
  `docker/Dockerfile.proxy` is checked by nothing.** It also asserts only one direction —
  *declared ⊆ installed* — and reports the reverse with counts, because the base image alone carries
  hundreds of undeclared packages.
- **`check_manifests.py` proves manifests parse, not that they are correct**, and
  `package_state.py check` proves the state list matches the tree, not that the classification is
  right.
- **`tools/mqtt_fixture/` is not exercised here.** It checks the outbound MQTT/BSON contract against a
  broker; nothing in the branch-verification runner runs it.
- **The runner's ordering is not here.** Which of these run automatically, and in what order, is the
  root page's: [../AGENTS.md](../AGENTS.md).

Verified at e84607731405f71ff57a713f0ee109cc851ac06e on 2026-12-03 · linux/amd64 · image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc` — that SHA is the tree
every command above was run against: branch `task/204-agents-wave1`, cut from
`ros2_dev @ e4ece2516ffbb5a8a7c999f1700256947f0d9b0a`, and the diff between the two is markdown
only, so every instrument above is byte-identical at both. · evidence:
`team/epic/epic-1-ros2/artifacts/task-204/e846077-developer-agents-verify-2026-12-03.md`
Re-verified cold from the page text alone at 1c00501982c0871459d106c60fe6a95d1b8c4b7b on 2026-12-03: the **instrument lines in the block above** were extracted from this page and run in a fresh container starting at `/`, with no `cd` added by hand — all exit 0, and the proving lines those commands print matched byte-for-byte in that one transcript. **The exit-2 line is not in that transcript**: it comes from a separate run in a tree with no `package.xml` (`raw/12-check-manifests-empty-tree-e4ece25-dev-204-2026-12-03.log`), because the cold pass runs against a real tree. **Who ran it: me, this page's author.** The independent pass is QA's — `team/epic/epic-1-ros2/acceptance/task-213/run.md` (session `qa-213`, 2026-12-03) ran the pages' own blocks verbatim at `task/204-agents-wave1 @ e3f4ddb`, in its own scratch copies, and reported 15 non-build command lines all exit 0 and 29 quoted output lines with 0 unmatched. That pass, not mine, is what the non-build claims on these pages rest on: a command verified only by the person who wrote the sentence about it is not verified. Evidence: `team/epic/epic-1-ros2/artifacts/task-212/1c00501-cold-reader-reverify-2026-12-03.md`.

**Addendum (task-231, architect, 2026-12-04):** the artifact-gate lines in the census block — the second
proving line and the `STALE ARTIFACT` failure shape — were added at `ros2_dev @ 9f46e70` and measured by this
page's editor at that tip: native (Python 3.11.2) and the pinned image (Python 3.12.3, `x86_64`), both exit 0,
both proving lines byte-identical between the two runs; the failure line came from a one-number plant in a
scratch copy, never in a real tree. **Not yet re-run by a stranger** — the same bar the rest of this page held
before QA's cold pass applies to these lines until one runs them. Evidence:
`team/epic/epic-1-ros2/artifacts/task-231/raw/census-at-9f46e70-arch-231-native.log`,
`team/epic/epic-1-ros2/artifacts/task-231/raw/container-both-trees-arch-231.log`,
`team/epic/epic-1-ros2/artifacts/task-231/raw/plant-stale-artifact-9f46e70-arch-231.log`.

**Addendum (task-243, architect, 2026-12-04):** the instrument lines in the block above are now quoted
from my own runs at **`ros2_dev @ f175945` (branch `ros2_dev`)** — the tip read from the forge over
anonymous HTTPS (`git ls-remote --heads`) at run time, not taken from the task text. What moved: the
census pair — `plain_reads.py --expect` prints `17 + 6 = 23` (was `17 + 10 = 27`) and `census.py --expect`
prints `3 live-dr / 4 migrated … 74 discovered live` (was `4 live-dr / 3 migrated … 88 discovered live`) —
both moved with the costmap layer port merge `9f18765` (branch `ros2_dev`); the older figures are named
beside the trees that printed them (`e4ece25`, `9f46e70`, branch `ros2_dev`), not deleted.
`check_manifests.py` (29/0), `package_state.py check` (29) and `image_recipe_check.py` (14 of 14) print
the same lines at the tip and were re-run there anyway. **Runs:** census pair and the two gates — native,
Python 3.11.2, exit 0 each (`raw/plain-reads-at-f175945-arch-243-2026-12-04.log`,
`raw/census-at-f175945-arch-243-2026-12-04.log`, `raw/gates-at-f175945-arch-243-2026-12-04.log`);
`image_recipe_check.py` — inside the pinned image `sha256:14ec69b28c4e…`, `docker run --rm --platform
linux/amd64` + bind mount of my own worktree, self mode, exit 0
(`raw/image-recipe-at-f175945-arch-243-container.log`). The quote-gate block's counts are my own run at
this page's tree, exit 0 (`raw/quote-gate-pass1-f175945-arch-243-2026-12-04.log`); its `--artifacts` list
covered every transcript directory the agent pages cited **at that tree** — task-223's and task-240's logs
had joined the pages without joining this command, which is exactly the dangling-citation shape the block
warns about. **That coverage was a statement about the pages as they were at `f175945`, not a standing
fact: it is the pages' citations that decide the list, and they move.** See the task-249 addendum for what
has since joined them.
The artifact-gate proving line was re-run by a different session than its author at the tip (exit 0), so
the task-231 addendum's "not yet re-run by a stranger" is now half-cleared: native yes, container no.
**Not re-run by this pass:** the exit-2 empty-tree line and the `STALE ARTIFACT` plant line — failure
shapes, kept at the trees named beside them; the native-vs-container byte-identity of the census pair at
this tip (task-231 measured it at `9f46e70`, branch `ros2_dev` — inherited, not re-measured here); the
launch-side instruments (not this page's). **Reachability, re-checked 2026-12-04:** every SHA this page
cites or keeps — `e4ece25`, `9f46e70`, `715b738`, `e846077`, `1c00501`, `e3f4ddb`, `9f18765`, `f175945` —
is an ancestor of `ros2_dev` (`git merge-base --is-ancestor`). **Reported, not edited (out of scope, and
true of the census page as it stood at `f175945`):** `tools/config_census/README.md` repeats the older
census figures (`4 live-dr / 3 migrated`, `17 + 10 = 27`) in several places — every instance names the tree
it holds on, so none is unlabelled-stale, and at that tree the page carried no line for the tip;
`tools/README.md` carries none of these figures. `df /` before and after this task: 97% used, ~3.6 G free —
no build, no lock, the one container was `--rm`.

**Addendum (task-249, architect, 2026-12-04):** every pointer on this page that **counted** something owned
by another page now **describes** it. A count written here is a second copy of a fact someone else keeps,
and it goes false the moment they change it — the same reason this page stopped quoting package counts as
constants. What changed: the pointer to the census page's table, now named by what that table *is* (one row
per tree, each figure measured at its tree or labelled inherited) instead of by its row count; the quote
gate's page set, now named as the pages the script is pointed at, with `--pages` as the override, instead of
a number; the instrument-line counts in the cold-pass paragraph and in the task-243 addendum (the block sits
directly above them, and the count was a copy of something this page keeps changing — it is true only as long
as nobody adds an instrument to the block, which is the whole point of not writing it down);
the coverage clause in that addendum, now dated to the tree whose page state made it true; and the
census-page report in that addendum, which named a gap task-246 has since closed on the census page itself.
**No row count, page count or line count is restated anywhere on this page, including in this paragraph.**
**Re-read at `ros2_dev @ f443cda` (branch `ros2_dev`; the tip read from the forge over anonymous HTTPS
`git ls-remote --heads` at run time, not taken from any task text):** `tools/config_census/README.md` — its
tree-to-figure table is one row per tree and its last column labels each figure as measured at that tree or
inherited, so the description this page now gives is true of the page it points at; `tools/quote_gate.py` —
its default page list and its `--pages` flag are what the new wording describes.
**Quote gate re-run natively at this branch tip, before and after the edit, with the block's own
`--artifacts` list: the examined-quote counts did not move**, because no quoted line was added or removed —
every edit here is prose inside a `# ` comment or in body text, and the gate enumerates only fence lines,
`# ` comments immediately followed by a `# transcript:` line, and inline output spans. **That run is this
page editor's; no transcript was written for it, because this task's write scope is this one markdown file.
Read it as author-verified, not as a stranger's pass.**
**Reported, not fixed — and deliberately not fixed here:** at `f443cda` the gate run with the block's own
`--artifacts` list no longer exits 0. The agent pages have gained citations to transcript directories the
list does not carry — task-244's and task-245's logs joined the pages without joining this command, the
exact dangling-citation shape the block warns about — and the same run reports spans on the launch page that
no loaded transcript contains. The block's counts stay labelled to `f175945`, where they were measured.
Directories added to a command whose proving lines were measured without them would leave the block quoting
output its own command no longer prints, and a corrected block needs a transcript this task may not write:
that is a page-refresh task with its own evidence, not a wording fix inside this one.

