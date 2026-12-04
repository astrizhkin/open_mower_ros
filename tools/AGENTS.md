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

## The quote gate — retired, not relocated

There used to be a section here owning `tools/quote_gate.py`, the instrument that checked whether the
agent pages quote only lines that appear in the transcripts they name. **It is gone** (`TEAM.md` §5
rule 19, task-256): the runner invokes it at no step, so it was never a gate — it was a file somebody
maintained by hand and nobody ran — and it read `team/`, which is outside the repository the runner
mounts. Its history stays in the dated addenda below (task-218, -231, -243, -249, -250, -251, -252):
those records say what it reported at the trees it was run at, and they are not commands to copy.

The pages it policed are being rewritten to a shape that does not depend on it: a page carries the
instrument's own line beside the command that printed it, and the transcript sits with the evidence,
not in the repository. It was **deleted, not moved** — unlike the census and launch instruments, which
were relocated to `team/tools/` because someone still runs them. Nobody ran this one, and the rule that
removed it does not preserve a tool for a reader who might want it.

## What this page does not cover

- **The launch-side instruments are not here and not runnable from here.** `dep_crosscheck.py` and
  `deployed_params_check.py` live in
  [`../src/open_mower/launch/tools/`](../src/open_mower/launch/tools/) and are owned by
  [../src/open_mower/launch/AGENTS.md](../src/open_mower/launch/AGENTS.md). Ownership follows the
  directory the file lives in; a page claiming all of them is how the same commands get several
  owners and start drifting. The instruments that read the **live graph** (`ready_gate.py`,
  `expected_nodes.py`, `env_parity.py`) left the repository with task-256 and live in the harness area
  at `team/tools/launch/`; their command lines are in `team/tools/README.md`, not on any page here.
- **`image_recipe_check.py` compares exactly one recipe.** It reads the `--dockerfile` you hand it, and
  the branch-verification runner hands it `docker/dev/ros2/Dockerfile`. **The production recipe
  `docker/Dockerfile.proxy` is checked by nothing.** It also asserts only one direction —
  *declared ⊆ installed* — and reports the reverse with counts, because the base image alone carries
  hundreds of undeclared packages.
- **`check_manifests.py` proves manifests parse, not that they are correct**, and
  `package_state.py check` proves the state list matches the tree, not that the classification is
  right.
- **The MQTT contract check is not here and not in this repository.** `tools/mqtt_fixture/` was moved
  to the harness area at `team/tools/mqtt_fixture/` by task-256: nothing in the branch-verification
  runner runs it, so a green branch check says nothing about the outbound MQTT/BSON contract. Its
  command lines live with it in `team/tools/README.md`.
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

**Addendum (task-250, architect, 2026-12-04):** the quote-gate block above is re-quoted from my own
runs at **`ros2_dev @ df367c4` (branch `ros2_dev`)** — the tip read from the forge over anonymous
HTTPS `git ls-remote --heads` at run time. It had moved twice since the finding was written
(`f443cda` → `2ae5eb5` → `df367c4`), which is why the failing set was re-derived from a run rather
than inherited from the task text. **The seven spans the finding named are not the seven the gate
names at this tip:** the union-header fence lines and the three inline spans it lists come back
`UNATTRIBUTED-OK` here — the strings are in loaded logs, the pages simply name no source beside them —
while the seven that do fail are six on the launch page and one on the root page. Anyone working from
the older list would fix the wrong seven.

**What the seven turned out to be:** page-shape and quote-fidelity defects, not missing runs. Every one
was found in the transcript the page already names once the page quoted it the way the log prints it —
a three-space indent the transcript line does not have, a sentence sitting where the gate reads a
proving comment, and an ellipsis-abbreviated warning, which is the one to treat most seriously because
it looks like fidelity and is not. **Fixed on the launch page, in its own markdown-only commit:** the
two product-start markers' indentation, the two union-graph warnings restored in full with the
transcript named beside the fence, the marker-grep answer and recorded return code, and the refusal
message's own gate-inputs line; the launch-lifetime sentence is now prose, because it always was
prose. **Not fixed here, routed with the fix written out:** the root page's buried step-9 line
(task-251) and the citation regex reading a transcript name out of a logger name (task-252). The
block stays red until those land; the run that clears each one will be named beside it, so the page's
history shows the sequence instead of hiding it.

**Re-runs:** native, Python 3.11.2, from the workspace root with both the checkout and `team/`
visible — the reproduction is the block's own command, nothing else. Transcripts under
`team/epic/epic-1-ros2/artifacts/task-250/raw/`, in the order they were taken:
`raw/01-quote-gate-block-verbatim-df367c4-arch-250-2026-12-04.log` — the block's seven-directory list
run exactly as printed, exit 1, 47 counted failures, which is the finding this task was cut to close;
`raw/02-quote-gate-artifacts-complete-df367c4-arch-250-2026-12-04.log` — the same command with the
directory list derived from the pages' citations, 7 failures and Direction B clean;
`raw/03-quote-gate-launch-fixed-10dirs-cf92f3c-arch-250-2026-12-04.log` — after the launch-page fix,
ten directories, the run this block quotes;
`raw/04-quote-gate-block-refreshed-df367c4-arch-250-2026-12-04.log` — the self-citation cycle, two
passes into one filename, both reporting 3;
`raw/05-selfecho-control-prefix-pages-df367c4-arch-250-2026-12-04.log` — the self-echo control above;
`raw/06-quote-gate-final-state-df367c4-arch-250-2026-12-04.log` — the block's own final state,
reproducing run 03 figure for figure: 64 examined, 51 attributed, 13 unattributed, 1 Direction-A
failure, the same verdict line, and the block's own quoted verdict line now tracing OK to the
transcript it names.

**The finding about citing your own run, which is the part worth keeping.** A block that names the run
it is quoting has to quote the verdict that run prints, and a verdict that counts failures counts the
block quoting it: quote 2 and the run reports 3, quote 3 and the run reports 2. There is no
self-consistent number, so the block quotes a run taken *before* the block existed and a later run
reproduces it — which is why run 03 is cited and run 06 is not. Task-243's block got away with
self-citation because a `PASS` line carries no count; the moment the verdict line counts something, the
cycle starts. Same trap, smaller: a citation to a run that has not happened yet dangles in the very run
it names, so run 06 is named in this addendum and not inside the fence.

**Inherited, not re-run:**
every instrument behind the launch page's quotes — no build, no lock, no container, this task ran
nothing but the gate — and the `f175945` figures, kept beside the tree that printed them.
**Reachability, re-checked 2026-12-04:** every SHA this block cites — `f175945`, `df367c4`, and the
trees named by the transcripts it names (`e4ece25`, `9f18765`, `9f46e70`, `715b738`, `653e66c`,
`89ed705`, `7dc93a3`, `bf1a47d`) — is an ancestor of `ros2_dev` (`git merge-base --is-ancestor`);
`eee9aad` was **not** one when this was written, and every clause holding on it said so — that has since
changed, and the correction is in the re-quote addendum below rather than edited into this sentence.
`df /` before and after this task:
96% used, 3.9 G free both times — no build, no lock, no container; the scratch copy of the six pages
the control run used is six markdown files from `git show` and was removed, its reproduction being the
`git show` commands themselves.

**Re-quote (task-250 second pass, architect, 2026-12-04), at `ros2_dev @ fab5a59` (branch `ros2_dev`;
tip read from the forge over anonymous HTTPS `git ls-remote --heads` at run time).** The two routed
tasks landed and the block is re-quoted from my own runs at the new tip, on branch
`task/250-quote-gate-block-requote` in `wt-250b` (the first worktree was removed after its merge).
**What made it green — two changes outside this page, each with its own before/after run, and no
re-wording of the block:** the root page gave the runner's step-9 could-not-ask line its own
proving-comment line (task-251, commit `6809438`; before/after runs in `artifacts/task-251/raw/`), and
the citation regex gained a boundary assertion after the log-file extension (task-252, commit
`6087671`; before/after plus the two controls in `artifacts/task-252/raw/`).
**The residue, which is the finding this pass exists to record:** the false citation the instrument
used to invent had been written on *this* page as a bare word while describing the defect, and a
standalone token ending in the log-file extension is what a citation looks like to the regex — so the
page documenting the defect was generating a fresh instance of it, and the fixed instrument reported
it (`raw/08-quote-gate-tip-fab5a59-derived-9dirs-arch-250-2026-12-04.log`, exit 1, one dangling
citation, sourced from this page). The instrument was not widened to stop matching that word — that is
the widening the task ruled out — the page stopped writing it, and the next run went green
(`raw/09-…-11dirs-with-clearing-runs…` exit 1 → `raw/10-quote-gate-token-fixed-11dirs-fab5a59…` exit 0,
the run this block quotes; `raw/11-quote-gate-block-requoted-final-state-fab5a59…` confirms the block's
final state at the same figures and is named here rather than cited inside the fence, because a
citation to a run that has not happened yet dangles in the very run it names;
`raw/13-quote-gate-requote-committed-shape-fab5a59-arch-250-2026-12-04.log` re-confirms the same three
lines after this addendum itself was written). Same class as prose
dressed as output: the instrument reads the shape of the text, not the writer's intent, so a page that
quotes a defect in the instrument's own notation re-creates it.
**The `--artifacts` list was re-derived, not carried forward:** 66 distinct cited basenames at this
tip, none absent from the epic, resolving in exactly the eleven directories the block now names;
`task-212/raw` left the list because no citation resolves there, checked by a control run that answers
identically with it added back (`raw/12-control-task-212-dropped-from-list-fab5a59…`).
**Reported, not fixed — and it is the more important half of this pass: a green gate over a stale
page.** The task-209 merge (`e260f28`, whose branch commits include `eee9aad`) changed the launch tree
this page's neighbour documents: at this tip the union node list carries the header in the file itself
and `stub_graph.launch.py` requires `manifest:=` and refuses the union before any process starts. The
launch page still says *at this tip* that the launcher declares `manifest` with a default and
hard-codes the union path, and its marker-grep block still answers `0` with `GREP_RC=1`. Those
clauses were true at `bf1a47d`, the tree their transcripts were taken at, and are false at this tip —
and the quote gate reports **PASS** anyway, because it checks page↔named-transcript string agreement,
not the tree. That is the limitation stated under *What it cannot see* above, now with a worked
instance: green means the page says what its evidence says, not that the evidence still describes the
tip. Not this page's text and not this page's instruments, so it is routed to that page's owner rather
than edited here.
**Reachability, re-checked 2026-12-04 at this tip** (`git merge-base --is-ancestor` against
`ros2_dev @ fab5a59`): ancestors — `fab5a59`, `6087671`, `e883a29`, `6809438`, `b6dd138`, `e260f28`,
`df367c4`, `f175945`, `f443cda`, `2ae5eb5`, and the trees named by the transcripts this block cites
(`e4ece25`, `9f18765`, `9f46e70`, `715b738`, `653e66c`, `89ed705`, `7dc93a3`, `bf1a47d`). **Correction
to the paragraph above:** `eee9aad` **is** now an ancestor — the task-209 merge `e260f28` brought it
in — so any clause on any page that held on it only because it was off the integration branch needs
re-reading; the sentence above is left as written and marked corrected here, not rewritten.
`df /` before and after this pass: 96% used, 3.9 G free both times. **Not re-run by this pass:** every
instrument behind the launch page's quotes, and the launch page's own claims about the launch tree —
this pass ran the quote gate and nothing else.

