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
# exit 0. proving line:
# manifests examined: 29, invalid: 0
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log
# exit 2 when the examined count is zero. Run in a tree that holds no package.xml it prints, verbatim:
# CHECK ERROR: no package.xml found under /ws — refusing to report a result
# transcript: raw/12-check-manifests-empty-tree-e4ece25-dev-204-2026-12-03.log

python3 -B tools/package_state.py check
# exit 0. proving line:
# CHECK PASS: package-state list matches the tree (29 packages)
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log
# exit 1 on drift, and hard-fails on an EXCLUSION CONFLICT: a package the state list calls built
# while a COLCON_IGNORE marker excludes it.

python3 -B tools/config_census/census.py --expect
# exit 0. proving lines (both, at ros2_dev @ 9f46e70):
# no drift: every discovered file is pinned live-dr, every migrated file is undiscovered and still parses to its pinned name set, and no name set moved. (4 live-dr / 3 migrated / 0 absent; 134 names pinned, 88 discovered live)
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log
# generated artifact tools/config_census/census.json matches what this tool generates now (regenerated, not restated)
# transcript: raw/census-at-9f46e70-arch-231-native.log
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
# exit 0. proving line:
# no drift: 17 (.cfg, pinned in fixture.py and re-parsed from the tree) + 10 (plain reads) = 27, as pinned; and the whole-fixture state check (7 files examined) is clean.
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log

python3 -B tools/image_recipe_check.py --dockerfile docker/dev/ros2/Dockerfile --image <ref-or-id>
# exit 0. proving line:
#    ASSERTED  every declared package is installed in the image: 14 of 14 found, 0 missing
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log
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
enumerates every quoted output line in the six agent pages — fence lines, `# ` proving comments, inline
output spans — and traces each to the transcript **the page itself names**, then reports transcripts no
page cites. The old quote check ran one direction only — "is this hand-typed string in some transcript?"
— which could never ask whether the page actually contains what it claims, so a fabricated quote passed,
and it confirmed generic lines against unrelated logs.

```bash
# run from the WORKSPACE root — the directory holding BOTH the repo checkout and `team/`:
# the transcripts are not in the repo, so this instrument cannot run from /ws alone
python3 -B wt-<id>/tools/quote_gate.py --tree wt-<id> \
  --artifacts team/epic/epic-1-ros2/artifacts/task-204/raw \
  --artifacts team/epic/epic-1-ros2/artifacts/task-212/raw \
  --artifacts team/epic/epic-1-ros2/acceptance/task-213/logs \
  --artifacts team/epic/epic-1-ros2/artifacts/task-231/raw
# exit 0. proving lines (measured 2026-12-04, native, at this page's task-231 tree rebased onto 715b738):
# examined quotes: 36  (fence 7 / proving-comment 23 / inline 6)
# attributed to a named transcript: 29   unattributed (existence-checked only): 7   failures: 0
# VERDICT: PASS — every quoted line traced to a transcript; both directions reported. exit 0
# transcript: raw/quote-gate-final-arch-231.log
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
  directory the file lives in; a page claiming all of them is how the same four commands get four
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
Re-verified cold from the page text alone at 1c00501982c0871459d106c60fe6a95d1b8c4b7b on 2026-12-03: the **five instrument lines in the block above** were extracted from this page and run in a fresh container starting at `/`, with no `cd` added by hand — all exit 0, and the five proving lines those commands print matched byte-for-byte in that one transcript. **The exit-2 line is not in that transcript**: it comes from a separate run in a tree with no `package.xml` (`raw/12-check-manifests-empty-tree-e4ece25-dev-204-2026-12-03.log`), because the cold pass runs against a real tree. **Who ran it: me, this page's author.** The independent pass is QA's — `team/epic/epic-1-ros2/acceptance/task-213/run.md` (session `qa-213`, 2026-12-03) ran the pages' own blocks verbatim at `task/204-agents-wave1 @ e3f4ddb`, in its own scratch copies, and reported 15 non-build command lines all exit 0 and 29 quoted output lines with 0 unmatched. That pass, not mine, is what the non-build claims on these pages rest on: a command verified only by the person who wrote the sentence about it is not verified. Evidence: `team/epic/epic-1-ros2/artifacts/task-212/1c00501-cold-reader-reverify-2026-12-03.md`.

**Addendum (task-231, architect, 2026-12-04):** the artifact-gate lines in the census block — the second
proving line and the `STALE ARTIFACT` failure shape — were added at `ros2_dev @ 9f46e70` and measured by this
page's editor at that tip: native (Python 3.11.2) and the pinned image (Python 3.12.3, `x86_64`), both exit 0,
both proving lines byte-identical between the two runs; the failure line came from a one-number plant in a
scratch copy, never in a real tree. **Not yet re-run by a stranger** — the same bar the rest of this page held
before QA's cold pass applies to these lines until one runs them. Evidence:
`team/epic/epic-1-ros2/artifacts/task-231/raw/census-at-9f46e70-arch-231-native.log`,
`team/epic/epic-1-ros2/artifacts/task-231/raw/container-both-trees-arch-231.log`,
`team/epic/epic-1-ros2/artifacts/task-231/raw/plant-stale-artifact-9f46e70-arch-231.log`.

