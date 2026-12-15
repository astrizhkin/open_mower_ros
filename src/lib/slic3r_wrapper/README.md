# slic3r_wrapper — the ament build wrapper around the vendored Slic3r fork

**TIER: contract for the build, not for the product.** This package exposes no ROS
interface. What it exports is a CMake package, and the contract is the shape of that
package: the target name, the include layout, and which Clipper gets linked. The product
contract — the service the planner offers and the path it returns — lives on
[the planner's page](../slic3r_coverage_planner/README.md).

## What it exposes

| | |
|---|---|
| CMake package | `slic3r_wrapper`, resolvable with `find_package(slic3r_wrapper REQUIRED)` |
| imported target | `slic3r_wrapper::slic3r_wrapper` (an `INTERFACE` target) |
| archives installed | `libslic3r`, `admesh`, `BSpline`, `clipper`, `expat`, `polypartition`, `poly2tri`, `ZipArchive`, `miniz` — the nine static libraries the fork builds (`SLIC3R_STATIC ON`) |
| include path | `xs/src/` **and** `xs/src/libslic3r/` **flat**, plus `libslic3r/IO`, `admesh`, `BSpline`, `expat`, `poly2tri{,/sweep,/common}`. A consumer writes `#include "ClipperUtils.hpp"`, not a path-qualified include |
| Clipper | **the fork's own bundled Clipper** (`xs/src/clipper.hpp`, `CLIPPER_VERSION "6.4.2"`). No distro Clipper is linked, and `libpolyclipping-dev` must not be added to an image that links this one — two Clippers in one binary is a behaviour change, not a build fix |
| what it does **not** build | the Slic3r application and its GUI. The vendored `src/CMakeLists.txt` declares `add_executable(slic3r slic3r.cpp)` unconditionally; the subdirectory is added `EXCLUDE_FROM_ALL` and a `slic3r_wrapper_libs` target names exactly the nine libraries, so `all` builds those and never compiles the application |

The classes are reachable by their **unqualified** names — `Polygon`, `Point`, `Polygons`,
`scale_`, `unscale`, `offset`, `union_ex`, `_clipper` — because
`xs/src/libslic3r/libslic3r.h` ends with `using namespace Slic3r;`. Nothing here hides them
behind a qualified alias. An alias would force a source change on every consumer, which is
a behaviour-bearing edit, not a build fix.

## What consumes it

| consumer | what it takes |
|---|---|
| [`slic3r_coverage_planner`](../slic3r_coverage_planner/) | the planning surface: `ExPolygon`, `Polyline`, `Surface`, `PerimeterGenerator`, `Fill/FillRectilinear`, `Fill/FillConcentric`, `ExtrusionEntityCollection`, `ClipperUtils` |
| `mower_map` (`mower_map_service`, not yet built on this branch) | the geometry surface: `Slic3r::Polygon` (`points`, `area()`, `simplify(double, Polygons&)`), `Slic3r::Point`, `Slic3r::Polygons`, `scale_`, `unscale`, through the single header `ClipperUtils.hpp`. Its `CMakeLists.txt` already links `slic3r_wrapper::slic3r_wrapper` behind `MOWER_MAP_BUILD_NODE` |

## How to build it

```bash
git submodule update --init src/lib/Slic3r     # the fork, pinned at 48ab075c — empty in a fresh worktree
touch src/lib/Slic3r/COLCON_IGNORE             # after the init, before the build — see the trap below
colcon build --merge-install --packages-up-to slic3r_coverage_planner
```

**The `touch` line is part of the build, not an optional extra.** Without it the build walks the
fork's own catkin manifest, finds a second package named `slic3r_wrapper`, and fails in a way that
reads like a manifest bug. The reason is the next section.

The submodule is a **dependency checkout, not a vendored directory**: `git ls-files -s
src/lib/Slic3r` returns mode `160000` (a gitlink), and `.gitmodules` points it at
`https://github.com/astrizhkin/Slic3r`. It is fetched over anonymous HTTPS — no credential
is needed, and the fork's `master` is at the pinned commit, so a fresh clone reproduces it.
This package's `CMakeLists.txt` fails with a named remedy if the directory is empty, rather
than configuring against nothing.

Build dependencies, as measured on the ROS 2 dev image (`jazzy`, amd64):

| needed by the build | already in the dev image? |
|---|---|
| `cmake` ≥ 3.16, `make`, `g++` | yes |
| `libboost-system-dev`, `libboost-thread-dev` (Boost 1.83) | yes |
| **`libboost-filesystem-dev`** | **no** — `find_package(Boost … COMPONENTS filesystem)` fails with `Could NOT find Boost (missing: filesystem)`. `libslic3r` calls `boost::filesystem` in `IO.cpp`, `Model.cpp`, `Print.cpp` and `IO/AMF.cpp`, so this is not a spurious requirement. Declared in `package.xml`; the rosdep key resolves to the apt package of the same name |
| `Threads` (pthread) | yes (found by the vendored build itself) |

`Boost_NO_BOOST_CMAKE` is left to the vendored build, and Boost is exported as plain link
names (`boost_thread`, `boost_filesystem`, `boost_system`) rather than `Boost::*` imported
targets: an exported target may only reference imported targets a consumer can recreate,
and `ament_export_dependencies()` re-finds a package with no components.

## The trap this package creates

The fork carries its **own** catkin wrapper — `src/lib/Slic3r/package.xml`, whose package
name is also `slic3r_wrapper`. With the submodule populated, `colcon list` therefore
discovers **two** packages called `slic3r_wrapper`:

```
slic3r_wrapper  src/lib/Slic3r              (ros.catkin)
slic3r_wrapper  src/lib/slic3r_wrapper      (ros.ament_cmake)
```

**The gitlink rule keeps the fork out of the package counts.** A path whose entry in the git index is
mode `160000` — a gitlink, a submodule commit pointer — is not a package directory of this
repository, **whether or not this worktree fetched it**, so nothing under one is examined,
marked or counted. The rule lives in `gitlinks()` in
[`../../../tools/gitlinks.py`](../../../tools/gitlinks.py), which the Python instruments import, and
in the step-8 gitlink block of [`../../../docker/branch-check.sh`](../../../docker/branch-check.sh),
which the runner runs; both read the **index**, and where the index is unreachable — a
linked worktree bind-mounted into a container has a `.git` *pointer file* to a host path, so
`git ls-files` dies with `fatal: not a git repository` — they fall back to the committed
`.gitmodules` path list, never to an existence test. (The retired `docker/gen-colcon-ignore.sh`
was the third implementation of this rule until the owner ruling of 2026-12-15, board task-139;
it also could never write a `COLCON_IGNORE` inside the submodule, for exactly this reason.)

**What that does not change is colcon itself.** Colcon's own discovery still finds the fork's
catkin manifest in a populated submodule, so the marker remains a **build-step requirement**,
not a tracked file.

**Who creates it changed on 2026-12-05 (task-273), and this page used to say the wrong thing.**
It said the marker "is the `touch` line in the build block above, and the image recipe has to
create the same file there", and that "a tree-clean proof must be taken with that marker absent".
Both are now false for anything run through the runner: `docker/branch-check.sh` has a
**pre-build gate** that (a) refuses with **exit 2** and prints
`git submodule update --init src/lib/Slic3r` when the fork is absent — it tests
`src/lib/Slic3r/src/CMakeLists.txt`, the same test `slic3r_wrapper`'s own configure uses, so the
runner and the package cannot disagree about what "populated" means — and (b) **creates
`src/lib/Slic3r/COLCON_IGNORE` itself** if it is missing, and says which of the two it did.

The consequence for a clean-tree proof is the opposite of what this page used to instruct.
**After a runner pass the tree WILL report ` M src/lib/Slic3r`, because the runner put the marker
there.** A proof that demands the marker absent now fails on a tree that is actually clean, and a
proof that silently reports zero dirty lines is hiding the marker. The correct proof prints the
porcelain output and names the single line.

The image recipe (DevOps) still has to create the marker for a **production** image build, which
does not go through the runner — that part of the old sentence was right about the wrong audience.

**Every package count in this repository is now gitlink-independent, and this page states the
rule and carries no number.** The same index rule applies to every tree-walking instrument —
`tools/package_state.py`, `tools/check_manifests.py`, all sharing
`tools/gitlinks.py`, and the runner's step-8 block implementing it a second time — so what they examine no longer depends on whether this worktree fetched
the submodule. Read the counts from the instruments, in the tree you are standing in:
`python3 -B tools/check_manifests.py` prints `manifests examined: <n>` beside its own
`gitlinks skipped (…; source: <source>): <n> <paths>` line, and `python3 -B tools/package_state.py check` prints the count it examined
(`CHECK PASS: … (<n> packages)`). **If that
gitlink line reports 0 in a tree that has submodules, the rule did not run**, and the counts
beside it describe somebody else's repository as well as this one. (The generator whose `==` lines
this page used to point at was retired on 2026-12-15 by owner ruling — board task-139.)

The symptom this section used to describe — the state check red in an empty-submodule worktree
and green in a populated one — was the instruments walking the fork's manifest, whose `<name>`
duplicates this package's. That is retired: at this tip, in a worktree with the submodule
deinitialised, `python3 tools/package_state.py check` exits **0** with
`CHECK PASS: package-state list matches the tree`, and the fork's manifest is not in
`tools/PACKAGE_STATE.txt`. **Do not re-baseline that file by hand to make a tree green** — it is
generated by `python3 tools/package_state.py baseline`; if the fork's manifest reappears in it,
that is an instrument regression to chase, not a row to edit out.

## Licence, stated once

The vendored Slic3r fork is **AGPL-3.0** (`src/lib/Slic3r/LICENSE`), and it was already
vendored in this repository on the ROS 1 line. This package restores that build; it does
not change the licence position. `package.xml` declares `AGPL-3.0` because that is the
licence of what this package builds and links into the planner. Whether the owner wants to
keep an AGPL geometry engine at all is a decision recorded in the epic, not one made here.
