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

`docker/gen-colcon-ignore.sh` classifies the first as catkin and marks it — but the marker
file would live **inside the submodule**, which this repository cannot version. So the
marker is a **build-step requirement**, not a tracked file: it is the `touch` line in the
build block above, and the image recipe has to create the same file there.

Without it, colcon sees the catkin manifest and the build dies on a package this branch
does not build. With it, `git status --porcelain` in the superproject prints
` M src/lib/Slic3r` (untracked content inside a submodule) — so a tree-clean proof must be
taken with that marker absent, and the recipe must create it. This is a decision for the
image recipe (DevOps), not something to hide in a build file.

**The same asymmetry moves every package count in this repository, so this page states the
rule and carries no number.** The submodule carries its own `package.xml` — its `<name>` is
also `slic3r_wrapper` — and the tree instruments walk it as if it were a package of this
repository, so what they examine depends on whether the submodule is populated. Read the
counts from the instruments, in the tree you are standing in: `./docker/gen-colcon-ignore.sh`
with no flag is a dry run and prints its own `== examined:` / `== excluded …` / `== kept …`
lines, and `python3 tools/package_state.py check` prints the count it examined. Until those
instruments skip paths that are gitlinks, a populated submodule adds one manifest to the
examined count and one row — with a duplicate package name — to `tools/PACKAGE_STATE.txt`.
That is why the state check is red in an empty-submodule worktree and green in a populated
one: it is an instrument defect, not a tree defect. **Do not re-baseline
`PACKAGE_STATE.txt` to make one tree green** — whichever of the two states is committed, the
other tree goes red.

## Licence, stated once

The vendored Slic3r fork is **AGPL-3.0** (`src/lib/Slic3r/LICENSE`), and it was already
vendored in this repository on the ROS 1 line. This package restores that build; it does
not change the licence position. `package.xml` declares `AGPL-3.0` because that is the
licence of what this package builds and links into the planner. Whether the owner wants to
keep an AGPL geometry engine at all is a decision recorded in the epic, not one made here.
