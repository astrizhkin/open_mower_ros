"""`launch/include/_record.launch` in ROS 2 Python launch.

`rosbag record` is `ros2 bag record` in ROS 2. The topic-exclusion regex carried the ROS 1
names verbatim; it keeps the ROS 1 *intent* — keep the heavy map streams out of the diag bag —
and that intent is now expressed against the names this graph actually puts on the wire
(task-106, below). `RECORDINGS_PATH` stays a hard-required environment name.

An earlier draft named `rosbag2_transport/rosbag2_recorder` as a node executable; that name
does not exist in the Jazzy base image and the launch said so. `ros2 bag record` is the CLI
that does exist, so the recorder is an ExecuteProcess, and whether rosbag2 is installed in a
given image is an image question, not something this file should paper over.

The flag mapping, written at the site because the previous draft's flags were not arguments
this CLI accepts (LAUNCH-PARITY F1/F6; every spelling below was read out of
`ros2 bag record --help` **in the pinned dev image** — not from upstream docs):

| ROS 1 (`_record.launch:14,17`)              | this file                              | note |
|---------------------------------------------|----------------------------------------|------|
| `-e <regex>`                                | `--regex <regex>` (`-e` is its short form) | one option, **one** value. The pattern is a *negated lookahead* — it is an include filter that excludes, and that is how the ROS 1 file expressed "everything except the heavy ones" too, so the pattern carries verbatim. |
| `--split --duration 1h`                     | `--max-bag-duration 3600`              | seconds. The previous draft wrote `--max-bag-size 3600`, and `-b/--max-bag-size` is **bytes** ("Maximum size in bytes before the bagfile will be split"), so it asked for a split every ~3.6 KB, not every hour. |
| `--max-splits 6`                            | *(no equivalent)*                      | **`--max-bag-files` is not an option in this Jazzy build** — measured: the pin's `ros2 bag record --help` prints no such flag. So splits accumulate instead of rolling; `launch/README.md:243-247` owns that consequence. The draft passed the flag anyway, which is a second argument the CLI rejects. |
| `-j` (bz2 bag compression)                  | *(not mapped)*                         | Jazzy offers `--compression-mode file --compression-format zstd` — a different codec, and the bags a field machine reads are written by this same recorder. Left off, deliberately, rather than silently changing the artifact format on a parity fix. |
| `-o $(env RECORDINGS_PATH)/$(arg prefix)`   | `-o [RECORDINGS_PATH, "/", prefix]`    | same path, built as substitutions. |

The filter is not taken on faith either: the argv this file builds was run in the pin against
a live publisher on `/probe/chatter` and one on `/heatmap/probe_cloud`, and `ros2 bag info`
listed the first and not the second — `team/epic/epic-1-ros2/acceptance/L86/raw/05-*`.
`--exclude-regex` exists in this build and would be the more idiomatic spelling of the same
intent; the verbatim `--regex` route is the one that keeps the XML's pattern and its comment
("To drop another topic, add `|<topic>$` to the group before `).*`") true, so that is what
this file uses.

THE PATTERN MOVED, THE INTENT DID NOT (task-106, 2026-12-11). The verbatim ROS 1 pattern was
measured to be **applied correctly** and to be **covering nothing on this graph**: STEP 0
(`team/epic/epic-1-ros2/acceptance/T106/raw/step0-mechanism-experiment.txt`) started this very
file through `ros2 launch` against a publisher named exactly like the era entry
`/move_base_flex/global_costmap/costmap_updates` and the recorder did not subscribe to it, while
the same publishers all landed with no `--regex`; and of the 106 topics a bench bag carried, the
era pattern dropped **none**. Reason: `move_base_flex` and the ROS 1 `costmap_2d_node` host are
gone, so the prefix those names carried is a name that no longer exists, and nav2 republishes
the same grids under its own hosts. The bench bag was 4.54 MB/s (1,855,335,617 B / 408.99 s;
the owner-visible consequence: ~16 GB/h of diag bag with the recorder on by default), and a
`--topic-types` capture of the four grid types alone measured 267 MiB / 57.5 s — i.e. the map
republishes are the bag.

So the heavy-map rule is stated by SHAPE rather than by name, because naming is what drifted:
a nav2 costmap host publishes four spellings of every grid it holds — `<x>`, `<x>_raw`,
`<x>_updates`, `<x>_raw_updates` — for the host's own costmap **and** for each of its layers,
under whatever host prefix nav2 gives it. Measured spellings on the product graph: `/costmap*`
and `/uss_layer*` (the standalone `uss_costmap` node, root namespace), `/global_costmap/{costmap,
static_layer}*`, `/local_costmap/{costmap,static_layer,contact_layer}*`. The era entries stay,
so nothing the XML guarded is quietly lost (they are no-ops on this graph, and they are what the
`-e` row above means by "carried verbatim"). What the shape rule does NOT drop, measured:
`/mower_map_service/map` (the static map itself), `*/published_footprint`, `*/footprint`,
`/FTCPlanner/costmap_marker`, `…/transition_event`.

Wanting a costmap-carrying bag is not a reason to edit this regex: `OM_ENABLE_RECORDING_ALL`
just below already writes an unfiltered `-a` twin under `all_<prefix>`, which is the gated way
to ask for one (the deployment and the bench profile keep it False; the bag it writes is this
same recorder's, so the artifact format does not change either).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env

# The guard has two parts. The era part is the XML's own alternation, verbatim. The shape part
# is this graph's heavy map streams, named by FORM because the names — not the mechanism — are
# what drifted (every measured number, and the list of what the shape rule keeps, is in the
# docstring above and in team/epic/epic-1-ros2/acceptance/T106/).
#
# `MAP_STREAM` matches a topic whose LAST path segment is a nav2 costmap republish spelling:
# an optional layer word, then `costmap` or `layer`, then optionally `_raw` and/or `_updates`,
# under any host prefix. Four spellings per grid per host, and a new layer or a new host is
# covered the day it appears instead of the day somebody remembers to add its name.
# Measured over-full on one non-topic name (`/global_costmap` itself, a node namespace, never a
# topic); measured to keep `/mower_map_service/map`, `…/footprint`, `…/published_footprint`,
# `/FTCPlanner/costmap_marker` and `…/transition_event`.
_MAP_WORDS = r"(?:\w*_)?(?:costmap|layer)(?:_raw)?(?:_updates)?$"
MAP_STREAM = r"|/(?:[^/]+/)*%s" % _MAP_WORDS
ERA_STREAM = (r"/heatmap/|/rosout_agg$|/move_base_flex/global_costmap/costmap_updates$"
              r"|/move_base_flex/GlobalPlanner/potential$")
EXCLUDE = r"^(?!%s%s).*" % (ERA_STREAM, MAP_STREAM)


def generate_launch_description():
    prefix = LaunchConfiguration("prefix")
    out = om_env.required("RECORDINGS_PATH")
    ld = LaunchDescription([DeclareLaunchArgument("prefix", default_value="record")])

    if om_env.flag("OM_ENABLE_RECORDING"):
        ld.add_action(ExecuteProcess(
            cmd=["ros2", "bag", "record", "--regex", EXCLUDE,
                 "--max-bag-duration", "3600",
                 "-o", [out, "/", prefix]],
            name="rosbag_record_diag", output="screen"))
    if om_env.flag("OM_ENABLE_RECORDING_ALL"):
        ld.add_action(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-a",
                 "--max-bag-duration", "3600",
                 "-o", [out, "/all_", prefix]],
            name="rosbag_record_diag_alle", output="screen"))
    return ld
