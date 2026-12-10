"""`launch/include/_record.launch` in ROS 2 Python launch.

`rosbag record` is `ros2 bag record` in ROS 2. The topic-exclusion regex is carried verbatim
because it is the thing that keeps the heavy heatmap point clouds out of the bag; the flag
spelling is the mechanism change. `RECORDINGS_PATH` stays a hard-required environment name.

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
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env

EXCLUDE = r"^(?!/heatmap/|/rosout_agg$|/move_base_flex/global_costmap/costmap_updates$|/move_base_flex/GlobalPlanner/potential$).*"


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
