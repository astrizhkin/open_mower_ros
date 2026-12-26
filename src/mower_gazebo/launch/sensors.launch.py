"""`mower_gazebo`'s sensors entry — M1 PLACEHOLDER (board task-158, PLAN-v2 §1 M1).

WHAT THIS FILE IS IN M1: the include target the product graph's `gazebo` posture resolves —
and it starts NOTHING yet. The M1 exit tests that involve it (`m1-gazebo-on-refuses-hardware`,
the U-5 spawn leg, the U-6 clock leg) run against the placeholder's *argument surface* and the
package's assets, not against running nodes: the gz server start + spawn + the D-3 bridge
table fill in M2, and the sensor blocks themselves in M3. A placeholder that started a trivial
node would put an unpinned row into the graph instruments for no measured purpose (rule 19's
"no test scaffolding in the product tree" reads the same way).

The argument names below are the surface PLAN §1 pins for this entry ("args: world path, GUI
toggle, RViz toggle, active sensor IDs"), declared now so the M1 include is honest about what
the enabled branch will hand it. They are DECLARATIONS ONLY in M1: no consumer reads them yet,
and the declarations deliberately stop short of any node wiring.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    ld = LaunchDescription()

    # world path — M2 starts the server against it (M1 starter asset: worlds/obstacles.sdf;
    # the geojson-built world is M6, D-7/O-2).
    ld.add_action(DeclareLaunchArgument(
        "world", default_value="",
        description="Path to the gz world file; empty = package default worlds/obstacles.sdf (M2 semantics)."))

    # GUI toggle — `gz sim --headless-rendering` stays the doctrine (docker/AGENTS.md §Headless
    # QA); this only lifts it for the operator (owner O-1 answer: "I want gazebo GUI for the
    # operator to see" — rviz-side; the sim GUI remains a deliberate non-default).
    ld.add_action(DeclareLaunchArgument(
        "gui", default_value="false",
        description="Start the gz GUI (false = headless-rendering, the QA posture)."))

    # RViz toggle — the operator view (D-10/O-5: rviz side of the gazebo-ON posture).
    ld.add_action(DeclareLaunchArgument(
        "rviz", default_value="false",
        description="Start rviz2 with the mower display (M4 wires the display; M1: declaration only)."))

    # active sensor ids — which of the five mounts exist (plan §1: active-sensor gate rides
    # the OM_USS_ACTIVE_SENSOR_IDS id set; the ids are mount indices, not wire names).
    ld.add_action(DeclareLaunchArgument(
        "sensors", default_value="0,1,2,3,4",
        description="Mount indices of the five ToF positions this graph publishes (M3 consumes)."))

    # zone grid — the VL53L9CX-class full-resolution default, 54x42 zones = 2,268
    # (ST datasheet DS14879 rev 9, verified 2026-12-26 — PLAN-v2 §6 O-1 amendment: range
    # <5 cm–9 m, FoV 55x42 deg, up to 100 Hz with a 30 Hz full-res profile). The binning
    # ladder (24x20 / 18x14 / 12x10 / 8x6 / 4x4) becomes a preset in M3; the sim publishes at
    # 10 Hz per plan §4, under the HW full-res profile. Declared now so the zone default is
    # pinned at the argument surface from M1 on.
    ld.add_action(DeclareLaunchArgument(
        "zone", default_value="54x42",
        description="ToF zone grid (WxH); 54x42 = the VL53L9CX full-res cap (DS14879 rev 9); M3 presets the binning ladder."))

    # M1: nothing is started. M2 adds, in order: the gz server (headless render), the
    # robot spawn from the published robot_description (U-5 form: transient topic), the
    # D-3 bridge table (per-sensor + /clock posture per the U-6 record — see
    # acceptance/T158 §7), and the odom→base_footprint TF child (D-9).
    return ld
