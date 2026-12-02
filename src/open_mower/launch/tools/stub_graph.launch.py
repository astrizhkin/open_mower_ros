"""TEST INSTRUMENT — brings up a graph of stub nodes named per EXPECTED_NODES.txt.

Not the product. The product nodes are catkin packages that this branch does not build, so
this is the only way to exercise the readiness gate today. Every node it starts prints
`stub` in its name argument, and the gate must be run with --stubs so the verdict says so.

    ros2 launch src/open_mower/launch/tools/stub_graph.launch.py
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))


def generate_launch_description():
    manifest = os.path.join(HERE, "EXPECTED_NODES.txt")
    ld = LaunchDescription([DeclareLaunchArgument("manifest", default_value=manifest)])
    with open(manifest, encoding="utf-8") as handle:
        for line in handle:
            if line.startswith("#") or not line.strip():
                continue
            parts = line.rstrip("\n").split("\t")
            if len(parts) < 5:
                continue
            name, _pkg, _exe, _src, topic = parts[:5]
            # ExecuteProcess, not Node: `open_mower` is not an ament package yet, so there
            # is no package share directory to resolve an executable from. The script path
            # is the honest form while the package is still catkin.
            ld.add_action(ExecuteProcess(
                cmd=["python3", os.path.join(HERE, "stub_node.py"), "--name", name] +
                        (["--publish", topic] if topic else ["--subscribe", "/stub/idle"]),
                name="stub_" + name.lstrip("/"), output="log",
            ))
    return ld
