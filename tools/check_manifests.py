"""Pre-build gate: parse every package.xml in the tree.

Run it before `colcon build`, not after. A malformed manifest is only discovered by
ament_package_xml, which runs after every dependency has already been compiled — on this
host that is 36 minutes of emulated build to find one illegal `--` inside a comment.

This exists because mower_simulation failed a 36-minute colcon run on an XML comment
containing a double hyphen -- `--packages-select` inside <!-- --> is not legal XML, and
colcon only finds out when ament_package_xml runs, which is after every dependency has
already been compiled.

Since 2026-12-23 (board task-153) the walk descends into gitlink paths: the pin this branch
records carries a package.xml at the gitlink root and colcon consumes it in this build, so the
parse gate covers it like any other. See tools/gitlinks.py for the set rule, why it reads the
index, and the dated flip.
"""
import os
import sys
import xml.dom.minidom

import gitlinks

root = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
gitlink_paths, gitlink_source = gitlinks.gitlinks(root)
bad = 0
examined = 0
for dirpath, dirnames, filenames in os.walk(root):
    dirnames[:] = [d for d in dirnames if d not in (".git", "build", "install", "log")]
    # No gitlink pruning here since task-153 (2026-12-23) — see the module docstring.
    if "package.xml" not in filenames:
        continue
    p = os.path.join(dirpath, "package.xml")
    examined += 1
    try:
        xml.dom.minidom.parse(p)
    except Exception as exc:
        bad += 1
        print("MANIFEST INVALID  %s\n    %s" % (p, exc))
print("manifests examined: %d, invalid: %d" % (examined, bad))
print(gitlinks.line(gitlink_paths, gitlink_source, role="descended"))
if examined == 0:
    # Third time this week a tool passed having looked at nothing. A check that examined
    # zero files has not checked anything, and it must not be able to report success.
    print("CHECK ERROR: no package.xml found under %s — refusing to report a result" % root)
    sys.exit(2)
sys.exit(1 if bad else 0)
