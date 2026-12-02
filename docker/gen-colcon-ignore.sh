#!/usr/bin/env bash
# Generate the colcon ignore-marker set for this branch.
#
# WHY A GENERATOR AND NOT A LIST
# The owner's ruling (2026-12-02) keeps the ROS 1 sources on the branch as a porting reference but
# excludes them from the build. colcon has no blacklist equivalent that survives a checkout: a
# COLCON_IGNORE file sits in the package directory, is versioned, and is visible to anyone browsing
# the tree. That means the set of markers is a property of the tree, so it must be DERIVED from the
# tree. A hand-typed list goes stale the moment a package is ported, and a stale exclusion list fails
# in the worst direction: colcon picks up a catkin manifest and dies with an error that reads like a
# package bug.
#
# The rule, stated where the number is:
#   examine  = every package.xml in the tree (any depth, any directory)
#   exclude  = a manifest whose build system is catkin: either <build_type>catkin</build_type>, or no
#              <build_type> at all with <buildtool_depend>catkin</buildtool_depend> (the common ROS 1
#              spelling - most of this tree is written that way, so keying only on <build_type> would
#              miss 29 of 29 packages at the base)
#   keep     = anything else (ament_cmake, ament_python, ...)
# A manifest with NO build system at all is reported, not silently excluded: that is a tree we did not
# expect, and the honest response is to stop and look.
#
# Usage:  docker/gen-colcon-ignore.sh [--apply|--print-kept]
#         no flag      -> report only (what was examined, what would be marked)
#         --apply      -> write the markers
#         --print-kept -> quiet: one kept package directory per line, for the Dockerfile's rosdep
#                         step. The dependency set and the build set come from the same rule, so
#                         they cannot drift apart.
set -euo pipefail
cd "$(dirname "$0")/.."
APPLY=0; PRINT_KEPT=0
case "${1:-}" in
  --apply)       APPLY=1 ;;
  --print-kept)  PRINT_KEPT=1 ;;
  "")            ;;
  *) echo "unknown flag: $1" >&2; exit 2 ;;
esac

examined=0; excluded=0; kept=0; unknown=0
: > /tmp/colcon_ignore_excluded.txt
: > /tmp/colcon_ignore_kept.txt
: > /tmp/colcon_ignore_unknown.txt

# -print0 loop: package paths with spaces would otherwise split.
while IFS= read -r -d '' manifest; do
  examined=$((examined+1))
  dir=$(dirname "$manifest")
  bt=$(sed -n 's:.*<build_type>[[:space:]]*\([^<]*\)[[:space:]]*</build_type>.*:\1:p' "$manifest" | head -1 | tr -d '[:space:]')
  if   [ -n "$bt" ] && [ "$bt" = "catkin" ];      then cls=catkin-build_type
    elif [ -z "$bt" ] && grep -qE '<buildtool_depend>[[:space:]]*catkin[[:space:]]*</buildtool_depend>' "$manifest"; then cls=catkin-buildtool
    elif [ -n "$bt" ];                            then cls="ament:$bt"
    elif grep -qE '<buildtool_depend>[[:space:]]*ament_cmake[[:space:]]*</buildtool_depend>' "$manifest"; then cls=ament-buildtool
    else cls=UNKNOWN; fi
  case "$cls" in
    catkin*) excluded=$((excluded+1)); printf '%-58s %s\n' "${dir#./}" "$cls" >> /tmp/colcon_ignore_excluded.txt
             [ "$APPLY" = 1 ] && : > "$dir/COLCON_IGNORE" ;;
    ament*)  kept=$((kept+1));         printf '%-58s %s\n' "${dir#./}" "$cls" >> /tmp/colcon_ignore_kept.txt
             # A previously-excluded package that has since been ported must not keep its marker:
             # that is the stale-list failure this generator exists to prevent.
             [ "$APPLY" = 1 ] && [ -f "$dir/COLCON_IGNORE" ] && rm -f "$dir/COLCON_IGNORE" ;;
    *)       unknown=$((unknown+1));   printf '%-58s %s\n' "${dir#./}" "$cls" >> /tmp/colcon_ignore_unknown.txt ;;
  esac
done < <(find . -name package.xml -not -path './build/*' -not -path './install/*' -not -path './log/*' -print0)

if [ "$PRINT_KEPT" = 1 ]; then
  awk '{print $1}' /tmp/colcon_ignore_kept.txt
  exit 0
fi

echo "== examined: $examined package.xml files under $(pwd) (find, all depths; build/install/log skipped) =="
echo "== excluded (catkin -> COLCON_IGNORE): $excluded"
echo "== kept (ament -> built by colcon):    $kept"
echo "== UNKNOWN build system, NOT marked:   $unknown"
if [ "$unknown" -gt 0 ]; then
  echo "-- these need a human look before the marker set can be trusted:"
  sed 's/^/   /' /tmp/colcon_ignore_unknown.txt
fi
echo
echo "-- kept (the packages colcon will actually see):"
sed 's/^/   /' /tmp/colcon_ignore_kept.txt
echo
echo "-- excluded (present in the tree, not built):"
sed 's/^/   /' /tmp/colcon_ignore_excluded.txt
echo
[ "$APPLY" = 1 ] && echo "APPLIED: $excluded COLCON_IGNORE files written, stale markers removed from $kept ported packages" \
                 || echo "dry run - pass --apply to write the markers"
exit 0