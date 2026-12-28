// stamp_match — the D-3/D-4 adapter's pairing rule, as pure logic (epic-3 M3a, board
// task-164; PLAN-v2 §2.6 sample-timing contract, "the stamp pairing rule … reused by the
// M3 adapter"). Kept gz-free and rclcpp-free so the gtest (every environment, seam
// convention) covers the exact rule the adapter runs.
//
// The rule (D-4 verbatim): "stamp = ROS stamp of the latest pose_mirror-applied pose at
// or before the gz capture instant" — the adapter's two time bases are the applied-pose
// PAIR /pose_mirror/applied_pose (ROS wall stamp) + /pose_mirror/applied_pose_gz (the
// SAME applied sample, stamped with the gz SIM clock — pose_mirror publishes both per
// apply, in this order), paired by ARRIVAL ORDER (same event, same tick; worst-case skew
// is one ~33 ms sample, inside the staleness gate below).
#ifndef MOWER_GAZEBO__STAMP_MATCH_HPP_
#define MOWER_GAZEBO__STAMP_MATCH_HPP_

#include <cstdint>
#include <deque>

namespace mower_gazebo
{

/// One applied-pose sample seen by the adapter: the two clock readings of the SAME
/// pose_mirror apply (nanoseconds since epoch on each clock).
struct AppliedPair
{
  std::int64_t ros_ns{0};
  std::int64_t gz_ns{0};
};

/// Append-based pairing of the two applied-pose streams. `ros_side`/`gz_side` hold the
/// unpaired heads of each stream; fully paired samples move into `hist` (capped FIFO).
inline void pair_apply_stream(std::deque<std::int64_t> & ros_side,
  std::deque<std::int64_t> & gz_side, std::deque<AppliedPair> & hist, std::size_t cap)
{
  while (!ros_side.empty() && !gz_side.empty()) {
    hist.push_back(AppliedPair{ros_side.front(), gz_side.front()});
    ros_side.pop_front();
    gz_side.pop_front();
  }
  while (hist.size() > cap) {
    hist.pop_front();
  }
}

/// D-4 rule: ROS stamp of the LATEST applied pair whose gz-clock stamp is at or before
/// the capture instant. Returns false when the capture PRECEDES the whole retained
/// history (unmatched — the adapter drops the frame; never guesses forward).
inline bool stamp_at_or_before(const std::deque<AppliedPair> & hist,
  std::int64_t capture_ns, std::int64_t & ros_ns_out)
{
  for (auto it = hist.rbegin(); it != hist.rend(); ++it) {
    if (it->gz_ns <= capture_ns) {
      ros_ns_out = it->ros_ns;
      return true;
    }
  }
  return false;
}

/// Staleness gate: the capture instant is older than the newest applied sample by more
/// than `stale_tol_ns` => the sensor is lagging the mirror; drop (and count) rather than
/// stamping fresh data with an ancient pose.
inline bool is_stale(const std::deque<AppliedPair> & hist, std::int64_t capture_ns,
  std::int64_t stale_tol_ns)
{
  if (hist.empty()) {
    return false;  // nothing to compare against — the at-or-before rule owns the drop
  }
  const std::int64_t latest = hist.back().gz_ns;
  return (latest - capture_ns) > stale_tol_ns;
}

/// Clock reversal (sim restart): the newest gz stamp moved BACKWARD. The adapter clears
/// its pairing history on this edge — stale-clock pairs must never stamp new frames.
inline bool reversal_detected(std::int64_t prev_latest_gz_ns, std::int64_t latest_gz_ns)
{
  return prev_latest_gz_ns != 0 && latest_gz_ns < prev_latest_gz_ns;
}

}  // namespace mower_gazebo

#endif  // MOWER_GAZEBO__STAMP_MATCH_HPP_
