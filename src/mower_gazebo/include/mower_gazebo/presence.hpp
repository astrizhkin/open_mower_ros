// presence — the F-6 watchdog's decision logic (epic-3 M3a, board task-164 carry of
// acceptance/R160/REVIEW.md F-6: "presence watchdog should key on ENTITY-ABSENT-FROM-
// POSE-STREAM while the stream is live ... the dead member entity_seen_in_stream_ ...
// a SERVER-SIDE REFUSED CREATE keeps the node optimistic (mitigated: set_pose to a
// nonexistent entity returns a false reply — the climbing setpose_fail IS the detector
// today ... F-6 records the cleaner detector for M3)").
//
// WHAT the M2 watchdog keys on is stream SILENCE: no pose/info batches for 2 s can mean
// "server down" OR "we were deleted" and the node cannot tell. This header is the piece
// that can: per pose/info BATCH, the entity is either present or absent IN A LIVE STREAM;
// a run of absent batches past the threshold is an entity-absence event — which is exactly
// what a refused create (bad model definition) and a mid-run delete look like from outside.
//
// Pure logic, no rclcpp / no gz-transport — chain-compiled and gtest-covered in every
// environment (the seam convention this package earned in M2, R160 §"seam-convention gtest
// EARNED KEEP").
#ifndef MOWER_GAZEBO__PRESENCE_HPP_
#define MOWER_GAZEBO__PRESENCE_HPP_

#include <cstdint>

namespace mower_gazebo
{

/// Absence tracking over pose/info batches.
struct AbsenceTracker
{
  /// Consecutive live-but-absent batches that declare the entity missing (the stream
  /// publishes OTHER entities — so this is absence-in-a-live-stream, not silence).
  std::uint64_t threshold{30};

  // ---- counters, all exposed in the node's ~/status (no silent state) ----
  std::uint64_t absent_streak{0};    ///< live batches in a row without the entity
  std::uint64_t absent_events{0};    ///< times a streak crossed the threshold
  std::uint64_t create_refusals{0};  ///< create replies with success=false (R160 F-6: surface, don't climb in silence)

  /// Feed one pose/info BATCH result: `stream_live` = batches are arriving (the M2
  /// stream_dead gate is separate and stays); `entity_seen` = this batch contained the
  /// entity. A dead stream feeds stream_live=false: that is NOT an absence signal (the
  /// server-restart path owns it) — streak neither grows nor resets.
  /// Returns true exactly once per crossing event (the caller's "recreate + WARN" edge).
  bool on_batch(bool stream_live, bool entity_seen)
  {
    if (!stream_live) {
      return false;
    }
    if (entity_seen) {
      absent_streak = 0;
      return false;
    }
    ++absent_streak;
    if (absent_streak == threshold) {
      ++absent_events;
      return true;  // edge: entity absent from a LIVE stream — recreate it, say so
    }
    return false;
  }

  /// Note a create REFUSAL (create reply Boolean false or a send failure). The refusal is
  /// reported through status and pairs with the absence edge: F-6's point is that the
  /// watchdog, not a bare climbing counter, carries the signal.
  void note_create_refusal()
  {
    ++create_refusals;
  }
};

}  // namespace mower_gazebo

#endif  // MOWER_GAZEBO__PRESENCE_HPP_
