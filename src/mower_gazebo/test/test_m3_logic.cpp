// test_m3_logic — the M3a seam tests (board task-164 carries): the F-6 presence tracker
// (R160 F-6: "unit-testable pieces") and the D-3/D-4 stamp-pairing rule (plan §2.6).
// Headers only, no gz, no rclcpp — compiled and run by the chain in EVERY environment
// (the M2 seam convention: the contract stays covered even where the gz-coupled
// executables cannot link).
#include <cstdint>

#include "mower_gazebo/presence.hpp"
#include "mower_gazebo/stamp_match.hpp"

#include <gtest/gtest.h>

using mower_gazebo::AbsenceTracker;
using mower_gazebo::AppliedPair;
using mower_gazebo::is_stale;
using mower_gazebo::pair_apply_stream;
using mower_gazebo::reversal_detected;
using mower_gazebo::stamp_at_or_before;

// ---- F-6 presence ---------------------------------------------------------------

TEST(Presence, LiveStreamAbsenceCrossesOnce)
{
  AbsenceTracker t;
  t.threshold = 3;
  EXPECT_FALSE(t.on_batch(true, false));   // 1
  EXPECT_FALSE(t.on_batch(true, false));   // 2
  EXPECT_TRUE(t.on_batch(true, false));    // 3 — the edge
  EXPECT_FALSE(t.on_batch(true, false));   // 4 — streak continues, NO second event
  EXPECT_EQ(t.absent_streak, 4u);          // streak measures DURATION, not just the edge
  EXPECT_EQ(t.absent_events, 1u);
}

TEST(Presence, SeenResetsStreak)
{
  AbsenceTracker t;
  t.threshold = 2;
  t.on_batch(true, false);
  t.on_batch(true, true);                  // back
  EXPECT_EQ(t.absent_streak, 0u);
  EXPECT_FALSE(t.on_batch(true, false));   // restarts from 1
  EXPECT_TRUE(t.on_batch(true, false));    // crosses 2
  EXPECT_EQ(t.absent_events, 1u);
}

TEST(Presence, DeadStreamIsNotAbsence)
{
  AbsenceTracker t;
  t.threshold = 2;
  EXPECT_FALSE(t.on_batch(false, false));  // silence: neither grows nor resets
  EXPECT_FALSE(t.on_batch(false, false));
  EXPECT_EQ(t.absent_streak, 0u);
  EXPECT_EQ(t.absent_events, 0u);
}

TEST(Presence, CreateRefusalsCounted)
{
  AbsenceTracker t;
  t.note_create_refusal();
  t.note_create_refusal();
  EXPECT_EQ(t.create_refusals, 2u);
}

// ---- D-4 stamp pairing (plan §2.6) ----------------------------------------------

static std::deque<AppliedPair> hist()
{
  return {AppliedPair{100, 100}, AppliedPair{200, 200}, AppliedPair{300, 300}};
}

TEST(StampMatch, LatestAtOrBefore)
{
  const auto h = hist();
  std::int64_t out = 0;
  EXPECT_TRUE(stamp_at_or_before(h, 250, out));  EXPECT_EQ(out, 200);
  EXPECT_TRUE(stamp_at_or_before(h, 200, out));  EXPECT_EQ(out, 200);   // "at" counts
  EXPECT_FALSE(stamp_at_or_before(h, 99, out));  // precedes everything: NO guess
}

TEST(StampMatch, StaleGate)
{
  const auto h = hist();
  EXPECT_TRUE(is_stale(h, 100, 100));    // newest 300 is 200 ns ahead > tol
  EXPECT_FALSE(is_stale(h, 250, 100));
  EXPECT_FALSE(is_stale({}, 250, 100));  // no history: the at-or-before rule owns it
}

TEST(StampMatch, ReversalEdge)
{
  EXPECT_TRUE(reversal_detected(300, 299));
  EXPECT_FALSE(reversal_detected(0, 1));   // first sample is not a reversal
  EXPECT_FALSE(reversal_detected(300, 300));
}

TEST(StampMatch, PairingPairsInOrderAndTrims)
{
  std::deque<std::int64_t> ros{10, 20, 30}, gz{11, 21};
  std::deque<AppliedPair> h;
  pair_apply_stream(ros, gz, h, 2);
  ASSERT_EQ(h.size(), 2u);                 // third sample stays unpaired
  EXPECT_EQ(h[0].ros_ns, 10);  EXPECT_EQ(h[0].gz_ns, 11);
  EXPECT_EQ(h[1].ros_ns, 20);  EXPECT_EQ(h[1].gz_ns, 21);
  EXPECT_EQ(ros.size(), 1u);               // 30 still waiting
  ros.push_back(40); gz.push_back(31);
  pair_apply_stream(ros, gz, h, 2);
  ASSERT_EQ(h.size(), 2u);                 // cap trimmed the oldest
  EXPECT_EQ(h[0].ros_ns, 20);
}

TEST(StampMatch, CrossedClocksStillMatchByOrder)
{
  // Two clocks, one event: ros stamps run ~7 ns ahead of gz at the pin — the pairing is
  // by ORDER, so at-or-before uses the gz column and answers with the ros column.
  std::deque<AppliedPair> h{AppliedPair{1007, 1000}, AppliedPair{2007, 2000}};
  std::int64_t out = 0;
  EXPECT_TRUE(stamp_at_or_before(h, 2003, out));
  // The discriminator: BY-ROS-VALUE comparison would answer 1007 (ros 2007 > 2003);
  // BY-ORDER on the gz column answers the pair with gz 2000 -> ros 2007. First run of
  // this test failed with exactly that confusion in MY expectation (raw/40: got 2007,
  // expected 1007) — 2007 is the correct by-order answer the design chose.
  EXPECT_EQ(out, 2007);
}
