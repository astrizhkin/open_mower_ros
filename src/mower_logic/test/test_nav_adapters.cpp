// task-87 — pins the controller -> goal_checker pairing the nav adapters derive at goal
// construction (nav_adapters.h, goalCheckerIdForController). WHY A UNIT TEST EXISTS FOR IT:
// the pairing is an agreement with the controller host's config
// (src/open_mower/params/nav2_controller_server.yaml: mower_goal_checker binds to FTCPlanner,
// docking_goal_checker to DockingFTCPlanner) and the FTC completion predicate reads the state
// of the controller its instance names. If a future edit swaps a name, mowing goals would be
// judged by the docking predicate (or vice versa) with NO host error — this test is the
// tripwire. The end-to-end proof is the mowing-bench seam run, recorded under
// team/epic/epic-1-ros2/acceptance/T87/.

#include <gtest/gtest.h>

#include <mower_logic/nav_adapters.h>

TEST(GoalCheckerMapping, FtcPlannerRunsUnderMowerGoalChecker) {
  EXPECT_EQ(mower_logic::goalCheckerIdForController("FTCPlanner"), "mower_goal_checker");
}

TEST(GoalCheckerMapping, DockingFtcPlannerRunsUnderDockingGoalChecker) {
  EXPECT_EQ(mower_logic::goalCheckerIdForController("DockingFTCPlanner"), "docking_goal_checker");
}

TEST(GoalCheckerMapping, UnknownOrEmptyControllerLeavesTheIdEmptyForTheLoudHostAbort) {
  EXPECT_EQ(mower_logic::goalCheckerIdForController("GridBased"), "");
  EXPECT_EQ(mower_logic::goalCheckerIdForController(""), "");
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
