// The FTC goal checker's truth table.
//
// Why a unit test and not only the integration run: the predicate under test is
// `state == FINISHED && !crashed`, and the case that matters most — the robot sitting exactly on the
// goal pose while the controller is still rotating, or with a crash latched — is a timing accident to
// arrange in a live control loop and is deterministic here. The live contrast against nav2's stock
// SimpleGoalChecker is run separately (see the task's acceptance evidence), because nav2 ships that
// checker inside the controller_server executable and not in a linkable library.

#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "ftc_local_planner/completion_state.h"
#include "ftc_local_planner/ftc_goal_checker.h"

namespace
{

geometry_msgs::msg::Pose make_pose(double x, double y, double yaw_w)
{
    geometry_msgs::msg::Pose p;
    p.position.x = x;
    p.position.y = y;
    p.position.z = 0.0;
    p.orientation.w = yaw_w;
    return p;
}

class FTCGoalCheckerTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("ftc_goal_checker_test");
        // The checker resolves the controller by name, so the controller has to be registered first —
        // the same order controller_server produces (it configures plugins in on_configure).
        state_ = ftc_local_planner::CompletionRegistry::acquire("FTCPlanner");
        node_->declare_parameter("mowing_checker.controller_name", rclcpp::ParameterValue(std::string("FTCPlanner")));
        checker_.initialize(node_, "mowing_checker", nullptr);
    }

    void TearDown() override
    {
        ftc_local_planner::CompletionRegistry::release("FTCPlanner");
        node_.reset();
    }

    bool reached()
    {
        // query == goal: a pose-difference checker has nothing to distinguish these cases.
        const auto goal = make_pose(3.0, 2.0, 1.0);
        const geometry_msgs::msg::Twist zero;
        return checker_.isGoalReached(goal, goal, zero);
    }

    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    ftc_local_planner::FTCGoalChecker checker_;
    std::shared_ptr<ftc_local_planner::CompletionState> state_;
};

TEST_F(FTCGoalCheckerTest, FinishedAndNotCrashedIsReached)
{
    state_->state = ftc_local_planner::FINISHED;
    state_->crashed = false;
    EXPECT_TRUE(reached());
}

TEST_F(FTCGoalCheckerTest, FinishedWithLatchedCrashIsNotReached)
{
    // The deviation stop and the collision stop both latch this. A pose checker at the goal pose would
    // have called this a success.
    state_->state = ftc_local_planner::FINISHED;
    state_->crashed = true;
    EXPECT_FALSE(reached());
}

TEST_F(FTCGoalCheckerTest, MidRotationAtTheGoalPoseIsNotReached)
{
    state_->state = ftc_local_planner::POST_ROTATE;
    state_->crashed = false;
    EXPECT_FALSE(reached());
}

TEST_F(FTCGoalCheckerTest, FollowingAtTheGoalPoseIsNotReached)
{
    state_->state = ftc_local_planner::FOLLOWING;
    state_->crashed = false;
    EXPECT_FALSE(reached());
}

TEST_F(FTCGoalCheckerTest, UnresolvableControllerFailsClosed)
{
    node_->declare_parameter("orphan_checker.controller_name", rclcpp::ParameterValue(std::string("NoSuchController")));
    ftc_local_planner::FTCGoalChecker orphan;
    orphan.initialize(node_, "orphan_checker", nullptr);
    const auto goal = make_pose(0.0, 0.0, 1.0);
    const geometry_msgs::msg::Twist zero;
    EXPECT_FALSE(orphan.isGoalReached(goal, goal, zero));
}

TEST_F(FTCGoalCheckerTest, ReportsNoGeometricTolerances)
{
    geometry_msgs::msg::Pose pose_tol;
    geometry_msgs::msg::Twist vel_tol;
    EXPECT_FALSE(checker_.getTolerances(pose_tol, vel_tol));
    EXPECT_DOUBLE_EQ(pose_tol.position.x, std::numeric_limits<double>::lowest());
    EXPECT_DOUBLE_EQ(vel_tol.angular.z, std::numeric_limits<double>::lowest());
}

}  // namespace

int main(int argc, char ** argv)
{
    testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
