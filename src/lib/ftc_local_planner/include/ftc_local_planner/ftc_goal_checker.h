#ifndef FTC_LOCAL_PLANNER__FTC_GOAL_CHECKER_H_
#define FTC_LOCAL_PLANNER__FTC_GOAL_CHECKER_H_

// nav2_core::GoalChecker for FTC. Its own component: its own class, its own plugin XML entry, its own
// parameters, its own test.
//
// WHAT IT DECIDES. FTC's completion predicate is `state == FINISHED && !is_crashed` — verbatim the ROS 1
// FTCPlanner::isGoalReached, which ignores its tolerance arguments (plan §11.1: the 5°/0.2 m numbers
// already travel over the wire and are discarded). The stock nav2 SimpleGoalChecker compares poses, so it
// cannot express that predicate: it reports "reached" as soon as the robot sits on the goal pose, even
// mid-rotation or after a latched crash. FollowPath's per-goal `goal_checker_id` is how mowing and docking
// select different checkers (plan §11.1).
//
// HOW IT SEES THE CONTROLLER. Through CompletionRegistry (completion_state.h) — a process-local state the
// controller advertises under its plugin name, resolved by the `controller_name` parameter. Fail-closed:
// an unresolvable controller means "not reached", never "reached".

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "ftc_local_planner/completion_state.h"

namespace ftc_local_planner
{

class FTCGoalChecker : public nav2_core::GoalChecker
{
public:
    FTCGoalChecker() = default;
    ~FTCGoalChecker() override = default;

    void initialize(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
        const std::string & plugin_name,
        const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

    void reset() override;

    bool isGoalReached(
        const geometry_msgs::msg::Pose & query_pose,
        const geometry_msgs::msg::Pose & goal_pose,
        const geometry_msgs::msg::Twist & velocity) override;

    /// FTC completion is not a geometric tolerance, so there are no tolerances to report.
    /// Returns false and fills the tolerances with "not measured" (nav2's convention).
    bool getTolerances(
        geometry_msgs::msg::Pose & pose_tolerance,
        geometry_msgs::msg::Twist & vel_tolerance) override;

private:
    rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
    std::string plugin_name_;
    std::string controller_name_;
    std::shared_ptr<CompletionState> state_;
    bool warned_missing_{false};
};

}  // namespace ftc_local_planner

#endif  // FTC_LOCAL_PLANNER__FTC_GOAL_CHECKER_H_
