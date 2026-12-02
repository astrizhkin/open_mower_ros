// FTC goal checker — see include/ftc_local_planner/ftc_goal_checker.h for why this component exists.

#include <ftc_local_planner/ftc_goal_checker.h>

#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(ftc_local_planner::FTCGoalChecker, nav2_core::GoalChecker)

namespace ftc_local_planner
{

void FTCGoalChecker::initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    (void)costmap_ros;
    parent_ = parent;
    plugin_name_ = plugin_name;

    auto node = parent_.lock();
    if (!node) {
        RCLCPP_ERROR(rclcpp::get_logger("FTCGoalChecker"), "parent node expired during initialize");
        return;
    }

    const std::string p = plugin_name_ + ".";
    if (!node->has_parameter(p + "controller_name")) {
        node->declare_parameter(p + "controller_name", rclcpp::ParameterValue(std::string()));
    }
    node->get_parameter(p + "controller_name", controller_name_);

    if (!controller_name_.empty()) {
        state_ = CompletionRegistry::find(controller_name_);
    } else {
        // Unconfigured: only safe when exactly one FTC controller is live in this process.
        auto names = CompletionRegistry::names();
        if (names.size() == 1) {
            controller_name_ = names.front();
            state_ = CompletionRegistry::find(controller_name_);
            RCLCPP_WARN(node->get_logger(),
                "FTCGoalChecker: '%scontroller_name' is unset; using the only live FTC controller '%s'.",
                p.c_str(), controller_name_.c_str());
        }
    }

    RCLCPP_INFO(node->get_logger(),
        "FTCGoalChecker: watching FTC controller '%s' (resolved: %s). Completion is "
        "state==FINISHED && !crashed, not a pose tolerance.",
        controller_name_.c_str(), state_ ? "yes" : "NOT YET — fails closed until the controller configures");
}

void FTCGoalChecker::reset()
{
    // The checker holds no per-goal state; the controller resets its own state machine in setPlan.
    // Re-resolve in case the controller was re-configured between goals.
    if (!state_ && !controller_name_.empty()) {
        state_ = CompletionRegistry::find(controller_name_);
    }
}

bool FTCGoalChecker::isGoalReached(
    const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity)
{
    (void)query_pose;
    (void)goal_pose;
    (void)velocity;

    if (!state_) {
        state_ = CompletionRegistry::find(controller_name_);
    }
    if (!state_) {
        if (!warned_missing_) {
            warned_missing_ = true;
            RCLCPP_ERROR(rclcpp::get_logger("FTCGoalChecker"),
                "FTCGoalChecker cannot see FTC controller '%s' in this process — reporting NOT reached. "
                "A checker that guessed 'reached' would end a mowing pass early.",
                controller_name_.c_str());
        }
        return false;
    }

    // Verbatim the ROS 1 FTCPlanner::isGoalReached, whose tolerance arguments were already ignored.
    return state_->state == FINISHED && !state_->crashed;
}

bool FTCGoalChecker::getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance)
{
    // Nothing geometric is measured, so nothing can be reported as a tolerance. nav2's convention for
    // "not measured" is the lowest double. Returning false says "these tolerances are not valid to use",
    // which is the honest answer: FTC completion is a state-machine predicate, not a tolerance.
    const double lowest = std::numeric_limits<double>::lowest();
    pose_tolerance.position.x = lowest;
    pose_tolerance.position.y = lowest;
    pose_tolerance.position.z = lowest;
    pose_tolerance.orientation.w = lowest;
    vel_tolerance.linear.x = lowest;
    vel_tolerance.linear.y = lowest;
    vel_tolerance.linear.z = lowest;
    vel_tolerance.angular.x = lowest;
    vel_tolerance.angular.y = lowest;
    vel_tolerance.angular.z = lowest;
    return false;
}

}  // namespace ftc_local_planner
