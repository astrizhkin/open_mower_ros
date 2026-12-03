
#include <ftc_local_planner/ftc_planner.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "std_msgs/msg/string.hpp"

#include "nav2_core/controller_exceptions.hpp"

#include "pluginlib/class_list_macros.hpp"

#include "ftc_local_planner/completion_state.h"

PLUGINLIB_EXPORT_CLASS(ftc_local_planner::FTCPlanner, nav2_core::Controller)

namespace ftc_local_planner
{

namespace
{

/// ROS 1 returned an outcome code (RET_SUCCESS / RET_COLLISION / RET_BLOCKED) to mbf_costmap_nav.
/// nav2 1.3.14 has no outcome code: controller_server catches nav2_core exceptions and maps them to
/// FollowPath result error codes. The mapping chosen here, and why:
///   crashed after a collision / footprint hit / blocked lookahead -> nav2_core::NoValidControl
///     -> FollowPath NO_VALID_CONTROL (106). nav2's native "this controller cannot produce a command".
///   robot deviated past max_follow_distance -> nav2_core::FailedToMakeProgress
///     -> FollowPath FAILED_TO_MAKE_PROGRESS (105). It is a deviation, not an obstacle.
/// Both terminate the action, which is what the latched `is_crashed` requires: FTC never un-latches
/// within a goal, so returning zero velocity instead of throwing would leave the action spinning.
constexpr const char * kCrashReasonBlocked = "FTC: collision in path lookahead or footprint at actual pose";
constexpr const char * kCrashReasonDeviation = "FTC: robot further from the global plan than max_follow_distance";

rcl_interfaces::msg::ParameterDescriptor make_descriptor(
    const std::string & description, double lo, double hi)
{
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = description;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = lo;
    range.to_value = hi;
    d.floating_point_range.push_back(range);
    return d;
}

rcl_interfaces::msg::ParameterDescriptor make_int_descriptor(
    const std::string & description, int lo, int hi)
{
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = description;
    rcl_interfaces::msg::IntegerRange range;
    range.from_value = lo;
    range.to_value = hi;
    d.integer_range.push_back(range);
    return d;
}

}  // namespace

FTCPlanner::FTCPlanner()
{
}

void FTCPlanner::declare_parameters(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent)
{
    auto node = parent.lock();
    if (!node) {
        return;
    }
    const std::string p = name_ + ".";

    // Idempotent: configure() can run again after a cleanup/re-configure cycle.
    auto declare_d = [&](const std::string & n, double def, const rcl_interfaces::msg::ParameterDescriptor & d) {
        if (!node->has_parameter(n)) { node->declare_parameter(n, rclcpp::ParameterValue(def), d); }
    };
    auto declare_b = [&](const std::string & n, bool def) {
        if (!node->has_parameter(n)) { node->declare_parameter(n, rclcpp::ParameterValue(def)); }
    };
    auto declare_i = [&](const std::string & n, int def, const rcl_interfaces::msg::ParameterDescriptor & d) {
        if (!node->has_parameter(n)) { node->declare_parameter(n, rclcpp::ParameterValue(def), d); }
    };

    // Bounds are transcribed from cfg/FTCPlanner.cfg (plan §4b). Names are unchanged.
    declare_d(p + "speed_fast", config.speed_fast,
        make_descriptor("The max speed with which the control point is moved along the path if the straight distance is larger than speed_fast_threshold", 0.0, 2.0));
    declare_d(p + "speed_fast_threshold", config.speed_fast_threshold,
        make_descriptor("Min straight distance in front of the robot for fast speed to be used", 0.0, 5.0));
    declare_d(p + "speed_fast_threshold_angle", config.speed_fast_threshold_angle,
        make_descriptor("Max angle between current pose and pose on path to still count as straight line", 0.0, 45.0));
    declare_d(p + "speed_slow", config.speed_slow,
        make_descriptor("Slow speed", 0.0, 2.0));
    declare_d(p + "speed_angular", config.speed_angular,
        make_descriptor("The max angular speed with which the control point is moved along the path", 1.0, 180.0));
    declare_d(p + "acceleration", config.acceleration,
        make_descriptor("Acceleration for speed transition", 0.0, 10.0));

    declare_d(p + "kp_lon", config.kp_lon,
        make_descriptor("KP for speed controller lon", 0.0, 25.0));
    declare_d(p + "ki_lon", config.ki_lon,
        make_descriptor("KI for speed controller lon", 0.0, 5.0));
    declare_d(p + "ki_lon_max", config.ki_lon_max,
        make_descriptor("KI windup for speed controller lon", 0.0, 25.0));
    declare_d(p + "kd_lon", config.kd_lon,
        make_descriptor("KD for speed controller lon", 0.0, 5.0));
    declare_d(p + "ki_lat", config.ki_lat,
        make_descriptor("KI for speed controller lat", 0.0, 5.0));
    declare_d(p + "ki_lat_max", config.ki_lat_max,
        make_descriptor("KI windup for speed controller lat", 0.0, 25.0));
    declare_d(p + "kp_lat", config.kp_lat,
        make_descriptor("KP for speed controller lat", 0.0, 25.0));
    declare_d(p + "kd_lat", config.kd_lat,
        make_descriptor("KD for speed controller lat", 0.0, 25.0));
    declare_d(p + "kp_ang", config.kp_ang,
        make_descriptor("KP for angle controller", 0.0, 25.0));
    declare_d(p + "ki_ang", config.ki_ang,
        make_descriptor("KI for angle controller", 0.0, 5.0));
    declare_d(p + "ki_ang_max", config.ki_ang_max,
        make_descriptor("KI windup for speed controller angle", 0.0, 25.0));
    declare_d(p + "kd_ang", config.kd_ang,
        make_descriptor("KD for angle controller", 0.0, 25.0));

    declare_d(p + "max_cmd_vel_speed", config.max_cmd_vel_speed,
        make_descriptor("Max speed to send to the controller", 0.0, 5.0));
    declare_d(p + "max_cmd_vel_ang", config.max_cmd_vel_ang,
        make_descriptor("Max angular speed to send to the controller", 0.0, 6.28));
    declare_d(p + "max_goal_distance_error", config.max_goal_distance_error,
        make_descriptor("Wait for robot to get closer than max_goal_distance_error to the goal before setting goal as finished", 0.0, 3.0));
    declare_d(p + "max_goal_angle_error", config.max_goal_angle_error,
        make_descriptor("Wait for robot to get a better angle than max_goal_angle_error before setting goal as finished", 0.0, 360.0));
    declare_d(p + "goal_timeout", config.goal_timeout,
        make_descriptor("Timeout for max_goal_distance_error and max_goal_angle_error", 0.0, 100.0));
    declare_d(p + "max_follow_distance", config.max_follow_distance,
        make_descriptor("Stop controller if robot is further away than max_follow_distance (i.e. crash detection)", 0.0, 3.0));

    declare_b(p + "forward_only", config.forward_only);
    declare_b(p + "debug_pid", config.debug_pid);

    declare_b(p + "oscillation_recovery", config.oscillation_recovery);
    declare_d(p + "oscillation_v_eps", config.oscillation_v_eps,
        make_descriptor("Oscillation velocity eps", 0.0, 100.0));
    declare_d(p + "oscillation_omega_eps", config.oscillation_omega_eps,
        make_descriptor("Oscillation omega eps", 0.0, 100.0));
    declare_d(p + "oscillation_recovery_min_duration", config.oscillation_recovery_min_duration,
        make_descriptor("duration until recovery in s", 0.0, 100.0));

    declare_b(p + "check_obstacles", config.check_obstacles);
    declare_i(p + "obstacle_lookahead", config.obstacle_lookahead,
        make_int_descriptor("how many path segments should be used for collision check", 0, 20));
    declare_b(p + "obstacle_footprint", config.obstacle_footprint);
    declare_b(p + "debug_obstacle", config.debug_obstacle);
}

void FTCPlanner::read_parameters(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent)
{
    auto node = parent.lock();
    if (!node) {
        return;
    }
    const std::string p = name_ + ".";

    config.speed_fast = node->get_parameter(p + "speed_fast").as_double();
    config.speed_fast_threshold = node->get_parameter(p + "speed_fast_threshold").as_double();
    config.speed_fast_threshold_angle = node->get_parameter(p + "speed_fast_threshold_angle").as_double();
    config.speed_slow = node->get_parameter(p + "speed_slow").as_double();
    config.speed_angular = node->get_parameter(p + "speed_angular").as_double();
    config.acceleration = node->get_parameter(p + "acceleration").as_double();

    config.kp_lon = node->get_parameter(p + "kp_lon").as_double();
    config.ki_lon = node->get_parameter(p + "ki_lon").as_double();
    config.ki_lon_max = node->get_parameter(p + "ki_lon_max").as_double();
    config.kd_lon = node->get_parameter(p + "kd_lon").as_double();
    config.ki_lat = node->get_parameter(p + "ki_lat").as_double();
    config.ki_lat_max = node->get_parameter(p + "ki_lat_max").as_double();
    config.kp_lat = node->get_parameter(p + "kp_lat").as_double();
    config.kd_lat = node->get_parameter(p + "kd_lat").as_double();
    config.kp_ang = node->get_parameter(p + "kp_ang").as_double();
    config.ki_ang = node->get_parameter(p + "ki_ang").as_double();
    config.ki_ang_max = node->get_parameter(p + "ki_ang_max").as_double();
    config.kd_ang = node->get_parameter(p + "kd_ang").as_double();

    config.max_cmd_vel_speed = node->get_parameter(p + "max_cmd_vel_speed").as_double();
    config.max_cmd_vel_ang = node->get_parameter(p + "max_cmd_vel_ang").as_double();
    config.max_goal_distance_error = node->get_parameter(p + "max_goal_distance_error").as_double();
    config.max_goal_angle_error = node->get_parameter(p + "max_goal_angle_error").as_double();
    config.goal_timeout = node->get_parameter(p + "goal_timeout").as_double();
    config.max_follow_distance = node->get_parameter(p + "max_follow_distance").as_double();

    config.forward_only = node->get_parameter(p + "forward_only").as_bool();
    config.debug_pid = node->get_parameter(p + "debug_pid").as_bool();

    config.oscillation_recovery = node->get_parameter(p + "oscillation_recovery").as_bool();
    config.oscillation_v_eps = node->get_parameter(p + "oscillation_v_eps").as_double();
    config.oscillation_omega_eps = node->get_parameter(p + "oscillation_omega_eps").as_double();
    config.oscillation_recovery_min_duration =
        node->get_parameter(p + "oscillation_recovery_min_duration").as_double();

    config.check_obstacles = node->get_parameter(p + "check_obstacles").as_bool();
    config.obstacle_lookahead = static_cast<int>(node->get_parameter(p + "obstacle_lookahead").as_int());
    config.obstacle_footprint = node->get_parameter(p + "obstacle_footprint").as_bool();
    config.debug_obstacle = node->get_parameter(p + "debug_obstacle").as_bool();
}

void FTCPlanner::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    parent_ = parent;
    name_ = name;
    auto node = parent_.lock();
    if (!node) {
        throw nav2_core::InvalidController("FTCPlanner: parent node expired during configure");
    }

    tf_buffer_ = tf;
    clock_ = node->get_clock();
    // Every Time in this class is taken from the node clock. A default-constructed rclcpp::Time carries
    // RCL_SYSTEM_TIME, and subtracting it from clock_->now() throws
    // "can't subtract times with different time sources" the first time the state machine is timed.
    state_entered_time_ = clock_->now();
    last_time_ = clock_->now();
    time_last_oscillation_ = clock_->now();
    costmap_ = costmap_ros.get();
    costmap_map_ = costmap_->getCostmap();

    declare_parameters(parent_);
    read_parameters(parent_);

    // Runtime writes stay supported (plan §4b): a post-set callback re-reads the declared parameters
    // into the in-memory config struct. Post-set is where swapping a struct is safe.
    post_set_handle_ = node->add_post_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &) {
            read_parameters(parent_);
            failure_detector_.setBufferLength(
                std::round(config.oscillation_recovery_min_duration * 10));
        });

    // planner_get_progress: mower_logic's progress read. The ROS 1 name was
    // <private_nh of the plugin>/planner_get_progress; the plugin-name prefix is kept so two FTC
    // instances in one controller server (mowing vs docking) still have one service each.
    // The index semantics are unchanged: index into the path last handed to setPlan.
    progress_server_ = node->create_service<ftc_local_planner::srv::PlannerGetProgress>(
        name_ + "/planner_get_progress",
        std::bind(&FTCPlanner::getProgress, this, std::placeholders::_1, std::placeholders::_2));

    global_point_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(name_ + "/global_point", 1);
    global_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>(
        name_ + "/global_plan", rclcpp::QoS(1).transient_local());
    obstacle_marker_pub_ = node->create_publisher<visualization_msgs::msg::Marker>(
        name_ + "/costmap_marker", 10);
    state_pub_ = node->create_publisher<std_msgs::msg::String>(
        name_ + "/ftc_state", rclcpp::QoS(1).transient_local());

    completion_state_ = CompletionRegistry::acquire(name_);

    current_state = PRE_ROTATE;

    // PID Debugging topic
    if (config.debug_pid) {
        pubPid_ = node->create_publisher<ftc_local_planner::msg::PID>(
            name_ + "/debug_pid", rclcpp::QoS(1).transient_local());
    }

    // Recovery behavior initialization
    failure_detector_.setBufferLength(std::round(config.oscillation_recovery_min_duration * 10));

    RCLCPP_INFO(node->get_logger(), "FTCLocalPlannerROS: Version 2 Init (nav2_core::Controller).");
}

void FTCPlanner::cleanup()
{
    CompletionRegistry::release(name_);
    completion_state_.reset();
    progress_server_.reset();
    global_point_pub_.reset();
    global_plan_pub_.reset();
    obstacle_marker_pub_.reset();
    pubPid_.reset();
    state_pub_.reset();
    costmap_ = nullptr;
    costmap_map_ = nullptr;
}

void FTCPlanner::activate()
{
    current_state = PRE_ROTATE;
    is_crashed = false;
    auto node = parent_.lock();
    if (node) {
        state_entered_time_ = node->get_clock()->now();
    }
}

void FTCPlanner::deactivate()
{
}

void FTCPlanner::setPlan(const nav_msgs::msg::Path & path)
{
    auto node = parent_.lock();
    if (!node) {
        return;
    }
    rclcpp::Time now = node->get_clock()->now();

    current_state = PRE_ROTATE;
    state_entered_time_ = now;
    is_crashed = false;

    global_plan = path.poses;
    current_index = 0;
    current_progress = 0.0;

    last_time_ = now;
    current_movement_speed = config.speed_slow;

    lat_error = 0.0;
    lon_error = 0.0;
    angle_error = 0.0;
    i_lon_error = 0.0;
    i_lat_error = 0.0;
    i_angle_error = 0.0;

    nav_msgs::msg::Path out;

    if (global_plan.size() > 2)
    {
        // duplicate last point
        global_plan.push_back(global_plan.back());
        // give second from last point last oriantation as the point before that
        global_plan[global_plan.size() - 2].pose.orientation = global_plan[global_plan.size() - 3].pose.orientation;
        out.header = path.header;
        out.poses = path.poses;
    }
    else
    {
        RCLCPP_WARN(node->get_logger(),
            "FTCLocalPlannerROS: Global plan was too short. Need a minimum of 3 poses - Cancelling.");
        current_state = FINISHED;
        state_entered_time_ = node->get_clock()->now();
    }
    global_plan_pub_->publish(out);

    RCLCPP_INFO(node->get_logger(), "FTCLocalPlannerROS: Got new global plan with %zu points.",
        path.poses.size());

    publish_completion_state();
}

FTCPlanner::~FTCPlanner()
{
    CompletionRegistry::release(name_);
}

double FTCPlanner::distanceLookahead()
{
    if (global_plan.size() < 2)
    {
        return 0;
    }
    Eigen::Quaternion<double> current_rot(current_control_point.linear());

    Eigen::Affine3d last_straight_point = current_control_point;
    for (std::uint32_t i = current_index + 1; i < global_plan.size(); i++)
    {
        tf2::fromMsg(global_plan[i].pose, last_straight_point);
        // check, if direction is the same. if so, we add the distance
        Eigen::Quaternion<double> rot2(last_straight_point.linear());
        if (std::abs(rot2.angularDistance(current_rot)) > config.speed_fast_threshold_angle * (M_PI / 180.0))
        {
            break;
        }
    }

    return (last_straight_point.translation() - current_control_point.translation()).norm();
}

geometry_msgs::msg::TwistStamped FTCPlanner::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker)
{
    (void)pose;
    (void)velocity;
    (void)goal_checker;

    auto node = parent_.lock();
    geometry_msgs::msg::TwistStamped cmd_vel;
    if (!node) {
        throw nav2_core::ControllerTFError("FTCPlanner: parent node expired");
    }
    rclcpp::Time now = node->get_clock()->now();
    double dt = (now - last_time_).seconds();
    last_time_ = now;

    cmd_vel.header.frame_id = costmap_->getBaseFrameID();
    cmd_vel.header.stamp = now;

    if (is_crashed)
    {
        cmd_vel.twist.linear.x = 0;
        cmd_vel.twist.angular.z = 0;
        publish_completion_state();
        throw nav2_core::NoValidControl(kCrashReasonBlocked);
    }

    if (current_state == FINISHED)
    {
        cmd_vel.twist.linear.x = 0;
        cmd_vel.twist.angular.z = 0;
        publish_completion_state();
        return cmd_vel;
    }

    // We're not crashed and not finished.
    // First, we update the control point if needed. This is needed since we need the local_control_point to calculate the next state.
    update_control_point(dt);
    // Then, update the planner state.
    auto new_planner_state = update_planner_state();
    if (new_planner_state != current_state)
    {
        RCLCPP_INFO(node->get_logger(), "FTCLocalPlannerROS: Switching to state %s",
            stateToString(new_planner_state).c_str());
        state_entered_time_ = node->get_clock()->now();
        current_state = new_planner_state;
    }

    if (checkCollision(config.obstacle_lookahead))
    {
        cmd_vel.twist.linear.x = 0;
        cmd_vel.twist.angular.z = 0;
        is_crashed = true;
        publish_completion_state();
        throw nav2_core::NoValidControl(kCrashReasonBlocked);
    }

    // Finally, we calculate the velocity commands.
    calculate_velocity_commands(dt, cmd_vel);

    if (is_crashed)
    {
        cmd_vel.twist.linear.x = 0;
        cmd_vel.twist.angular.z = 0;
        publish_completion_state();
        throw nav2_core::FailedToMakeProgress(kCrashReasonDeviation);
    }

    publish_completion_state();
    return cmd_vel;
}

bool FTCPlanner::cancel()
{
    auto node = parent_.lock();
    if (node) {
        RCLCPP_WARN(node->get_logger(), "FTCLocalPlannerROS: FTC planner was cancelled.");
        state_entered_time_ = node->get_clock()->now();
    }
    current_state = FINISHED;
    publish_completion_state();
    return true;
}

void FTCPlanner::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
    // nav2 convention: 0 means "no limit". A percentage is relative to this controller's own
    // max_cmd_vel_speed, which is the only max this plugin knows about.
    if (speed_limit <= 0.0) {
        speed_limit_cap_ = std::numeric_limits<double>::infinity();
    } else if (percentage) {
        speed_limit_cap_ = config.max_cmd_vel_speed * (speed_limit / 100.0);
    } else {
        speed_limit_cap_ = speed_limit;
    }
}

std::uint32_t FTCPlanner::update_planner_state()
{
    switch (current_state)
    {
    case PRE_ROTATE:
    {
        if (time_in_current_state() > config.goal_timeout)
        {
            RCLCPP_ERROR(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: Error reaching goal. goal_timeout (%f) reached - Timeout in PRE_ROTATE phase.", config.goal_timeout);
            is_crashed = true;
            return FINISHED;
        }
        if (std::abs(angle_error) * (180.0 / M_PI) < config.max_goal_angle_error)
        {
            RCLCPP_INFO(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: PRE_ROTATE finished. Starting following");
            return FOLLOWING;
        }
    }
    break;
    case FOLLOWING:
    {
        double distance = local_control_point.translation().norm();
        // check for crash
        if (distance > config.max_follow_distance)
        {
            RCLCPP_ERROR(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: Robot is far away from global plan. distance (%f) > max_follow_distance (%f) It probably has crashed.", distance, config.max_follow_distance);
            is_crashed = true;
            return FINISHED;
        }

        // check if we're done following
        if (current_index == global_plan.size() - 2)
        {
            RCLCPP_INFO(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: switching planner to position mode");
            return WAITING_FOR_GOAL_APPROACH;
        }
    }
    break;
    case WAITING_FOR_GOAL_APPROACH:
    {
        double distance = local_control_point.translation().norm();
        if (time_in_current_state() > config.goal_timeout)
        {
            RCLCPP_WARN(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: Could not reach goal position. goal_timeout (%f) reached - Attempting final rotation anyways.", config.goal_timeout);
            return POST_ROTATE;
        }
        if (distance < config.max_goal_distance_error)
        {
            RCLCPP_INFO(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: Reached goal position.");
            return POST_ROTATE;
        }
    }
    break;
    case POST_ROTATE:
    {
        if (time_in_current_state() > config.goal_timeout)
        {
            RCLCPP_WARN(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: Could not reach goal rotation. goal_timeout (%f) reached", config.goal_timeout);
            return FINISHED;
        }
        if (std::abs(angle_error) * (180.0 / M_PI) < config.max_goal_angle_error)
        {
            RCLCPP_INFO(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: POST_ROTATE finished.");
            return FINISHED;
        }
    }
    break;
    case FINISHED:
    {
        // Nothing to do here
    }
    break;
    }

    return current_state;
}

void FTCPlanner::update_control_point(double dt)
{
    switch (current_state)
    {
    case PRE_ROTATE:
        tf2::fromMsg(global_plan[0].pose, current_control_point);
        break;
    case FOLLOWING:
    {
        // Normal planner operation
        double straight_dist = distanceLookahead();
        double speed;
        if (straight_dist >= config.speed_fast_threshold)
        {
            speed = config.speed_fast;
        }
        else
        {
            speed = config.speed_slow;
        }

        if (speed > current_movement_speed)
        {
            // accelerate
            current_movement_speed += dt * config.acceleration;
            if (current_movement_speed > speed)
                current_movement_speed = speed;
        }
        else if (speed < current_movement_speed)
        {
            // decelerate
            current_movement_speed -= dt * config.acceleration;
            if (current_movement_speed < speed)
                current_movement_speed = speed;
        }

        double distance_to_move = dt * current_movement_speed;
        double angle_to_move = dt * config.speed_angular * (M_PI / 180.0);

        Eigen::Affine3d nextPose, currentPose;
        while (angle_to_move > 0 && distance_to_move > 0 && current_index < global_plan.size() - 2)
        {
            tf2::fromMsg(global_plan[current_index].pose, currentPose);
            tf2::fromMsg(global_plan[current_index + 1].pose, nextPose);

            double pose_distance = (nextPose.translation() - currentPose.translation()).norm();

            Eigen::Quaternion<double> current_rot(currentPose.linear());
            Eigen::Quaternion<double> next_rot(nextPose.linear());

            double pose_distance_angular = current_rot.angularDistance(next_rot);

            if (pose_distance <= 0.0)
            {
                RCLCPP_WARN(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: Skipping duplicate point in global plan.");
                current_index++;
                continue;
            }

            double remaining_distance_to_next_pose = pose_distance * (1.0 - current_progress);
            double remaining_angular_distance_to_next_pose = pose_distance_angular * (1.0 - current_progress);

            if (remaining_distance_to_next_pose < distance_to_move &&
                remaining_angular_distance_to_next_pose < angle_to_move)
            {
                // we need to move further than the remaining distance_to_move. Skip to the next point and decrease distance_to_move.
                current_progress = 0.0;
                current_index++;
                distance_to_move -= remaining_distance_to_next_pose;
                angle_to_move -= remaining_angular_distance_to_next_pose;
            }
            else
            {
                // we cannot reach the next point yet, so we update the percentage
                double current_progress_distance =
                    (pose_distance * current_progress + distance_to_move) / pose_distance;
                double current_progress_angle =
                    (pose_distance_angular * current_progress + angle_to_move) / pose_distance_angular;
                current_progress = fmin(current_progress_angle, current_progress_distance);
                if (current_progress > 1.0)
                {
                    RCLCPP_WARN(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: FTC PLANNER: Progress > 1.0");
                }
                distance_to_move = 0;
                angle_to_move = 0;
            }
        }

        tf2::fromMsg(global_plan[current_index].pose, currentPose);
        tf2::fromMsg(global_plan[current_index + 1].pose, nextPose);
        // interpolate between points
        Eigen::Quaternion<double> rot1(currentPose.linear());
        Eigen::Quaternion<double> rot2(nextPose.linear());

        Eigen::Vector3d trans1 = currentPose.translation();
        Eigen::Vector3d trans2 = nextPose.translation();

        Eigen::Affine3d result;
        result.translation() = (1.0 - current_progress) * trans1 + current_progress * trans2;
        result.linear() = rot1.slerp(current_progress, rot2).toRotationMatrix();

        current_control_point = result;
    }
    break;
    case POST_ROTATE:
        tf2::fromMsg(global_plan[global_plan.size() - 1].pose, current_control_point);
        break;
    case WAITING_FOR_GOAL_APPROACH:
        break;
    case FINISHED:
        break;
    }

    {
        geometry_msgs::msg::PoseStamped viz;
        viz.header = global_plan[current_index].header;
        viz.pose = tf2::toMsg(current_control_point);
        global_point_pub_->publish(viz);
    }

    // ROS 1 hardcoded "base_footprint"/"map"; those are the costmap's own frames, so read them from the
    // costmap instead of repeating the literals.
    geometry_msgs::msg::TransformStamped map_to_base = tf_buffer_->lookupTransform(
        costmap_->getBaseFrameID(), costmap_->getGlobalFrameID(),
        tf2::TimePointZero, tf2::durationFromSec(1.0));

    tf2::doTransform(current_control_point, local_control_point, map_to_base);

    lat_error = local_control_point.translation().y();
    lon_error = local_control_point.translation().x();
    angle_error = local_control_point.rotation().eulerAngles(0, 1, 2).z();
}

void FTCPlanner::calculate_velocity_commands(double dt, geometry_msgs::msg::TwistStamped & cmd_vel)
{
    // check, if we're completely done
    if (current_state == FINISHED || is_crashed) {
        cmd_vel.twist.linear.x = 0;
        cmd_vel.twist.angular.z = 0;
        return;
    }

    i_lon_error += lon_error * dt;
    i_lat_error += lat_error * dt;
    i_angle_error += angle_error * dt;

    if (i_lon_error > config.ki_lon_max) {
        i_lon_error = config.ki_lon_max;
    } else if (i_lon_error < -config.ki_lon_max) {
        i_lon_error = -config.ki_lon_max;
    }

    if (i_lat_error > config.ki_lat_max) {
        i_lat_error = config.ki_lat_max;
    } else if (i_lat_error < -config.ki_lat_max) {
        i_lat_error = -config.ki_lat_max;
    }

    if (i_angle_error > config.ki_ang_max) {
        i_angle_error = config.ki_ang_max;
    } else if (i_angle_error < -config.ki_ang_max) {
        i_angle_error = -config.ki_ang_max;
    }

    double d_lat = (lat_error - last_lat_error) / dt;
    double d_lon = (lon_error - last_lon_error) / dt;
    double d_angle = (angle_error - last_angle_error) / dt;

    last_lat_error = lat_error;
    last_lon_error = lon_error;
    last_angle_error = angle_error;

    // nav2's speed-limit topic caps this controller's linear command.
    const double max_speed = std::min(config.max_cmd_vel_speed, speed_limit_cap_);

    // allow linear movement only if in following state

    if (current_state == FOLLOWING || current_state == WAITING_FOR_GOAL_APPROACH) {
        double lin_speed = lon_error * config.kp_lon + i_lon_error * config.ki_lon + d_lon * config.kd_lon;
        if (lin_speed < 0 && config.forward_only) {
            lin_speed = 0;
        } else {
            if (lin_speed > max_speed) {
                lin_speed = max_speed;
            }
            else if (lin_speed < -max_speed) {
                lin_speed = -max_speed;
            }

            if (lin_speed < 0) {
                lat_error *= -1.0;
            }
        }
        cmd_vel.twist.linear.x = lin_speed;
    } else {
        cmd_vel.twist.linear.x = 0.0;
    }

    if (current_state == FOLLOWING || current_state == WAITING_FOR_GOAL_APPROACH) {
        double ang_speed = angle_error * config.kp_ang + i_angle_error * config.ki_ang + d_angle * config.kd_ang +
                           lat_error * config.kp_lat   + i_lat_error * config.ki_lat   + d_lat * config.kd_lat;

        if (ang_speed > config.max_cmd_vel_ang) {
            ang_speed = config.max_cmd_vel_ang;
        } else if (ang_speed < -config.max_cmd_vel_ang) {
            ang_speed = -config.max_cmd_vel_ang;
        }

        cmd_vel.twist.angular.z = ang_speed;
    } else {
        double ang_speed = angle_error * config.kp_ang + i_angle_error * config.ki_ang + d_angle * config.kd_ang;
        if (ang_speed > config.max_cmd_vel_ang) {
            ang_speed = config.max_cmd_vel_ang;
        } else if (ang_speed < -config.max_cmd_vel_ang) {
            ang_speed = -config.max_cmd_vel_ang;
        }

        cmd_vel.twist.angular.z = ang_speed;

        // check if robot oscillates
        bool is_oscillating = checkOscillation(cmd_vel);
        if (is_oscillating) {
            ang_speed = config.max_cmd_vel_ang;
            cmd_vel.twist.angular.z = ang_speed;
        }
    }

    if (config.debug_pid && pubPid_) {
        ftc_local_planner::msg::PID debugPidMsg;
        debugPidMsg.stamp = clock_->now();

        // proportional
        debugPidMsg.kp_lat_set = lat_error * config.kp_lat;
        debugPidMsg.kp_lon_set = lon_error * config.kp_lon;
        debugPidMsg.kp_ang_set = angle_error * config.kp_ang;

        // integral
        debugPidMsg.ki_lat_set = i_lat_error * config.ki_lat;
        debugPidMsg.ki_lon_set = i_lon_error * config.ki_lon;
        debugPidMsg.ki_ang_set = i_angle_error * config.ki_ang;

        // diff
        debugPidMsg.kd_lat_set = d_lat * config.kd_lat;
        debugPidMsg.kd_lon_set = d_lon * config.kd_lon;
        debugPidMsg.kd_ang_set = d_angle * config.kd_ang;

        // errors
        debugPidMsg.lon_err = lon_error;
        debugPidMsg.lat_err = lat_error;
        debugPidMsg.ang_err = angle_error;

        // speeds
        debugPidMsg.ang_speed = cmd_vel.twist.angular.z;
        debugPidMsg.lin_speed = cmd_vel.twist.linear.x;

        pubPid_->publish(debugPidMsg);
    }
}

bool FTCPlanner::getProgress(
    const std::shared_ptr<ftc_local_planner::srv::PlannerGetProgress::Request> request,
    std::shared_ptr<ftc_local_planner::srv::PlannerGetProgress::Response> response)
{
    (void)request;
    response->index = current_index;
    return true;
}

bool FTCPlanner::checkCollision(int max_points)
{
    unsigned int x;
    unsigned int y;

    std::vector<geometry_msgs::msg::Point> footprint;
    visualization_msgs::msg::Marker obstacle_marker;

    if (!config.check_obstacles)
    {
        return false;
    }
    if (global_plan.empty())
    {
        return false;
    }
    // maximal costs
    unsigned char previous_cost = 255;
    // ensure look ahead not out of plan
    if (static_cast<std::size_t>(max_points) > global_plan.size())
    {
        max_points = static_cast<int>(global_plan.size());
    }

    // calculate cost of footprint at robots actual pose
    if (config.obstacle_footprint)
    {
        costmap_->getOrientedFootprint(footprint);
        for (const auto & point : footprint)
        {
            // check cost of each point of footprint
            if (costmap_map_->worldToMap(point.x, point.y, x, y))
            {
                unsigned char costs = costmap_map_->getCost(x, y);
                if (costs >= nav2_costmap_2d::LETHAL_OBSTACLE)
                {
                    RCLCPP_WARN(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: Possible collision of footprint at actual pose. Stop local planner.");
                    return true;
                }
            }
        }
    }

    for (int i = 0; i < max_points; i++)
    {
        // ROS 1 clamped with `if (index > global_plan.size()) index = global_plan.size();` and then
        // indexed global_plan[index] — an out-of-bounds read at the clamp. Clamping to the last valid
        // index keeps the intent and removes the UB; it cannot change the answer for any in-range index.
        std::size_t index = static_cast<std::size_t>(current_index) + static_cast<std::size_t>(i);
        if (index >= global_plan.size())
        {
            index = global_plan.size() - 1;
        }
        const geometry_msgs::msg::PoseStamped & x_pose = global_plan[index];

        if (costmap_map_->worldToMap(x_pose.pose.position.x, x_pose.pose.position.y, x, y))
        {
            unsigned char costs = costmap_map_->getCost(x, y);
            if (config.debug_obstacle)
            {
                debugObstacle(obstacle_marker, x, y, costs, max_points);
            }
            // Near at obstacel
            if (costs > 0)
            {
                // Possible collision
                if (costs > 127 && costs > previous_cost)
                {
                    RCLCPP_WARN(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: Possible collision. Stop local planner.");
                    return true;
                }
            }
            previous_cost = costs;
        }
    }
    return false;
}

bool FTCPlanner::checkOscillation(geometry_msgs::msg::TwistStamped & cmd_vel)
{
    bool oscillating = false;
    // detect and resolve oscillations
    if (config.oscillation_recovery)
    {
        double max_vel_theta = config.max_cmd_vel_ang;

        failure_detector_.update(cmd_vel, config.max_cmd_vel_speed, config.max_cmd_vel_speed, max_vel_theta,
                                 config.oscillation_v_eps, config.oscillation_omega_eps);

        oscillating = failure_detector_.isOscillating();

        if (oscillating) // we are currently oscillating
        {
            if (!oscillation_detected_) // do we already know that robot oscillates?
            {
                time_last_oscillation_ = clock_->now(); // save time when oscillation was detected
                oscillation_detected_ = true;
            }
            // calculate duration of actual oscillation
            bool oscillation_duration_timeout = !((clock_->now() - time_last_oscillation_).seconds() < config.oscillation_recovery_min_duration); // check how long we oscillate
            if (oscillation_duration_timeout)
            {
                if (!oscillation_warning_) // ensure to send warning just once instead of spamming around
                {
                    RCLCPP_WARN(rclcpp::get_logger("FTCLocalPlannerROS"), "FTCLocalPlannerROS: possible oscillation (of the robot or its local plan) detected. Activating recovery strategy (prefer current turning direction during optimization).");
                    oscillation_warning_ = true;
                }
                return true;
            }
            return false; // oscillating but timeout not reached
        }
        else
        {
            // not oscillating
            time_last_oscillation_ = clock_->now(); // save time when oscillation was detected
            oscillation_detected_ = false;
            oscillation_warning_ = false;
            return false;
        }
    }
    return false; // no check for oscillation
}

void FTCPlanner::debugObstacle(visualization_msgs::msg::Marker & obstacle_points, double x, double y,
                               unsigned char cost, int maxIDs)
{
    if (obstacle_points.points.empty())
    {
        obstacle_points.header.frame_id = costmap_->getGlobalFrameID();
        obstacle_points.header.stamp = clock_->now();
        obstacle_points.action = visualization_msgs::msg::Marker::ADD;
        obstacle_points.pose.orientation.w = 1.0;
        obstacle_points.type = visualization_msgs::msg::Marker::POINTS;
        obstacle_points.scale.x = 0.2;
        obstacle_points.scale.y = 0.2;
    }
    obstacle_points.id = static_cast<std::int32_t>(obstacle_points.points.size() + 1);

    if (cost < 127)
    {
        obstacle_points.color.g = 1.0f;
    }

    if (cost >= 127 && cost < 255)
    {
        obstacle_points.color.r = 1.0f;
    }
    obstacle_points.color.a = 1.0;
    geometry_msgs::msg::Point p;
    costmap_map_->mapToWorld(x, y, p.x, p.y);
    p.z = 0;

    obstacle_points.points.push_back(p);
    if (static_cast<int>(obstacle_points.points.size()) >= maxIDs || cost > 0)
    {
        obstacle_marker_pub_->publish(obstacle_points);
        obstacle_points.points.clear();
    }
}

void FTCPlanner::publish_completion_state()
{
    if (completion_state_) {
        completion_state_->state = current_state;
        completion_state_->crashed = is_crashed;
        completion_state_->current_index = current_index;
        completion_state_->plan_size = static_cast<std::uint32_t>(global_plan.size());
    }
    if (state_pub_) {
        std_msgs::msg::String msg;
        msg.data = "state=" + stateToString(current_state) +
            " crashed=" + (is_crashed ? "1" : "0") +
            " index=" + std::to_string(current_index) +
            " plan_size=" + std::to_string(global_plan.size());
        state_pub_->publish(msg);
    }
}

}  // namespace ftc_local_planner
