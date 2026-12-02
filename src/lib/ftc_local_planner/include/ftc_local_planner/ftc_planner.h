#ifndef FTC_LOCAL_PLANNER_FTC_PLANNER_H_
#define FTC_LOCAL_PLANNER_FTC_PLANNER_H_

// FTC follow-the-carrot controller, re-parented onto nav2_core::Controller (task-37, plan §11 option A).
//
// The algorithm is the ROS 1 one, unchanged: a control point is advanced along the received path at a
// bounded linear/angular rate, the robot PID-chases that control point in the robot frame, and the
// planner walks PRE_ROTATE -> FOLLOWING -> WAITING_FOR_GOAL_APPROACH -> POST_ROTATE -> FINISHED.
// Deviation stop (max_follow_distance), collision stop (costmap lookahead + footprint) and the
// oscillation detector all latch `is_crashed`, which is what makes the goal checker report failure.
//
// What changed is only the host: mbf_costmap_core::CostmapController does not exist on any ROS 2 distro,
// so the lifecycle split, the message types, the parameter mechanism and the failure signalling are nav2's.

#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/string.hpp"

#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

#include "ftc_local_planner/completion_state.h"
#include "ftc_local_planner/msg/pid.hpp"
#include "ftc_local_planner/recovery_behaviors.h"
#include "ftc_local_planner/srv/planner_get_progress.hpp"

namespace ftc_local_planner
{

/// The 34 surviving parameters of cfg/FTCPlanner.cfg.
///
/// `restore_defaults` is the one .cfg entry that is NOT carried: it is a dynamic_reconfigure idiom and
/// plan §4b drops it. Names, defaults and bounds are transcribed from the .cfg verbatim — the names are
/// the contract (TEAM.md §7.1 counts 35 parameters here; 35 - restore_defaults = 34).
struct FTCConfig
{
  // ControlPoint
  double speed_fast{0.5};
  double speed_fast_threshold{1.5};
  double speed_fast_threshold_angle{5.0};
  double speed_slow{0.2};
  double speed_angular{20.0};
  double acceleration{1.0};

  // PID
  double kp_lon{1.0};
  double ki_lon{0.0};
  double ki_lon_max{10.0};
  double kd_lon{0.0};
  double ki_lat{0.0};
  double ki_lat_max{10.0};
  double kp_lat{1.0};
  double kd_lat{0.0};
  double kp_ang{1.0};
  double ki_ang{0.0};
  double ki_ang_max{10.0};
  double kd_ang{0.0};

  // Robot
  double max_cmd_vel_speed{2.0};
  double max_cmd_vel_ang{2.0};
  double max_goal_distance_error{1.0};
  double max_goal_angle_error{10.0};
  double goal_timeout{5.0};
  double max_follow_distance{1.0};

  // top level
  bool forward_only{true};
  bool debug_pid{false};

  // recovery
  bool oscillation_recovery{true};
  double oscillation_v_eps{5.0};
  double oscillation_omega_eps{5.0};
  double oscillation_recovery_min_duration{5.0};

  // obstacles
  bool check_obstacles{true};
  int obstacle_lookahead{5};
  bool obstacle_footprint{true};
  bool debug_obstacle{true};
};

class FTCPlanner : public nav2_core::Controller
{
private:
    rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
    std::string name_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::Clock::SharedPtr clock_;
    nav2_costmap_2d::Costmap2DROS * costmap_{nullptr};
    nav2_costmap_2d::Costmap2D * costmap_map_{nullptr};

    // State tracking
    std::uint32_t current_state{PRE_ROTATE};
    rclcpp::Time state_entered_time_ = rclcpp::Time(RCL_ROS_TIME);

    bool is_crashed{false};

    /// Advertised to the FTC goal checker through the process-local registry (see completion_state.h).
    std::shared_ptr<CompletionState> completion_state_;

    rclcpp::Service<ftc_local_planner::srv::PlannerGetProgress>::SharedPtr progress_server_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr global_point_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_plan_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr obstacle_marker_pub_;
    rclcpp::Publisher<ftc_local_planner::msg::PID>::SharedPtr pubPid_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;

    std::vector<geometry_msgs::msg::PoseStamped> global_plan;

    FTCConfig config;
    /// Live copy of max_cmd_vel_speed after nav2's speed-limit topic has clamped it.
    double speed_limit_cap_{std::numeric_limits<double>::infinity()};

    Eigen::Affine3d current_control_point;

    /**
     * PID State
     */
    double lat_error, lon_error, angle_error = 0.0;
    double last_lon_error = 0.0;
    double last_lat_error = 0.0;
    double last_angle_error = 0.0;
    double i_lon_error = 0.0;
    double i_lat_error = 0.0;
    double i_angle_error = 0.0;
    rclcpp::Time last_time_ = rclcpp::Time(RCL_ROS_TIME);

    /**
     * Speed ramp for acceleration and deceleration
     */
    double current_movement_speed;

    /**
     * State for point interpolation
     */
    std::uint32_t current_index;
    double current_progress;
    Eigen::Affine3d local_control_point;

    /**
     * Private members
     */
    FailureDetector failure_detector_; //!< Detect if the robot got stucked
    rclcpp::Time time_last_oscillation_ = rclcpp::Time(RCL_ROS_TIME);  //!< Store at which time stamp the last oscillation was detected
    bool oscillation_detected_ = false;
    bool oscillation_warning_ = false;

    rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_handle_;

    double distanceLookahead();
    std::uint32_t update_planner_state();
    void update_control_point(double dt);
    void calculate_velocity_commands(double dt, geometry_msgs::msg::TwistStamped & cmd_vel);

    /**
     * @brief check for obstacles in path as well as collision at actual pose
     * @param max_points number of path segments (of global path) to check
     * @return true if collision will happen.
     */
    bool checkCollision(int max_points);

    /**
     * @brief check if robot oscillates (only angular). Can be used to do some recovery
     * @param cmd_vel last velocity message send to robot
     * @return true if robot oscillates
     */
    bool checkOscillation(geometry_msgs::msg::TwistStamped & cmd_vel);

    /**
     * @brief publish obstacles on path as marker array.
     * @param obstacle_points already collected points to visualize
     * @param x X position in costmap
     * @param y Y position in costmap
     * @param cost cost value of cell
     * @param maxIDs num of markers before publishing
     */
    void debugObstacle(visualization_msgs::msg::Marker & obstacle_points, double x, double y,
                       unsigned char cost, int maxIDs);

    /// Declare every FTCConfig parameter on the parent node under `<plugin_name>.`, with the bounds the
    /// .cfg declared (plan §4b: descriptors with transcribed bounds), then read them into `config`.
    void declare_parameters(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent);

    /// Re-read the declared parameters into `config`. Used at configure() and by the post-set callback,
    /// which is where plan §4b puts a runtime write (swapping an in-memory struct is safe there).
    void read_parameters(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent);

    void publish_completion_state();

    std::string stateToString(std::uint32_t state)
    {
        switch (state) {
            case PRE_ROTATE:
                return "PRE_ROTATE";
            case FOLLOWING:
                return "FOLLOWING";
            case WAITING_FOR_GOAL_APPROACH:
                return "WAITING_FOR_GOAL_APPROACH";
            case POST_ROTATE:
                return "POST_ROTATE";
            case FINISHED:
                return "FINISHED";
            default:
                return "UNKNOWN";
        }
    }

    double time_in_current_state()
    {
        return (clock_->now() - state_entered_time_).seconds();
    }

public:
    FTCPlanner();

    bool getProgress(
        const std::shared_ptr<ftc_local_planner::srv::PlannerGetProgress::Request> request,
        std::shared_ptr<ftc_local_planner::srv::PlannerGetProgress::Response> response);

    void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
        std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

    void cleanup() override;

    void activate() override;

    void deactivate() override;

    void setPlan(const nav_msgs::msg::Path & path) override;

    ~FTCPlanner() override;

    geometry_msgs::msg::TwistStamped computeVelocityCommands(
        const geometry_msgs::msg::PoseStamped & pose,
        const geometry_msgs::msg::Twist & velocity,
        nav2_core::GoalChecker * goal_checker) override;

    void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

    bool cancel() override;
};

}  // namespace ftc_local_planner

#endif
