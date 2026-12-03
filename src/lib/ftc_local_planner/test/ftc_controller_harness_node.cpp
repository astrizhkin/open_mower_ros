// Controller-level harness for the FTC nav2 controller plugin (task-37 / M4.1).
//
// WHAT THIS IS. A closed loop around the *released* nav2 controller_server: this node owns a simulated
// differential-drive plant, a map, TF and odom; nav2's own controller_server owns the costmap and loads
// the FTC plugin through pluginlib from a yaml that names it. The harness sends a FollowPath goal, drives
// the plant from the commands the controller publishes, and reports the tracked cross-track and heading
// error against FTC's OWN thresholds (max_follow_distance, max_goal_distance_error, max_goal_angle_error,
// goal_timeout) — not against the 5°/0.2 m tolerances, which FTC discards (plan §11.1).
//
// WHAT IT IS NOT. It is not a mowing pass. mower_logic is not ported on this branch, so there is no
// behaviour tree, no coverage planner and no ExePath client. This proves the controller half.
//
// SCENARIOS (parameter `scenario`), each with an expectation the harness can be WRONG about — that is
// what makes it an instrument rather than a demo:
//   follow        nominal two-leg path. Expect SUCCEEDED, and report the error curve.
//   obstacle      lethal wall on the path. Expect the controller to REFUSE (NO_VALID_CONTROL).
//                 PASS only if the refusal happened; a robot that drove through the wall fails.
//   deviation     the plant is shoved sideways past max_follow_distance mid-run.
//                 Expect FAILED_TO_MAKE_PROGRESS (FTC's own deviation stop). Same PASS rule.
//   stock_checker same path as `follow`, but the goal checker is nav2's stock SimpleGoalChecker with a
//                 wide yaw tolerance. Expect it to end the run while FTC is still rotating — the
//                 demonstration that the custom checker is load-bearing, not decoration.
//   short_path    a 2-pose path. Reports what happens; asserts nothing (see the task report).

#include <algorithm>
#include <chrono>
#include <thread>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/string.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"

#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"

#include "nav2_msgs/action/follow_path.hpp"

#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace
{

double wrap_pi(double a)
{
    while (a > M_PI) { a -= 2.0 * M_PI; }
    while (a < -M_PI) { a += 2.0 * M_PI; }
    return a;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
    // yaw only; the mower is planar and the path poses carry yaw in z.
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.z * q.z + q.x * q.x);
    return std::atan2(siny_cosp, cosy_cosp);
}

geometry_msgs::msg::Quaternion quat_yaw(double yaw)
{
    geometry_msgs::msg::Quaternion q;
    q.w = std::cos(yaw / 2.0);
    q.z = std::sin(yaw / 2.0);
    return q;
}

struct Stats
{
    double max = 0.0;
    double mean = 0.0;
    double p95 = 0.0;
    std::vector<double> all;

    void add(double v) { all.push_back(std::abs(v)); max = std::max(max, std::abs(v)); }

    void finish()
    {
        if (all.empty()) { return; }
        std::sort(all.begin(), all.end());
        double sum = 0.0;
        for (double v : all) { sum += v; }
        mean = sum / static_cast<double>(all.size());
        const std::size_t idx = std::min(all.size() - 1, static_cast<std::size_t>(0.95 * all.size()));
        p95 = all[idx];
    }
};

}  // namespace

class FtcControllerHarness : public rclcpp::Node
{
public:
    using FollowPath = nav2_msgs::action::FollowPath;
    using GoalHandle = rclcpp_action::ClientGoalHandle<FollowPath>;

    FtcControllerHarness()
    : Node("ftc_controller_harness")
    {
        scenario_ = declare_parameter<std::string>("scenario", "follow");
        controller_node_ = declare_parameter<std::string>("controller_node", "/controller_server");
        controller_id_ = declare_parameter<std::string>("controller_id", "FTCPlanner");
        goal_checker_id_ = declare_parameter<std::string>("goal_checker_id", "ftc_goal_checker");
        follow_path_topic_ = declare_parameter<std::string>("follow_path_topic", "/follow_path");
        map_topic_ = declare_parameter<std::string>("map_topic", "map");
        odom_topic_ = declare_parameter<std::string>("odom_topic", "odom");
                // Absolute. nav2's controller_server publishes through nav2_util::TwistPublisher(node, "cmd_vel")
        // on the node base interface, so with the server at the root namespace the topic is /cmd_vel —
        // NOT /controller_server/cmd_vel. Guessing the wrong one is silent: the plant never moves, the
        // control point runs ahead of it, and FTC's own deviation stop fires. The cmd_vel_messages counter
        // in the report is what makes that failure visible instead of mysterious.
        cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
        state_topic_ = declare_parameter<std::string>("state_topic", "/FTCPlanner/ftc_state");
        global_frame_ = declare_parameter<std::string>("global_frame", "map");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
        max_time_ = declare_parameter<double>("max_time", 60.0);
        plant_rate_ = declare_parameter<double>("plant_rate", 50.0);
        obstacle_x_ = declare_parameter<double>("obstacle_x", 2.0);
        shove_at_ = declare_parameter<double>("shove_at", 3.0);
        shove_y_ = declare_parameter<double>("shove_y", 1.5);
        start_at_goal_ = declare_parameter<bool>("start_at_goal", false);

        // FTC's own thresholds, mirrored from the harness yaml so the report can name them next to the
        // numbers it judges. They are NOT used to drive the controller — the yaml does that.
        thr_follow_ = declare_parameter<double>("ftc_max_follow_distance", 0.5);
        thr_goal_dist_ = declare_parameter<double>("ftc_max_goal_distance_error", 0.2);
        thr_goal_ang_ = declare_parameter<double>("ftc_max_goal_angle_error", 20.0);
        thr_timeout_ = declare_parameter<double>("ftc_goal_timeout", 20.0);

        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic_, rclcpp::QoS(1).transient_local());
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        state_sub_ = create_subscription<std_msgs::msg::String>(
            state_topic_, rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::String::SharedPtr m) { ftc_state_ = m->data; });
        // geometry_msgs::msg::Twist, not TwistStamped. nav2 1.3.14's controller_server publishes through
        // nav2_util::TwistPublisher, whose publish(TwistStamped) overload converts and publishes the
        // legacy Twist — `ros2 topic info /cmd_vel` reports Type: geometry_msgs/msg/Twist. Subscribing
        // with the wrong type matches nothing and is silent; the cmd_vel_messages counter caught it.
        cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_topic_, 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr m) {
                last_cmd_ = *m;
                last_cmd_time_ = now();
                cmd_msgs_++;
            });

        // The lifecycle bring-up makes blocking service calls from inside a timer callback. In rclcpp a
        // callback group is mutually exclusive by default, so a response callback cannot run while the
        // timer callback is running — the node deadlocks against its own default group. The clients get a
        // Reentrant group of their own.
        client_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        action_client_ = rclcpp_action::create_client<FollowPath>(this, follow_path_topic_, client_group_);
        change_state_client_ = create_client<lifecycle_msgs::srv::ChangeState>(
            controller_node_ + "/change_state", rclcpp::ServicesQoS(), client_group_);
        get_state_client_ = create_client<lifecycle_msgs::srv::GetState>(
            controller_node_ + "/get_state", rclcpp::ServicesQoS(), client_group_);

        RCLCPP_INFO(get_logger(), "harness: up. scenario=%s", scenario_.c_str());
        start_ = now();
        last_cmd_time_ = now();
        timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / plant_rate_)),
            std::bind(&FtcControllerHarness::tick, this));
        startup_thread_ = std::thread([this] { startup(); });
        startup_thread_.detach();
    }

    std::string verdict() const { return verdict_; }

private:
    // ---------- scenario setup ----------
    nav_msgs::msg::Path build_path()
    {
        nav_msgs::msg::Path path;
        path.header.frame_id = global_frame_;
        path.header.stamp = now();

        auto push = [&](double x, double y, double yaw) {
            geometry_msgs::msg::PoseStamped p;
            p.header = path.header;
            p.pose.position.x = x;
            p.pose.position.y = y;
            p.pose.orientation = quat_yaw(yaw);
            path.poses.push_back(p);
        };

        if (scenario_ == "short_path") {
            push(0.5, 0.0, 0.0);
            push(1.0, 0.0, 0.0);
            return path;
        }

        const double yaw90 = M_PI / 2.0;
        for (double x = 0.5; x <= 4.0 + 1e-9; x += 0.25) { push(x, 0.0, 0.0); }
        for (int i = 1; i <= 4; ++i) {
            push(4.0, 0.0 + 0.05 * i, yaw90 * i / 4.0);
        }
        for (double y = 0.25; y <= 2.0 + 1e-9; y += 0.25) { push(4.0, y, yaw90); }

        if (start_at_goal_) {
            // Park the plant on the END pose with the wrong heading. A pose-difference checker calls
            // that "reached" on the first cycle; FTC's state machine does not.
            const auto & last = path.poses.back().pose;
            px_ = last.position.x;
            py_ = last.position.y;
            pyaw_ = 0.0;
        }
        return path;
    }

    void publish_map()
    {
        nav_msgs::msg::OccupancyGrid grid;
        grid.header.frame_id = global_frame_;
        grid.header.stamp = now();
        grid.info.resolution = 0.1;
        grid.info.width = 80;      // 8 m
        grid.info.height = 80;     // 8 m
        grid.info.origin.position.x = -2.0;
        grid.info.origin.position.y = -4.0;
        grid.data.assign(grid.info.width * grid.info.height, 0);

        if (scenario_ == "obstacle") {
            // A wall across the path, 1 m ahead of where the robot will be when it starts following.
            const int cx = static_cast<int>((obstacle_x_ - grid.info.origin.position.x) / grid.info.resolution);
            for (int row = 0; row < static_cast<int>(grid.info.height); ++row) {
                const double world_y = grid.info.origin.position.y + row * grid.info.resolution;
                if (world_y >= -1.0 && world_y <= 1.0) {
                    grid.data[row * grid.info.width + cx] = 100;
                }
            }
        }
        map_pub_->publish(grid);
    }

    // ---------- lifecycle ----------

    bool call_change_state(std::uint8_t transition)
    {
        if (!change_state_client_->wait_for_service(std::chrono::seconds(5))) {
            RCLCPP_ERROR(get_logger(), "no change_state service under %s", controller_node_.c_str());
            return false;
        }
        auto req = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
        req->transition.id = transition;
        auto res = change_state_client_->async_send_request(req).get();
        return res->success;
    }

    std::uint8_t get_state()
    {
        if (!get_state_client_->wait_for_service(std::chrono::seconds(5))) {
            return lifecycle_msgs::msg::State::PRIMARY_STATE_UNKNOWN;
        }
        auto res = get_state_client_->async_send_request(
            std::make_shared<lifecycle_msgs::srv::GetState::Request>()).get();
        return res->current_state.id;
    }

    bool bring_up_controller()
    {
        if (get_state() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
            if (!call_change_state(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE)) {
                return false;
            }
        }
        if (get_state() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
            if (!call_change_state(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE)) {
                return false;
            }
        }
        return get_state() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    }

    // ---------- plant + tracking ----------

    void publish_plant_state()
    {
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = global_frame_;
        odom.child_frame_id = base_frame_;
        odom.header.stamp = now();
        odom.pose.pose.position.x = px_;
        odom.pose.pose.position.y = py_;
        odom.pose.pose.orientation = quat_yaw(pyaw_);
        odom.twist.twist = last_applied_;
        odom_pub_->publish(odom);

        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = now();
        tf_msg.header.frame_id = global_frame_;
        tf_msg.child_frame_id = base_frame_;
        tf_msg.transform.translation.x = px_;
        tf_msg.transform.translation.y = py_;
        tf_msg.transform.rotation = quat_yaw(pyaw_);
        tf_broadcaster_->sendTransform(tf_msg);
    }

    /// Distance from the plant to the path polyline, and the heading of the nearest path pose.
    void track()
    {
        if (path_.poses.empty()) { return; }
        double best = std::numeric_limits<double>::max();
        std::size_t best_idx = 0;
        for (std::size_t i = 0; i + 1 < path_.poses.size(); ++i) {
            const auto & a = path_.poses[i].pose.position;
            const auto & b = path_.poses[i + 1].pose.position;
            const double abx = b.x - a.x, aby = b.y - a.y;
            const double len2 = abx * abx + aby * aby;
            double t = 0.0;
            if (len2 > 0.0) {
                t = ((px_ - a.x) * abx + (py_ - a.y) * aby) / len2;
                t = std::clamp(t, 0.0, 1.0);
            }
            const double dx = px_ - (a.x + t * abx);
            const double dy = py_ - (a.y + t * aby);
            const double d = std::hypot(dx, dy);
            if (d < best) { best = d; best_idx = i; }
        }
        cross_track_.add(best);
        const double path_yaw = yaw_of(path_.poses[best_idx].pose.orientation);
        heading_err_.add(wrap_pi(pyaw_ - path_yaw) * 180.0 / M_PI);
        samples_++;
    }

    void tick()
    {
        const double dt = 1.0 / plant_rate_;

        // plant integration
        geometry_msgs::msg::Twist cmd;
        if ((now() - last_cmd_time_).seconds() < 0.5) {
            cmd = last_cmd_;
        }
        if (scenario_ == "deviation" && !shoved_ && (now() - start_).seconds() > shove_at_) {
            py_ += shove_y_;
            shoved_ = true;
            RCLCPP_WARN(get_logger(), "harness: plant shoved to y=%.2f (past max_follow_distance %.2f)",
                py_, thr_follow_);
        }
        px_ += cmd.linear.x * dt * std::cos(pyaw_);
        py_ += cmd.linear.x * dt * std::sin(pyaw_);
        pyaw_ += cmd.angular.z * dt;
        pyaw_ = wrap_pi(pyaw_);
        last_applied_ = cmd;

        publish_plant_state();
        if (!done_ && map_ticks_ % 25 == 0) {
            publish_map();
        }
        map_ticks_++;
        track();

        if ((now() - start_).seconds() > max_time_) {
            RCLCPP_ERROR(get_logger(), "harness: %.0fs window elapsed with no action result", max_time_);
            verdict_ = "FAIL";
            fail_reason_ = "no FollowPath result within the window (the controller never terminated and never refused)";
            finish();
        }
    }

    void send_goal()
    {
        if (!action_client_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(get_logger(), "no follow_path action under %s", controller_node_.c_str());
            verdict_ = "FAIL";
            fail_reason_ = "follow_path action server never appeared";
            finish();
            return;
        }
        auto opts = rclcpp_action::Client<FollowPath>::SendGoalOptions();
        opts.result_callback = [this](const GoalHandle::WrappedResult & r) {
            on_result(r);
        };
        auto goal = FollowPath::Goal();
        goal.path = path_;
        goal.controller_id = controller_id_;
        goal.goal_checker_id = goal_checker_id_;
        goal.progress_checker_id = "";
        action_client_->async_send_goal(goal, opts);
        RCLCPP_INFO(get_logger(), "harness: FollowPath sent. controller_id='%s' goal_checker_id='%s' poses=%zu",
            goal.controller_id.c_str(), goal.goal_checker_id.c_str(), path_.poses.size());
    }

    void on_result(const GoalHandle::WrappedResult & r)
    {
        if (done_) { return; }
        done_ = true;
        result_code_ = static_cast<int>(r.result->error_code);
        result_msg_ = r.result->error_msg;
        switch (r.result->error_code) {
            case FollowPath::Result::NONE: result_name_ = "SUCCEEDED"; break;
            case FollowPath::Result::NO_VALID_CONTROL: result_name_ = "NO_VALID_CONTROL"; break;
            case FollowPath::Result::FAILED_TO_MAKE_PROGRESS: result_name_ = "FAILED_TO_MAKE_PROGRESS"; break;
            case FollowPath::Result::INVALID_PATH: result_name_ = "INVALID_PATH"; break;
            case FollowPath::Result::INVALID_CONTROLLER: result_name_ = "INVALID_CONTROLLER"; break;
            case FollowPath::Result::PATIENCE_EXCEEDED: result_name_ = "PATIENCE_EXCEEDED"; break;
            case FollowPath::Result::TF_ERROR: result_name_ = "TF_ERROR"; break;
            case FollowPath::Result::CONTROLLER_TIMED_OUT: result_name_ = "CONTROLLER_TIMED_OUT"; break;
            default: result_name_ = "UNKNOWN(" + std::to_string(result_code_) + ")"; break;
        }
        RCLCPP_INFO(get_logger(), "harness: FollowPath result: %s (%s)",
            result_name_.c_str(), result_msg_.c_str());
        // Let the last state publication land, then report.
        finish();
    }

    /// Startup runs on its own thread. The lifecycle bring-up is a sequence of blocking service calls,
    /// and Costmap2DROS::on_activate blocks up to its transform_tolerance waiting for map->base. On the
    /// timer callback that meant TF was published exactly once and then went stale, and activation timed
    /// out. Off the timer, the timer keeps publishing TF at plant_rate while the bring-up waits.
    void startup()
    {
        publish_map();
        RCLCPP_INFO(get_logger(), "harness: map published on %s (%dx%d at %.2f m/px)",
            map_topic_.c_str(), 80, 80, 0.1);
        // Let TF/odom flow for a second before the costmap is asked to activate.
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        if (!bring_up_controller()) {
            RCLCPP_ERROR(get_logger(), "controller_server did not reach ACTIVE");
            verdict_ = "FAIL";
            fail_reason_ = "controller_server did not reach ACTIVE (plugin load or costmap config failed)";
            finish();
            return;
        }
        path_ = build_path();
        started_ = true;
        send_goal();
    }

    // ---------- verdict ----------

    void finish()
    {
        if (reported_) { return; }
        reported_ = true;
        cross_track_.finish();
        heading_err_.finish();

        const bool refused = (result_name_ == "NO_VALID_CONTROL" ||
                              result_name_ == "FAILED_TO_MAKE_PROGRESS" ||
                              result_name_ == "INVALID_PATH" ||
                              result_name_ == "PATIENCE_EXCEEDED");

        printf("\n==== FTC controller harness ====\n");
        printf("scenario=%s controller_id=%s goal_checker_id=%s\n",
            scenario_.c_str(), controller_id_.c_str(), goal_checker_id_.c_str());
        printf("path_poses=%zu plant_samples=%zu wall_time_s=%.1f\n",
            path_.poses.size(), samples_, (now() - start_).seconds());
        // If this is zero the plant never heard the controller, and every number below is meaningless.
        printf("cmd_vel_messages=%zu on %s\n", cmd_msgs_, cmd_vel_topic_.c_str());
        printf("follow_path_result=%s error_msg=%s\n", result_name_.c_str(), result_msg_.c_str());
        printf("ftc_state_last_seen=%s\n", ftc_state_.c_str());
        printf("tracked cross_track_m: max=%.3f p95=%.3f mean=%.3f\n",
            cross_track_.max, cross_track_.p95, cross_track_.mean);
        printf("tracked heading_deg:   max=%.2f p95=%.2f mean=%.2f\n",
            heading_err_.max, heading_err_.p95, heading_err_.mean);
        printf("ftc thresholds under test: max_follow_distance=%.2f max_goal_distance_error=%.2f "
            "max_goal_angle_error=%.1f goal_timeout=%.1f\n",
            thr_follow_, thr_goal_dist_, thr_goal_ang_, thr_timeout_);

        if (scenario_ == "follow") {
            if (result_name_ != "SUCCEEDED") {
                verdict_ = "FAIL";
                fail_reason_ = "nominal path did not succeed: " + result_name_;
            } else if (cross_track_.max > thr_follow_) {
                verdict_ = "FAIL";
                fail_reason_ = "cross-track exceeded max_follow_distance without FTC refusing";
            } else if (ftc_state_.find("state=FINISHED") == std::string::npos ||
                       ftc_state_.find("crashed=1") != std::string::npos) {
                verdict_ = "FAIL";
                fail_reason_ = "action succeeded but FTC did not report FINISHED && !crashed";
            } else {
                verdict_ = "PASS";
            }
        } else if (scenario_ == "obstacle" || scenario_ == "deviation") {
            if (!refused) {
                verdict_ = "FAIL";
                fail_reason_ = "broken input was NOT refused (result=" + result_name_ + ")";
            } else {
                verdict_ = "PASS";
            }
        } else if (scenario_ == "stock_checker") {
            // The stock checker ends the action on pose alone. If FTC was still mid-rotation when it did,
            // the custom checker is doing real work.
            const bool ftc_still_running = ftc_state_.find("state=FINISHED") == std::string::npos;
            if (result_name_ == "SUCCEEDED" && ftc_still_running) {
                verdict_ = "PASS";
            } else {
                verdict_ = "INCONCLUSIVE";
                fail_reason_ = "stock checker did not end early (result=" + result_name_ +
                    ", ftc_state=" + ftc_state_ + ")";
            }
        } else if (scenario_ == "short_path") {
            verdict_ = "REPORTED";
        }

        printf("VERDICT: %s\n", verdict_.c_str());
        if (!fail_reason_.empty()) {
            printf("REASON: %s\n", fail_reason_.c_str());
        }
        if (scenario_ == "obstacle" || scenario_ == "deviation") {
            printf("REFUSAL: %s\n", refused ? "yes — the harness saw the controller refuse" : "no");
        }
        fflush(stdout);
        rclcpp::shutdown();
    }

    // ---------- state ----------
    std::string scenario_, controller_node_, controller_id_, goal_checker_id_;
    std::string map_topic_, odom_topic_, cmd_vel_topic_, state_topic_, follow_path_topic_, global_frame_, base_frame_;
    double max_time_{60.0}, plant_rate_{50.0}, obstacle_x_{2.0}, shove_at_{3.0}, shove_y_{1.5};
    bool start_at_goal_{false};
    double thr_follow_{0.5}, thr_goal_dist_{0.2}, thr_goal_ang_{20.0}, thr_timeout_{20.0};

    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp_action::Client<FollowPath>::SharedPtr action_client_;
    rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr change_state_client_;
    rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr get_state_client_;
    rclcpp::CallbackGroup::SharedPtr client_group_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::thread startup_thread_;

    nav_msgs::msg::Path path_;
    double px_{0.0}, py_{0.0}, pyaw_{0.0};
    geometry_msgs::msg::Twist last_cmd_, last_applied_;
    // Initialised from the node clock, never from a bare rclcpp::Time(...): a Time built without the
    // node's clock can carry a different time source and rclcpp throws on mixing them in arithmetic.
    rclcpp::Time start_;
    rclcpp::Time last_cmd_time_;

    Stats cross_track_, heading_err_;
    std::size_t samples_{0}, map_ticks_{0}, cmd_msgs_{0};
    std::string ftc_state_;
    std::string result_name_ = "NONE_YET";
    std::string verdict_ = "PENDING", fail_reason_;
    int result_code_{0};
    std::string result_msg_;
    bool started_{false}, done_{false}, reported_{false}, shoved_{false};
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FtcControllerHarness>();
    // Multi-threaded on purpose: the harness makes blocking service calls (lifecycle configure/activate,
    // get_state) from inside a timer callback. On a single-threaded executor the response can never be
    // delivered while the callback is running, and the node deadlocks against itself.
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    const std::string verdict = node->verdict();
    rclcpp::shutdown();
    if (verdict == "PASS" || verdict == "REPORTED") {
        return 0;
    }
    return 1;
}
