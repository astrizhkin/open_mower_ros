// mower_logic navigation adapter — ROS 2 (ament) port, task-278.
//
// WHAT THIS REPLACES, AND WHY IT EXISTS AT ALL
//   The ROS 1 node held two actionlib clients:
//     mbfClient        -> /move_base_flex/move_base   (mbf_msgs/MoveBaseAction)
//     mbfClientExePath -> /move_base_flex/exe_path    (mbf_msgs/ExePathAction)
//   Neither `actionlib` nor `mbf_msgs` is released for Jazzy (measured in the pinned dev image:
//   `ros-jazzy-actionlib-msgs` is present, `ros-jazzy-actionlib` is not; there is no mbf_msgs at
//   all). plan §12.2 rules the ROS 2 hosts IN as nav2's `controller_server` and `planner_server`,
//   and plan §12.3 maps the two old interactions onto
//     /follow_path            (nav2_msgs/action/FollowPath)          <- ExePath
//     /compute_path_to_pose   (nav2_msgs/action/ComputePathToPose)   <- the plan half of MoveBase
//   plan §12.5 rules HOW: a thin adapter, behaviour classes unchanged. That is what this file is:
//   the client layer only. Pause, trim, first-point retry, skip, the checkpoint and the
//   "do not trust SUCCEEDED, trust the progress index" completion test all stay in the behaviour
//   classes exactly where they were.
//
//   `MoveBase` has no single ROS 2 equivalent — that is why DriveToPoseClient below is the
//   two-step (plan §12.3: "compute_path_to_pose then follow_path, one helper"). It is not an
//   invented action type: both halves are released nav2 actions that the launch tree already
//   starts and already remaps to these root names.
//
// WHAT THE ADAPTER DELIBERATELY KEEPS FROM THE OLD SHAPE
//   The state enum below is the actionlib state set the behaviour switch statements were written
//   against, so those statements read the same after the port. `getState()` is polled from the
//   behaviour loop exactly as before; nothing about the control flow became callback-driven.
//
// WHAT DID NOT COME ACROSS (product-visible, restated in the package README)
//   * ExePathGoal carried `angle_tolerance`, `dist_tolerance`, `tolerance_from_action`. FollowPath
//     carries none: in nav2 1.3.14 the tolerances belong to the goal checker configured on the
//     controller host. plan §11.1 already established those three fields were INERT on the ROS 1
//     line (the FTC plugin never read them), so dropping them changes no reached behaviour; the
//     values now live in src/open_mower/params/mower_ftc_local_planner.yaml.
//   * FollowPath also offers `goal_checker_id` / `progress_checker_id` per goal. `progress_checker_id`
//     is left empty (the host registers ONE neutralised progress checker — nav2_controller_server.yaml).
//     `goal_checker_id` is NOT left empty: an empty id makes the host fall back to its
//     `current_goal_checker` parameter, which the product config deliberately does not set, and the
//     goal aborts at the host ("FollowPath called with goal_checker name  in parameter
//     'current_goal_checker'"). That was the client-side half of the task-160 mapping that never
//     landed — fixed in task-87; the carrier is set per goal by goalCheckerIdForController below.

#ifndef MOWER_LOGIC_NAV_ADAPTERS_H
#define MOWER_LOGIC_NAV_ADAPTERS_H

#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <string>

namespace mower_logic {

// The actionlib state names the behaviour classes switch on. Names and set are kept so the
// behaviour code reads the same; the mapping from nav2 is in mapStatus() below.
enum class NavState {
  PENDING,
  ACTIVE,
  RECALLED,
  REJECTED,
  PREEMPTED,
  ABORTED,
  SUCCEEDED,
  LOST,
};

inline const char* navStateName(NavState s) {
  switch (s) {
    case NavState::PENDING:
      return "PENDING";
    case NavState::ACTIVE:
      return "ACTIVE";
    case NavState::RECALLED:
      return "RECALLED";
    case NavState::REJECTED:
      return "REJECTED";
    case NavState::PREEMPTED:
      return "PREEMPTED";
    case NavState::ABORTED:
      return "ABORTED";
    case NavState::SUCCEEDED:
      return "SUCCEEDED";
    case NavState::LOST:
      return "LOST";
  }
  return "UNKNOWN";
}

// The reference streamed actionlib's state object directly. Rather than rewrite every log site,
// NavState streams through navStateName() — one definition, and a new log site cannot get it wrong.
inline std::ostream& operator<<(std::ostream& os, NavState s) {
  return os << navStateName(s);
}

// Bounded wait on a future, in slices, so a shutdown that arrives while a goal is being sent
// returns instead of hanging: task-275 mechanism A is "a node resumes after the context was
// invalidated and keeps creating entities on it". Every wait here re-checks the context.
//
// THE BOUND HERE IS DELIBERATE, AND IT IS A DIFFERENT FAMILY FROM THE SERVICE CALLS
// (declared with task-278 review finding F1)
//   The two callers pass 10 s, and they wait for the GOAL-SEND ACK — not for the action to
//   finish. That is not the reference's shape either, but making it unbounded would move it
//   further away, not closer: the reference's actionlib `sendGoal()` does not wait at all, it
//   queues the goal and the behaviour polls `getState()` afterwards (`sendGoalAndWait()` is the
//   one exception, in DebugBehavior). rclcpp_action hands back a future for the acceptance, so
//   this port waits for the acceptance in order to set the same NavState the poll would have
//   set. A bound on a local handshake is a different quantity from a bound on a computation:
//   `slic3r_coverage_planner/plan_path` can legitimately take minutes on a real area, which is
//   why service_call.h has no bound at all, while an ack that has not arrived in 10 s means the
//   server is not answering and the behaviour should go LOST rather than block the state machine.
//   The value is not measured against a live controller_server — that is named as unverified.
template <typename FutureT>
static bool waitFuture(FutureT& future, std::chrono::nanoseconds total, const rclcpp::Context::SharedPtr& context) {
  auto deadline = std::chrono::steady_clock::now() + total;
  while (std::chrono::steady_clock::now() < deadline) {
    if (!context || !context->is_valid()) {
      return false;
    }
    if (future.wait_for(std::chrono::milliseconds(100)) == std::future_status::ready) {
      return true;
    }
  }
  return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
}

// What DockingBehavior::waitRunningGoal polls, whichever adapter it was given. The ROS 1 code
// templated that helper on the action type; the two ROS 2 halves are different action types, so the
// helper polls the shared shape instead.
class PollableNav {
 public:
  virtual ~PollableNav() = default;
  virtual NavState getState() = 0;
  virtual void cancelAllGoals() = 0;
};

// The MoveBase goal shape the behaviour classes build: a target pose and a controller name.
// (No checker field: the completion checker belongs to the CONTROLLER and is derived once, in
// FollowPathClient::sendGoal — see goalCheckerIdForController.)
struct DriveToPoseGoal {
  geometry_msgs::msg::PoseStamped target_pose;
  std::string controller;
};

// task-87 — the client-side half of the task-160 per-goal mapping (plan §12.3).
//
// WHY THE GOAL CARRIES THE CHECKER. nav2 1.3.14 controller_server resolves the FollowPath
// completion predicate from the GOAL's `goal_checker_id`, and only falls back to the node
// parameter `current_goal_checker` when the goal leaves it empty. The product host
// (src/open_mower/params/nav2_controller_server.yaml) deliberately registers TWO checker
// instances and sets NO `current_goal_checker`, so an empty goal id aborts the goal at the host
// ("FollowPath called with goal_checker name  in parameter 'current_goal_checker', which does
// not exist") — the failure the task-84 mowing bench caught and that sat untriaged in sim logs
// since Dec-07. plan §12.3 names the per-goal carrier as the mechanism ("that is the native
// carrier §11.1 promised"); the FTC harness proves it live on the pinned image
// (src/lib/ftc_local_planner/test/ftc_controller_harness_node.cpp sets exactly this field).
//
// WHY KEYED ON THE CONTROLLER, NOT ON THE BEHAVIOUR NAME. An FTCGoalChecker reads the completion
// state of ONE FTC controller instance — its `controller_name` parameter, see
// ftc_local_planner/src/ftc_goal_checker.cpp initialize() -> CompletionRegistry::find — so a
// goal's checker must be the instance bound to the controller that RUNS that goal. The host
// bindings (nav2_controller_server.yaml): mower_goal_checker -> FTCPlanner, docking_goal_checker
// -> DockingFTCPlanner. The task-160 behaviour mapping falls out of that pairing: mowing/debug
// goals and the docking APPROACH legs run on FTCPlanner and take mower_goal_checker; the
// straight-in dock hop (DockingBehavior::dock_straight) and undocking take docking_goal_checker.
// Deriving from `controller_id` at construction makes a checker/controller mismatch
// unconstructable here; a per-behaviour literal could name a checker bound to the other
// controller and be judged by a predicate that never observes the running controller.
//
// An unknown (or empty) controller id maps to an empty checker id: the goal then hits the
// host's loud resolution error instead of a guessed checker — the loud abort stays the honest
// failure mode, and sendGoal() names it client-side first.
inline std::string goalCheckerIdForController(const std::string& controller_id) {
  if (controller_id == "FTCPlanner") {
    return "mower_goal_checker";
  }
  if (controller_id == "DockingFTCPlanner") {
    return "docking_goal_checker";
  }
  return std::string();
}

/**
 * The ExePath replacement: send a path to controller_server's FollowPath and poll it.
 */
class FollowPathClient : public PollableNav {
 public:
  using ActionT = nav2_msgs::action::FollowPath;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

  FollowPathClient(rclcpp::Node::SharedPtr node, const std::string& action_name)
      : node_(std::move(node)),
        client_(rclcpp_action::create_client<ActionT>(node_, action_name)),
        context_(node_->get_node_base_interface()->get_context()),
        action_name_(action_name) {}

  bool waitServer(std::chrono::nanoseconds timeout) {
    return client_->wait_for_action_server(timeout);
  }

  const std::string& actionName() const {
    return action_name_;
  }

  // The shape the behaviour classes build (an ExePath-shaped goal struct). An explicit
  // goal_checker_id on the struct wins (that is how the FTC harness and any future caller
  // selects); empty means "derive it from controller_id" — the task-160 pairing.
  void sendGoal(const ActionT::Goal& goal) {
    sendGoal(goal.path, goal.controller_id, goal.goal_checker_id);
  }

  void sendGoal(const nav_msgs::msg::Path& path, const std::string& controller_id) {
    sendGoal(path, controller_id, std::string());
  }

  void sendGoal(const nav_msgs::msg::Path& path, const std::string& controller_id,
                const std::string& goal_checker_id) {
    std::lock_guard<std::mutex> lk(mutex_);
    result_.reset();
    goal_handle_.reset();
    sent_ = false;
    rejected_ = false;

    if (!context_ || !context_->is_valid()) {
      state_ = NavState::LOST;
      return;
    }

    ActionT::Goal goal;
    goal.path = path;
    goal.controller_id = controller_id;
    goal.goal_checker_id = goal_checker_id.empty() ? goalCheckerIdForController(controller_id) : goal_checker_id;
    if (goal.goal_checker_id.empty()) {
      RCLCPP_WARN(node_->get_logger(),
                  "[mower_logic] %s: no goal_checker_id for controller_id '%s' — the host will abort this goal "
                  "unless its current_goal_checker parameter resolves (the product config sets none).",
                  action_name_.c_str(), controller_id.c_str());
    }

    auto options = rclcpp_action::Client<ActionT>::SendGoalOptions();
    auto send_future = client_->async_send_goal(goal, options);
    if (!waitFuture(send_future, std::chrono::seconds(10), context_)) {
      RCLCPP_WARN(node_->get_logger(), "[mower_logic] %s: goal send interrupted (context invalid or timeout)",
                  action_name_.c_str());
      state_ = NavState::LOST;
      return;
    }
    auto handle = send_future.get();
    if (!handle) {
      rejected_ = true;
      state_ = NavState::REJECTED;
      RCLCPP_WARN(node_->get_logger(), "[mower_logic] %s: goal rejected", action_name_.c_str());
      return;
    }
    goal_handle_ = handle;
    sent_ = true;
    state_ = NavState::PENDING;
    result_future_ = client_->async_get_result(goal_handle_);
  }

  // actionlib's SimpleActionClient::sendGoalAndWait() has no rclcpp_action equivalent. The one
  // behaviour that used it (DebugBehavior) sends and then blocks until the goal is terminal; this
  // does the same, bounded, and returns LOST if the context goes away under it.
  NavState sendGoalAndWait(const ActionT::Goal& goal) {
    sendGoal(goal.path, goal.controller_id, goal.goal_checker_id);
    return waitTerminal();
  }

  NavState waitTerminal() {
    while (context_ && context_->is_valid()) {
      const NavState s = getState();
      if (s != NavState::PENDING && s != NavState::ACTIVE) {
        return s;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return NavState::LOST;
  }

  NavState getState() override {
    std::lock_guard<std::mutex> lk(mutex_);
    if (rejected_) {
      return NavState::REJECTED;
    }
    if (!sent_) {
      return state_;
    }
    if (result_future_.valid()) {
      auto status = result_future_.wait_for(std::chrono::milliseconds(0));
      if (status == std::future_status::ready) {
        auto wrapped = result_future_.get();
        result_ = wrapped.result;
        // nav2 completes the goal with an error_code rather than aborting it, so "the action
        // finished" is not "the action worked". MBF reported ABORTED; keep that.
        if (result_ && result_->error_code == 0) {
          state_ = NavState::SUCCEEDED;
        } else {
          state_ = NavState::ABORTED;
          RCLCPP_WARN(node_->get_logger(), "[mower_logic] %s: finished with error_code %u (%s)", action_name_.c_str(),
                      result_ ? result_->error_code : 0xFFFF, result_ ? result_->error_msg.c_str() : "no result");
        }
        sent_ = false;
        return state_;
      }
    }
    if (goal_handle_) {
      // Jazzy's ClientGoalHandle exposes get_status(), which returns the
      // action_msgs::msg::GoalStatus STATUS_* value as an int8_t. There is no is_active().
      const int8_t status = goal_handle_->get_status();
      if (status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
          status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
          status == action_msgs::msg::GoalStatus::STATUS_CANCELING) {
        return NavState::ACTIVE;
      }
      return mapStatus(status);
    }
    return state_;
  }

  void cancelGoal() {
    std::lock_guard<std::mutex> lk(mutex_);
    if (!context_ || !context_->is_valid()) {
      return;
    }
    if (goal_handle_) {
      client_->async_cancel_goal(goal_handle_);
    }
  }

  void cancelAllGoals() override {
    // Jazzy has no "cancel every goal" overload: async_cancel_goal() takes the handle. This
    // adapter tracks at most one goal at a time, which is what the behaviours send, so
    // cancelling the tracked goal IS "cancel all" here.
    std::lock_guard<std::mutex> lk(mutex_);
    if (!context_ || !context_->is_valid()) {
      return;
    }
    if (goal_handle_) {
      client_->async_cancel_goal(goal_handle_);
    }
  }

  // Release order on every shutdown path: this object holds an action client, which must go
  // before the node it was created on.
  void shutdown() {
    std::lock_guard<std::mutex> lk(mutex_);
    result_future_ = std::shared_future<typename GoalHandle::WrappedResult>();
    goal_handle_.reset();
    client_.reset();
  }

 private:
  // action_msgs::msg::GoalStatus defines seven STATUS_* values (UNKNOWN, ACCEPTED, EXECUTING,
  // CANCELING, SUCCEEDED, CANCELED, ABORTED). REJECTED is not one of them: a rejected goal never
  // produces a handle, which is why sendGoal() sets REJECTED from the send response instead.
  static NavState mapStatus(int8_t status) {
    switch (status) {
      case action_msgs::msg::GoalStatus::STATUS_ACCEPTED:
      case action_msgs::msg::GoalStatus::STATUS_EXECUTING:
      case action_msgs::msg::GoalStatus::STATUS_CANCELING:
        return NavState::ACTIVE;
      case action_msgs::msg::GoalStatus::STATUS_CANCELED:
        return NavState::PREEMPTED;
      case action_msgs::msg::GoalStatus::STATUS_ABORTED:
        return NavState::ABORTED;
      case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED:
        return NavState::SUCCEEDED;
      case action_msgs::msg::GoalStatus::STATUS_UNKNOWN:
      default:
        return NavState::LOST;
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<ActionT>::SharedPtr client_;
  rclcpp::Context::SharedPtr context_;
  std::string action_name_;

  std::mutex mutex_;
  typename GoalHandle::SharedPtr goal_handle_;
  std::shared_future<typename GoalHandle::WrappedResult> result_future_;
  typename ActionT::Result::SharedPtr result_;
  bool sent_{false};
  bool rejected_{false};
  NavState state_{NavState::LOST};
};

/**
 * task-101 — restore the ROS 1 plan-orientation contract before handing a planned path to the
 * controller.
 *
 * THE DEAD EDGE THIS CLOSES (measured on the bench, prod image e9666d0, acceptance/T101/raw/):
 * nav2's GridBased plugin (NavFn) returns path poses with IDENTITY orientations — measured
 * 128/128 and 127/127 pose.orientation = (0,0,0,1) on live /compute_path_to_pose results. The
 * FTCPlanner consumes pose orientations structurally: PRE_ROTATE aligns the robot to
 * plan[0].pose.orientation (so it finishes instantly, "PRE_ROTATE finished" 5 ms after setPlan,
 * on every boot), and the interpolated control-point orientation drives angle_error. With identity
 * orientations the robot is never aligned to the route: on the FIRST POINT the route runs away
 * from the robot's facing, the dead-reckoned control point lands BEHIND the robot
 * (debug_pid lon_err = -0.612 while the robot never moves), forward_only clamps lin_speed to 0
 * (nav_vel: 55 msgs, lin nonzero 0), the control point keeps advancing at speed_slow/fast
 * regardless, and max_follow_distance (1.0 m) is crossed ~2.0 s after FOLLOWING ("Robot is far
 * away from global plan. distance (1.2039) > max_follow_distance (1.0)" — 17x per attempt burst).
 * Zero linear command out, zero motion in, on the whole command->sim->odom chain.
 *
 * WHY HERE AND NOT IN THE PLANNER OR THE PLUGIN. The ROS 1 producer of these paths was
 * move_base_flex's global_planner/GlobalPlanner, and the product configured it with
 * orientation_mode: 1 = FORWARD (src/open_mower/params/global_planner_params.yaml on the ROS 1
 * line: every pose except the last gets the path-forward yaw, the last keeps the goal pose's own
 * orientation). FTCPlanner was written against THAT contract (see its own test config: plan poses
 * carry yaw). The ROS 2 port swapped the producer to nav2's GridBased (NavFn) — which has NO
 * orientation support and leaves every pose identity, measured here — and global_planner_params.yaml
 * was not carried across; nothing else in the tree fills them. The adapter is the seam where the
 * ROS 1 MoveBase plan->control handoff lived (plan §12.3), so restoring the producer-side contract
 * here is the ROS 1 parity fix: fillPathOrientations() below IS orientation_mode FORWARD. Every
 * DriveToPose caller (FIRST POINT, inter-segment moves, docking legs) gets the same shaped path
 * the plugin expects, and neither the nav2 plugin (vendored host) nor the vendored planner has to
 * change.
 *
 * ALTERNATIVES CONSIDERED AND REJECTED. (a) CONSUMER-SIDE DERIVE inside ftc_local_planner
 * (derive yaw from consecutive control points when plan orientations are identity): rejected —
 * it edits the vendored plugin, breaks byte-parity with the ROS 1 FTC that reviewers diff against,
 * and the plugin's own harness proves it was built to CONSUME filled paths, not to repair them.
 * (b) nav2 map-filter PathOrientationSmoother on the planner plugin (nav2_params edit): rejected
 * — it silently mutates paths for EVERY /compute_path_to_pose consumer (including debug/Dock
 * flows not going through this adapter) and its smoothing semantics differ from the ROS 1
 * segment-yaw fill this plugin's states were tuned against; also hides the contract instead of
 * restoring it at the seam. (c) FTC parameter changes (disable forward_only / raise
 * max_follow_distance): rejected — they mask the symptom (the robot still never faces the route;
 * reverse driving is not the ROS 1 behaviour) and do not produce forward FIRST POINT progress.
 *
 * WHAT IT DOES NOT TOUCH: the LAST pose keeps the orientation the behaviour put on the target
 * pose (in ROS 1 the goal pose's orientation reached POST_ROTATE the same way); paths sent
 * through FollowPathClient directly (coverage routes from the slic3r planner, which DO carry
 * orientations) are not seen by this function at all.
 */
inline void fillPathOrientations(nav_msgs::msg::Path& path) {
  auto& poses = path.poses;
  const size_t n = poses.size();
  double last_yaw = 0.0;
  for (size_t i = 0; i + 1 < n; ++i) {
    const auto& p0 = poses[i].pose.position;
    const auto& p1 = poses[i + 1].pose.position;
    const double dx = p1.x - p0.x;
    const double dy = p1.y - p0.y;
    if (dx * dx + dy * dy > 1e-12) {
      last_yaw = std::atan2(dy, dx);
    }
    // else: duplicate point — keep the previous segment's yaw rather than invent one.
    poses[i].pose.orientation.z = std::sin(last_yaw / 2.0);
    poses[i].pose.orientation.w = std::cos(last_yaw / 2.0);
    poses[i].pose.orientation.x = 0.0;
    poses[i].pose.orientation.y = 0.0;
  }
}

/**
 * The MoveBase replacement: plan to a pose, then follow that path. One helper, two nav2 actions
 * (plan §12.3). The caller sees the same send / poll / cancel shape it had with actionlib.
 */
class DriveToPoseClient : public PollableNav {
 public:
  using PlanT = nav2_msgs::action::ComputePathToPose;
  using FollowT = nav2_msgs::action::FollowPath;
  using PlanHandle = rclcpp_action::ClientGoalHandle<PlanT>;
  using FollowHandle = rclcpp_action::ClientGoalHandle<FollowT>;

  DriveToPoseClient(rclcpp::Node::SharedPtr node, const std::string& planner_action,
                    const std::string& follow_action, FollowPathClient* follow)
      : node_(std::move(node)),
        planner_client_(rclcpp_action::create_client<PlanT>(node_, planner_action)),
        follow_(follow),
        context_(node_->get_node_base_interface()->get_context()),
        planner_action_(planner_action),
        follow_action_(follow_action) {}

  bool waitServer(std::chrono::nanoseconds timeout) {
    return planner_client_->wait_for_action_server(timeout);
  }

  // The shape the behaviour classes build (a MoveBase-shaped goal struct).
  void sendGoal(const DriveToPoseGoal& goal) {
    sendGoal(goal.target_pose, goal.controller);
  }

  void sendGoal(const geometry_msgs::msg::PoseStamped& target_pose, const std::string& controller_id) {
    std::lock_guard<std::mutex> lk(mutex_);
    state_ = NavState::PENDING;
    planning_ = true;
    planned_path_.reset();

    if (!context_ || !context_->is_valid()) {
      state_ = NavState::LOST;
      planning_ = false;
      return;
    }

    PlanT::Goal goal;
    goal.goal = target_pose;
    goal.use_start = false;  // plan from the current pose, as the ROS 1 MoveBase goal did

    auto send_future = planner_client_->async_send_goal(goal);
    if (!waitFuture(send_future, std::chrono::seconds(10), context_)) {
      RCLCPP_WARN(node_->get_logger(), "[mower_logic] %s: plan goal send interrupted", planner_action_.c_str());
      state_ = NavState::LOST;
      planning_ = false;
      return;
    }
    auto handle = send_future.get();
    if (!handle) {
      state_ = NavState::REJECTED;
      planning_ = false;
      RCLCPP_WARN(node_->get_logger(), "[mower_logic] %s: plan goal rejected", planner_action_.c_str());
      return;
    }
    plan_handle_ = handle;
    plan_result_future_ = planner_client_->async_get_result(plan_handle_);

    if (!waitFuture(plan_result_future_, std::chrono::seconds(60), context_)) {
      RCLCPP_WARN(node_->get_logger(), "[mower_logic] %s: plan result interrupted", planner_action_.c_str());
      state_ = NavState::LOST;
      planning_ = false;
      return;
    }
    auto wrapped = plan_result_future_.get();
    auto result = wrapped.result;
    planning_ = false;
    if (!result || result->error_code != 0 || result->path.poses.empty()) {
      state_ = NavState::ABORTED;
      RCLCPP_WARN(node_->get_logger(), "[mower_logic] %s: no path (%u: %s)", planner_action_.c_str(),
                  result ? result->error_code : 0xFFFF, result ? result->error_msg.c_str() : "no result");
      return;
    }
    planned_path_ = result->path;
    // task-101: nav2's NavFn leaves every pose orientation identity; FTCPlanner's rotation states
    // and its angle control consume them (ROS 1 GlobalPlanner orientation_mode: 1 = FORWARD
    // filled them). Restore them here.
    fillPathOrientations(*planned_path_);
    // Second half of the old MoveBase interaction.
    follow_->sendGoal(*planned_path_, controller_id);
  }

  NavState getState() override {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (planning_) {
        return NavState::PENDING;
      }
      if (state_ != NavState::PENDING && state_ != NavState::ACTIVE) {
        return state_;
      }
    }
    return follow_->getState();
  }

  void cancelGoal() {
    follow_->cancelGoal();
  }

  void cancelAllGoals() override {
    follow_->cancelAllGoals();
  }

  void shutdown() {
    std::lock_guard<std::mutex> lk(mutex_);
    plan_result_future_ = std::shared_future<typename PlanHandle::WrappedResult>();
    plan_handle_.reset();
    planner_client_.reset();
  }

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<PlanT>::SharedPtr planner_client_;
  FollowPathClient* follow_;
  rclcpp::Context::SharedPtr context_;
  std::string planner_action_, follow_action_;

  std::mutex mutex_;
  typename PlanHandle::SharedPtr plan_handle_;
  std::shared_future<typename PlanHandle::WrappedResult> plan_result_future_;
  std::optional<nav_msgs::msg::Path> planned_path_;
  bool planning_{false};
  NavState state_{NavState::LOST};
};

}  // namespace mower_logic

#endif  // MOWER_LOGIC_NAV_ADAPTERS_H
