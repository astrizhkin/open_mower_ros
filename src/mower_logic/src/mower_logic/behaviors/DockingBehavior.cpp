// Created by Clemens Elflein on 2/21/22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// This work is licensed under a Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License.
//
// Feel free to use the design in your private/educational projects, but don't try to sell the design or products based
// on it without getting my consent first.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
//
#include "mower_logic/service_call.h"
#include "DockingBehavior.h"

#include "PerimeterDocking.h"

extern rclcpp::Client<mower_map::srv::GetDockingPointSrv>::SharedPtr dockingPointClient;
extern mower_logic::DriveToPoseClient* mbfClient;
extern mower_logic::FollowPathClient* mbfClientExePath;
extern mower_msgs::msg::Status getStatus();
extern mower_logic::MowerLogicConfig getConfig();

extern void stopMoving(std::string reason);
extern bool setGPS(bool enabled, std::string reason);

extern void registerActions(std::string prefix, const std::vector<xbot_msgs::msg::ActionInfo> &actions);

DockingBehavior DockingBehavior::INSTANCE;

DockingBehavior::DockingBehavior() {
  this->sub_state = 1;

  actions.clear();
  actions.push_back(createAction("abort_docking", "Stop Docking", 0x0360));
}

// The ROS 1 helper was templated on the action type because both halves were actionlib
// clients. The ROS 2 halves are two different action types, so the helper polls the shared
// shape (PollableNav) instead.
mower_logic::NavState DockingBehavior::sendGoalAndWait(nav2_msgs::action::FollowPath::Goal &goal) {
  // Passed as the whole Goal so an explicit goal_checker_id (if a caller ever sets one) is not
  // dropped; empty means the adapter derives it from controller_id (task-87, nav_adapters.h).
  mbfClientExePath->sendGoal(goal);
  return waitRunningGoal(*mbfClientExePath);
}

mower_logic::NavState DockingBehavior::sendGoalAndWait(mower_logic::DriveToPoseGoal &goal) {
  mbfClient->sendGoal(goal.target_pose, goal.controller);
  return waitRunningGoal(*mbfClient);
}


mower_logic::NavState DockingBehavior::waitRunningGoal(mower_logic::PollableNav &client) {
//mower_logic::NavState DockingBehavior::waitRunningGoal() {
  std::this_thread::sleep_for(std::chrono::seconds(1));
  mower_logic::NavState current_status(mower_logic::NavState::PENDING);
  rclcpp::Rate r(10);
    // wait for path execution to finish
  while (nodeContext->is_valid()) {
    current_status = client.getState();
    if (current_status == mower_logic::NavState::ACTIVE ||
        current_status == mower_logic::NavState::PENDING) {
      // path is being executed, everything seems fine.
      // check if we should pause or abort mowing
      if (aborted) {
        RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] ABORT was requested - stopping path execution.");
        client.cancelAllGoals();
        current_status = mower_logic::NavState::ABORTED;
        break;
      }
    } else {
      RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] Got status " << mower_logic::navStateName(current_status)
                                                                << " from the controller -> Stopping path execution.");
      // we're done, break out of the loop
      break;
    }
    r.sleep();
  }
  return current_status;
}

bool DockingBehavior::approach_docking_point() {
  RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] Calculating approach path");

  // Calculate a docking approaching point behind the actual docking point
  tf2::Quaternion quat;
  tf2::fromMsg(docking_pose_stamped.pose.orientation, quat);
  tf2::Matrix3x3 m(quat);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);

  // Get the approach start point
  {
    geometry_msgs::msg::PoseStamped docking_approach_point = docking_pose_stamped;
    docking_approach_point.pose.position.x -= cos(yaw) * config.docking_approach_distance;
    docking_approach_point.pose.position.y -= sin(yaw) * config.docking_approach_distance;
    mower_logic::DriveToPoseGoal moveBaseGoal;
    moveBaseGoal.target_pose = docking_approach_point;
    moveBaseGoal.controller = "FTCPlanner";
    
    RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] Executing Initial Approach");
    mower_logic::NavState current_status = sendGoalAndWait(moveBaseGoal);

    if (current_status != mower_logic::NavState::SUCCEEDED) {
      return false;
    }
  }

  {
    nav2_msgs::action::FollowPath::Goal exePathGoal;
    nav_msgs::msg::Path path;
    int dock_point_count = config.docking_approach_distance * 10.0;
    for (int i = 0; i <= dock_point_count; i++) {
      geometry_msgs::msg::PoseStamped docking_pose_stamped_front = docking_pose_stamped;
      docking_pose_stamped_front.pose.position.x -= cos(yaw) * ((dock_point_count - i) / 10.0);
      docking_pose_stamped_front.pose.position.y -= sin(yaw) * ((dock_point_count - i) / 10.0);
      path.poses.push_back(docking_pose_stamped_front);
    }

    // ExePathGoal carried angle_tolerance / dist_tolerance / tolerance_from_action. nav2
    // FollowPath has none of those fields — the goal checker configured on the
    // controller host owns the tolerances — and the FTC plugin never read them on
    // the ROS 1 line (plan §11.1). Dropped, and recorded in PORT-NOTES.md.
    exePathGoal.path = path;
    exePathGoal.controller_id = "FTCPlanner";
    RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] Executing Docking Approach");

    mower_logic::NavState current_status = sendGoalAndWait(exePathGoal);

    if (current_status != mower_logic::NavState::SUCCEEDED) {
      return false;
    }
  }

  return true;
}

bool DockingBehavior::dock_straight() {
  tf2::Quaternion quat;
  tf2::fromMsg(docking_pose_stamped.pose.orientation, quat);
  tf2::Matrix3x3 m(quat);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);

  nav2_msgs::action::FollowPath::Goal exePathGoal;

  nav_msgs::msg::Path path;

  int dock_point_count = config.docking_distance * 10.0;
  for (int i = 0; i < dock_point_count; i++) {
    geometry_msgs::msg::PoseStamped docking_pose_stamped_front = docking_pose_stamped;
    docking_pose_stamped_front.pose.position.x += cos(yaw) * (i / 10.0);
    docking_pose_stamped_front.pose.position.y += sin(yaw) * (i / 10.0);
    path.poses.push_back(docking_pose_stamped_front);
  }

  exePathGoal.path = path;
  exePathGoal.controller_id = "DockingFTCPlanner";

  mbfClientExePath->sendGoal(exePathGoal);

  bool dockingSuccess = false;
  bool waitingForResult = true;

  rclcpp::Rate r(10);

  // we can assume the last_state is current since we have a security timer
  while (waitingForResult) {
    r.sleep();

    const auto last_status = getStatus();
    auto mbfState = mbfClientExePath->getState();

    if (aborted) {
      RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] Docking aborted.");
      mbfClientExePath->cancelGoal();
      stopMoving("docking aborted");
      dockingSuccess = false;
      waitingForResult = false;
    }

    switch (mbfState) {
      case mower_logic::NavState::ACTIVE:
      case mower_logic::NavState::PENDING:
        // currently moving. Cancel as soon as we're in the station
        if (last_status.v_charge > 5.0) {
          RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] Got a voltage of " << last_status.v_charge << " V. Cancelling docking.");
          mower_logic::sleepFor(std::chrono::duration<double>(config.docking_extra_time));
          mbfClientExePath->cancelGoal();
          stopMoving("docking success waiting");
          dockingSuccess = true;
          waitingForResult = false;
        }
        break;
      case mower_logic::NavState::SUCCEEDED:
        // we stopped moving because the path has ended. check, if we have docked successfully
        RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] Docking stopped, because we reached end pose. Voltage was "
                        << last_status.v_charge << " V.");

        if (last_status.v_charge > 5.0 || !getConfig().dock_station_at_home) {
          if(!getConfig().dock_station_at_home) {
              RCLCPP_INFO(lg(), "[DockingBehavior] Finish docking as dock station is not configured");
          }
          mbfClientExePath->cancelGoal();
          dockingSuccess = true;
          stopMoving("docking success");
        }
        waitingForResult = false;
        break;
      default:
        RCLCPP_WARN_STREAM(lg(), "[DockingBehavior] Some error during path execution. Docking failed. status value was: "
                        << mower_logic::navStateName(mbfState));
        waitingForResult = false;
        stopMoving("docking bad MBF state");
        break;
    }
  }

  // to be safe if the planner sent additional commands after cancel
  stopMoving("docking safety stop");

  return dockingSuccess;
}

std::string DockingBehavior::state_name() {
  return "DOCKING";
}

Behavior *DockingBehavior::execute() {
  // Check if already docked (e.g. carried to base during emergency) and skip
  if (getStatus().v_charge > getConfig().charger_min_voltage) {
    RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] Already inside docking station, going directly to idle.");
    stopMoving("docking unnecessary");
    return &IdleBehavior::DOCKED_INSTANCE;
  }

  while (!isGPSGood) {
    RCLCPP_WARN_STREAM(lg(), "[DockingBehavior] Waiting for good GPS");
    mower_logic::sleepFor(std::chrono::duration<double>(1.0));
  }

  bool approachSuccess = approach_docking_point();

  if (!approachSuccess) {
    RCLCPP_ERROR(lg(), "[DockingBehavior] Error during docking approach.");

    retryCount++;
    if (retryCount <= config.docking_retry_count && !aborted) {
      RCLCPP_ERROR(lg(), "[DockingBehavior] Retrying docking approach");
      return &DockingBehavior::INSTANCE;
    }

    RCLCPP_ERROR(lg(), "[DockingBehavior] Giving up on docking");
    return &IdleBehavior::INSTANCE;
  }

  // Reset retryCount here would cause an infinite loop
  // reset();

  // Disable GPS
  inApproachMode = false;
  setGPS(false, "start docking");

  if (PerimeterSearchBehavior::configured(config)) return &PerimeterSearchBehavior::INSTANCE;

  bool docked = dock_straight();

  if (!docked) {
    RCLCPP_ERROR(lg(), "[DockingBehavior] Error during docking.");

    retryCount++;
    if (retryCount <= config.docking_retry_count && !aborted) {
      RCLCPP_ERROR_STREAM(lg(), "[DockingBehavior] Retrying docking. Try " << retryCount << " / " << config.docking_retry_count);
      return &UndockingBehavior::RETRY_INSTANCE;
    }

    RCLCPP_ERROR(lg(), "[DockingBehavior] Giving up on docking");
    // Reset retryCount
    reset();
    return &IdleBehavior::INSTANCE;
  }

  // Reset retryCount
  reset();

  return &IdleBehavior::DOCKED_INSTANCE;
}

void DockingBehavior::enter() {
  mower_enabled_flag = mower_enabled_flag_before_pause = paused = aborted = false;
  // start with target approach and then dock later
  inApproachMode = true;

  // Get the docking pose in map
  mower_logic::ServiceCall<mower_map::srv::GetDockingPointSrv> get_docking_point_srv;
  mower_logic::callService(*dockingPointClient, nodeContext, get_docking_point_srv);
  docking_pose_stamped.pose = get_docking_point_srv.response->docking_pose;
  docking_pose_stamped.header.frame_id = "map";
  docking_pose_stamped.header.stamp = nowT();

  update_actions();
}

void DockingBehavior::exit() {
}

void DockingBehavior::reset() {
  retryCount = 0;
}

bool DockingBehavior::needs_gps() {
  // we only need GPS if we're in approach mode
  return inApproachMode;
}

bool DockingBehavior::redirect_joystick() {
  return false;
}

uint8_t DockingBehavior::get_state() {
  return mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_AUTONOMOUS;
}

void DockingBehavior::handle_action(const std::string& action, const std::string& parameters) {
  if (action == "mower_logic:docking/abort_docking") {
    RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] got abort docking command");
    this->abort();
  }
}

void DockingBehavior::update_actions() {
  for (auto &a : actions) {
    a.enabled = true;
  }

  registerActions("mower_logic:docking", actions);
}
