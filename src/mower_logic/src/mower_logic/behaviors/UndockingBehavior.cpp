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
#include "UndockingBehavior.h"


extern rclcpp::Client<mower_map::srv::GetDockingPointSrv>::SharedPtr dockingPointClient;
extern mower_logic::FollowPathClient* mbfClientExePath;
extern xbot_msgs::msg::AbsolutePose getPose();
extern mower_msgs::msg::Status getStatus();
extern mower_logic::MowerLogicConfig getConfig();

extern void setRobotPose(geometry_msgs::msg::Pose &pose, std::string reason);
extern void stopMoving(std::string reason);
extern bool isGpsGood();
extern bool setGPS(bool enabled, std::string reason);
extern void registerActions(std::string prefix, const std::vector<xbot_msgs::msg::ActionInfo> &actions);

UndockingBehavior UndockingBehavior::INSTANCE(&MowingBehavior::INSTANCE);
UndockingBehavior UndockingBehavior::RETRY_INSTANCE(&DockingBehavior::INSTANCE);

std::string UndockingBehavior::state_name() {
  return "UNDOCKING";
}

Behavior *UndockingBehavior::execute() {
  static bool rng_seeding_required = true;

  // get robot's current pose from odometry.
  xbot_msgs::msg::AbsolutePose pose = getPose();
  tf2::Quaternion quat;
  tf2::fromMsg(pose.pose.pose.orientation, quat);
  tf2::Matrix3x3 m(quat);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);

  nav2_msgs::action::FollowPath::Goal exePathGoal;

  nav_msgs::msg::Path path;

  geometry_msgs::msg::PoseStamped docking_pose_stamped_front;
  docking_pose_stamped_front.pose = pose.pose.pose;
  docking_pose_stamped_front.header = pose.header;

  const int straight_undock_point_count = 3;  // The FTC planner requires at least 3 points to work
  double incremental_distance = config.undock_distance / straight_undock_point_count;
  for (int i = 0; i < straight_undock_point_count; i++) {
    docking_pose_stamped_front.pose.position.x -= cos(yaw) * incremental_distance;
    docking_pose_stamped_front.pose.position.y -= sin(yaw) * incremental_distance;
    path.poses.push_back(docking_pose_stamped_front);
  }

  double angle;
  if (config.undock_fixed_angle) {
    angle = config.undock_angle * M_PI / 180.0;
    RCLCPP_INFO_STREAM(lg(), "[UndockingBehavior] Fixed angle undock: " << config.undock_angle);
  } else {
    // seed based on first undock time rather than boot so should be ok even without RTC
    if (rng_seeding_required) {
      srand(nowT().seconds());
      RCLCPP_INFO_STREAM(lg(), "[UndockingBehavior] Random angle undock: Seeded rand()");
      rng_seeding_required = false;
    }
    double random_number = ((double)rand() / RAND_MAX) * 2.0 - 1.0;
    double random_angle_deg = abs(config.undock_angle) * random_number;
    RCLCPP_INFO_STREAM(lg(), "[UndockingBehavior] Random angle undock: " << random_angle_deg);
    angle = random_angle_deg * M_PI / 180.0;
  }

  const int angled_undock_point_count = 10;
  incremental_distance = config.undock_angled_distance / angled_undock_point_count;
  for (int i = 0; i < angled_undock_point_count; i++) {
    double orientation = yaw + angle * (config.undock_use_curve ? ((i + 1.0) / angled_undock_point_count) : 1);

    docking_pose_stamped_front.pose.position.x -= cos(orientation) * incremental_distance;
    docking_pose_stamped_front.pose.position.y -= sin(orientation) * incremental_distance;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, orientation);
    docking_pose_stamped_front.pose.orientation = tf2::toMsg(q);
    path.poses.push_back(docking_pose_stamped_front);
  }

  // ExePathGoal carried angle_tolerance / dist_tolerance / tolerance_from_action. nav2
  // FollowPath has none of those fields — the goal checker configured on the
  // controller host owns the tolerances — and the FTC plugin never read them on
  // the ROS 1 line (plan §11.1). Dropped, and recorded in PORT-NOTES.md.
  exePathGoal.path = path;
  exePathGoal.controller_id = "DockingFTCPlanner";

  auto result = mbfClientExePath->sendGoalAndWait(exePathGoal);

  bool success = result == mower_logic::NavState::SUCCEEDED;

  // stop the bot for now
  stopMoving("undocking safety stop");

  if (!success) {
    RCLCPP_ERROR_STREAM(lg(), "[UndockingBehavior] Error during undock. MBF/FTCPlanner state is " << result.toString());
    return &IdleBehavior::INSTANCE;
  }

  RCLCPP_INFO_STREAM(lg(), "[UndockingBehavior] Undock success. Waiting for GPS.");
  bool hasGps = waitForGPS();

  if (!hasGps) {
    RCLCPP_ERROR_STREAM(lg(), "[UndockingBehavior] Could not get GPS.");
    return &IdleBehavior::INSTANCE;
  }

  // TODO return mow area
  return nextBehavior;
}

void UndockingBehavior::enter() {
  reset();
  mower_enabled_flag_before_pause = mower_enabled_flag = paused = aborted = false;

  // Get the docking pose in map
  mower_map::srv::GetDockingPointSrv get_docking_point_srv;
  mower_logic::callService(*dockingPointClient, nodeContext, get_docking_point_srv, std::chrono::seconds(10));
  docking_pose_stamped.pose = get_docking_point_srv.response.docking_pose;
  docking_pose_stamped.header.frame_id = "map";
  docking_pose_stamped.header.stamp = nowT();

  // set the robot's position to the dock if we're actually docked
  
  if (getStatus().v_charge > getConfig().charger_min_voltage) {
    RCLCPP_INFO_STREAM(lg(), "[UndockingBehavior] Currently inside the docking station, we set the robot's pose to the docks pose.");
    setRobotPose(docking_pose_stamped.pose, "undocking init");
  }
  update_actions();
}

void UndockingBehavior::exit() {
}

void UndockingBehavior::reset() {
  gpsRequired = false;
}

bool UndockingBehavior::needs_gps() {
  return gpsRequired;
}

bool UndockingBehavior::waitForGPS() {
  gpsRequired = false;
  setGPS(true, "undocking finished");
  rclcpp::Rate odom_rate(1.0);
  while (nodeContext->is_valid() && !aborted) {
    if (isGpsGood()) {
      RCLCPP_INFO(lg(), "[UndockingBehavior] Got good gps, let's go");
      break;
    } else {
      RCLCPP_INFO_STREAM(lg(), "[UndockingBehavior] waiting for gps. current accuracy: " << getPose().position_accuracy);
      odom_rate.sleep();
    }
  }
  if (!nodeContext->is_valid() || aborted) {
    return false;
  }

  // wait additional time for odometry filters to converge
  rclcpp::Rate r(rclcpp::Duration(std::chrono::seconds(config.gps_wait_time) + std::chrono::nanoseconds(0)));
  r.sleep();

  gpsRequired = true;

  return true;
}

UndockingBehavior::UndockingBehavior(Behavior *next) {
  this->nextBehavior = next;
  this->sub_state = 2;

  actions.clear();
  actions.push_back(createAction("abort_undocking", "Stop Undocking", 0x0380));
}

bool UndockingBehavior::redirect_joystick() {
  return false;
}

uint8_t UndockingBehavior::get_state() {
  return mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_AUTONOMOUS;
}

void UndockingBehavior::handle_action(const std::string& action, const std::string& parameters) {
  if (action == "mower_logic:undocking/abort_undocking") {
    RCLCPP_INFO_STREAM(lg(), "[DockingBehavior] got abort undocking command");
    this->abort();
  }
}

void UndockingBehavior::update_actions() {
  for (auto &a : actions) {
    a.enabled = true;
  }

  registerActions("mower_logic:undocking", actions);
}



