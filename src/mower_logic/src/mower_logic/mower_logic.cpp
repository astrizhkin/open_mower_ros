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

// #define VERBOSE_DEBUG   1

// ROS 2 (ament / rclcpp) port — task-278. One build system: there is no catkin path, no
// dual-compat conditional and no ROS 1 shim in this file. What changed and why is recorded in
// src/mower_logic/README.md and in the task's acceptance page; the parameter contract itself is in
// include/mower_logic/MowerLogicConfig.h.

#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <ios>
#include <list>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "behaviors/AreaRecordingBehavior.h"
#include "behaviors/Behavior.h"
#include "behaviors/DebugBehavior.h"
#include "behaviors/DockingBehavior.h"
#include "behaviors/IdleBehavior.h"
#include "behaviors/ManualBehavior.h"
#include "behaviors/MowingBehavior.h"
#include "behaviors/UndockingBehavior.h"
#include "mower_logic/MowerLogicConfig.h"
#include "mower_logic/nav_adapters.h"
#include "mower_logic/service_call.h"

#include "ftc_local_planner/srv/planner_get_progress.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mower_map/srv/clear_map_srv.hpp"
#include "mower_map/srv/clear_nav_point_srv.hpp"
#include "mower_map/srv/get_docking_point_srv.hpp"
#include "mower_map/srv/get_mowing_area_srv.hpp"
#include "mower_map/srv/get_mowing_areas_srv.hpp"
#include "mower_map/srv/new_map_srv.hpp"
#include "mower_map/srv/set_nav_point_srv.hpp"
#include "mower_msgs/msg/esc_status.hpp"
#include "mower_msgs/msg/high_level_status.hpp"
#include "mower_msgs/msg/status.hpp"
#include "mower_msgs/srv/emergency_mode_srv.hpp"
#include "mower_msgs/srv/high_level_control_srv.hpp"
#include "mower_msgs/srv/mower_control_srv.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "slic3r_coverage_planner/srv/plan_path.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "xbot_msgs/msg/action_data.hpp"
#include "xbot_msgs/msg/action_info.hpp"
#include "xbot_msgs/msg/absolute_pose.hpp"
#include "xbot_msgs/msg/gnss_info.hpp"
#include "xbot_msgs/srv/register_actions_srv.hpp"
#include "xbot_positioning/srv/gps_control_srv.hpp"
#include "xbot_positioning/srv/set_pose_srv.hpp"

// ---------------------------------------------------------------------------
// Node-wide state. The ROS 1 file used file-scope globals and the behaviour classes reached them
// through `extern` declarations; that shape is kept on purpose — it is the shape the behaviour
// classes were written against, and replacing it would be a rewrite of the state machine, which
// plan §12.5 rules out.
// ---------------------------------------------------------------------------
rclcpp::Node::SharedPtr n;
rclcpp::Clock::SharedPtr nodeClock;
rclcpp::Context::SharedPtr nodeContext;
// The group that carries the REPLY side of every service call this package makes.
// Declared for the behaviour classes in mower_logic/node_state.h; defined here next to the
// node it belongs to, and created below as soon as that node exists.
rclcpp::CallbackGroup::SharedPtr serviceClientGroup;

rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
rclcpp::Publisher<mower_msgs::msg::HighLevelStatus>::SharedPtr high_level_state_publisher;

rclcpp::Client<slic3r_coverage_planner::srv::PlanPath>::SharedPtr pathClient;
rclcpp::Client<mower_map::srv::GetMowingAreaSrv>::SharedPtr getAreaClient;
rclcpp::Client<mower_map::srv::GetMowingAreasSrv>::SharedPtr getAreasClient;
rclcpp::Client<mower_map::srv::GetDockingPointSrv>::SharedPtr dockingPointClient;
rclcpp::Client<xbot_positioning::srv::GPSControlSrv>::SharedPtr gpsClient;
rclcpp::Client<mower_msgs::srv::MowerControlSrv>::SharedPtr mowClient;
rclcpp::Client<mower_msgs::srv::EmergencyModeSrv>::SharedPtr emergencyClient;
rclcpp::Client<ftc_local_planner::srv::PlannerGetProgress>::SharedPtr pathProgressClient;
rclcpp::Client<mower_map::srv::SetNavPointSrv>::SharedPtr setNavPointClient;
rclcpp::Client<mower_map::srv::ClearNavPointSrv>::SharedPtr clearNavPointClient;
rclcpp::Client<mower_map::srv::ClearMapSrv>::SharedPtr clearMapClient;
rclcpp::Client<mower_map::srv::NewMapSrv>::SharedPtr newMapClient;
rclcpp::Client<xbot_positioning::srv::SetPoseSrv>::SharedPtr positioningClient;
rclcpp::Client<xbot_msgs::srv::RegisterActionsSrv>::SharedPtr actionRegistrationClient;

// The two actionlib clients of the ROS 1 node, replaced by the plan §12.3 / §12.5 adapter:
//   mbfClientExePath -> followPathClient  (/follow_path, nav2_msgs/action/FollowPath)
//   mbfClient        -> driveToPoseClient (/compute_path_to_pose then /follow_path)
mower_logic::FollowPathClient* mbfClientExePath = nullptr;
mower_logic::DriveToPoseClient* mbfClient = nullptr;
std::unique_ptr<mower_logic::FollowPathClient> followPathOwner;
std::unique_ptr<mower_logic::DriveToPoseClient> driveToPoseOwner;

rclcpp::Subscription<mower_msgs::msg::Status>::SharedPtr status_sub;
rclcpp::Subscription<xbot_msgs::msg::AbsolutePose>::SharedPtr pose_sub;
rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_3d_sub;
rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr joy_move_cmd;
rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr joy_mower_cmd;
rclcpp::Subscription<std_msgs::msg::String>::SharedPtr action_sub;
rclcpp::Subscription<xbot_msgs::msg::ActionData>::SharedPtr action_ext_sub;
rclcpp::Subscription<xbot_msgs::msg::GNSSInfo>::SharedPtr gnss_info_sub;
rclcpp::Service<mower_msgs::srv::HighLevelControlSrv>::SharedPtr high_level_control_srv;
rclcpp::TimerBase::SharedPtr safety_timer;
rclcpp::TimerBase::SharedPtr ui_timer;

rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr param_cb_handle;

mower_logic::MowerLogicConfig last_config;

rclcpp::Time pose_time = mower_logic::zeroTime();
xbot_msgs::msg::AbsolutePose last_pose2D;

rclcpp::Time odom_time = mower_logic::zeroTime();
nav_msgs::msg::Odometry last_odom3D;

rclcpp::Time status_time = mower_logic::zeroTime();
mower_msgs::msg::Status last_status;
rclcpp::Time joy_vel_time = mower_logic::zeroTime();
float joy_mower_power = 0.0f;
rclcpp::Time joy_mower_power_time = mower_logic::zeroTime();

rclcpp::Time last_good_gps = mower_logic::zeroTime();

xbot_msgs::msg::GNSSInfo last_gnss_info;
bool has_gnss_info = false;

std::recursive_mutex mower_logic_mutex;

mower_msgs::msg::HighLevelStatus high_level_status;

Behavior* currentBehavior = &IdleBehavior::INSTANCE;
std::vector<xbot_msgs::msg::ActionInfo> rootActions;
rclcpp::Time last_v_battery_check = mower_logic::zeroTime();
double max_v_battery_seen = 0.0;

rclcpp::Time last_rain_check = mower_logic::zeroTime();
bool rain_detected = true;
rclcpp::Time rain_resume = mower_logic::zeroTime();

// Mower blade low-RPM safety check
rclcpp::Time low_mow_rpm_start = mower_logic::zeroTime();

constexpr double WHEEL_THERMAL_WINDOW_LONG = 180.0;
constexpr double WHEEL_THERMAL_WINDOW_SHORT = 30.0;

struct ThermalSample {
  double energy;  // I^2*R*dt
  double time;
};

struct MotorThermalWindow {
  std::list<ThermalSample> samples;
  double sum;
};

MotorThermalWindow wheel_thermal_long[4];
MotorThermalWindow wheel_thermal_short[4];

// lg(), clk() and nowT() are declared once, in mower_logic/node_state.h; this file defines the
// three handles they read. The first log line in main() is after rclcpp::init, not before it (the
// ROS 1 file logged before ros::init, which printed through the console handler).

void thermalCleanOld(MotorThermalWindow& w, double delete_before) {
  auto it = w.samples.begin();
  while (it != w.samples.end() && it->time < delete_before) {
    w.sum -= it->energy;
    it = w.samples.erase(it);
  }
}

void thermalAddSample(MotorThermalWindow& w, double energy, double time, double window_sec) {
  thermalCleanOld(w, time - window_sec);

  if (!w.samples.empty()) {
    double dt = time - w.samples.back().time;
    double energy_dt = energy * dt;
    w.samples.push_back({energy_dt, time});
    w.sum += energy_dt;
  } else {
    w.samples.push_back({0.0, time});
  }
}

/**
 * Some thread safe methods to get a copy of the logic state
 */
rclcpp::Time getPoseTime() {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  return pose_time;
}

rclcpp::Time getOdomTime() {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  return odom_time;
}

rclcpp::Time getStatusTime() {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  return status_time;
}

rclcpp::Time getLastGoodGPS() {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  return last_good_gps;
}

void setLastGoodGPS(rclcpp::Time time) {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  last_good_gps = time;
}

xbot_msgs::msg::AbsolutePose getPose() {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  return last_pose2D;
}

mower_msgs::msg::Status getStatus() {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  return last_status;
}

mower_logic::MowerLogicConfig getConfig() {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  return last_config;
}

// dynamic_reconfigure's server is gone (no Jazzy release), so there is no `updateConfig` push to
// a DR client. The in-process copy is the state machine's source of truth; the ROS 2 parameter
// store is updated too, so `ros2 param get /mower_logic <name>` still answers — see the README.
void setConfig(mower_logic::MowerLogicConfig c) {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  last_config = c;
}

void setEmergencyMode(bool set_reset, uint8_t emergency_bit, std::string reason, double duration_sec);

void registerActions(std::string prefix, const std::vector<xbot_msgs::msg::ActionInfo>& actions) {
  mower_logic::ServiceCall<xbot_msgs::srv::RegisterActionsSrv> srv;
  srv.request.node_prefix = prefix;
  srv.request.actions = actions;

  auto response = mower_logic::callWithRetry<xbot_msgs::srv::RegisterActionsSrv>(*actionRegistrationClient,
                                                                                nodeContext, srv.request);
  if (!response) {
    RCLCPP_ERROR(lg(), "[mower_logic] Error registering actions for %s. THIS SHOULD NEVER HAPPEN", prefix.c_str());
  }
}

void setRobotPose(geometry_msgs::msg::Pose& pose, std::string reason) {
  // set the robot pose internally as well. otherwise we need to wait for xbot_positioning to send a
  // new one once it has updated the internal pose.
  {
    std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
    last_pose2D.pose.pose = pose;
  }

  mower_logic::ServiceCall<xbot_positioning::srv::SetPoseSrv> pose_srv;
  pose_srv.request.robot_pose = pose;
  pose_srv.request.reason = reason;

  auto response =
      mower_logic::callWithRetry<xbot_positioning::srv::SetPoseSrv>(*positioningClient, nodeContext, pose_srv.request);
  if (!response) {
    if (!nodeContext->is_valid()) {
      return;  // shutdown, not a failure to report as an emergency
    }
    RCLCPP_ERROR(lg(), "[mower_logic] Error setting robot pose. Going to emergency. THIS SHOULD NEVER HAPPEN");
    setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_POSE,
                     "[mower_logic] Error setting robot pose", 0.0);
  }
}

void poseReceived(const xbot_msgs::msg::AbsolutePose::SharedPtr msg) {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};

  last_pose2D = *msg;

#ifdef VERBOSE_DEBUG
  RCLCPP_INFO(lg(), "[mower_logic] pose received with accuracy %f", last_pose2D.position_accuracy);
#endif
  pose_time = nowT();
}

void odomReceived(const nav_msgs::msg::Odometry::SharedPtr msg) {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};

  last_odom3D = *msg;

  odom_time = nowT();
}

void statusReceived(const mower_msgs::msg::Status::SharedPtr msg) {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};

#ifdef VERBOSE_DEBUG
  RCLCPP_INFO(lg(), "[mower_logic] statusReceived");
#endif
  last_status = *msg;
  status_time = nowT();

  double msg_time = status_time.seconds();
  double R = last_config.wheel_motor_phase_resistance;
  const mower_msgs::msg::ESCStatus esc[4] = {msg->rear_left_esc_status, msg->rear_right_esc_status,
                                             msg->front_left_esc_status, msg->front_right_esc_status};
  for (int i = 0; i < 4; i++) {
    double I = (esc[i].status >= mower_msgs::msg::ESCStatus::ESC_STATUS_OK || msg->esc_power) ? esc[i].current : 0.0;
    double i2r = I * I * R;
    thermalAddSample(wheel_thermal_long[i], i2r, msg_time, WHEEL_THERMAL_WINDOW_LONG);
    thermalAddSample(wheel_thermal_short[i], i2r, msg_time, WHEEL_THERMAL_WINDOW_SHORT);
  }
}

// Abort the currently running behaviour
void abortExecution(std::string reason) {
  RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 1000, "[mower_logic] Abort current behavior with reason: " << reason);
  if (currentBehavior != nullptr) {
    currentBehavior->abort();
  }
}

bool setGPS(bool enabled, std::string reason) {
  mower_logic::ServiceCall<xbot_positioning::srv::GPSControlSrv> gps_srv;
  gps_srv.request.gps_enabled = enabled;
  gps_srv.request.reason = reason;

  auto response =
      mower_logic::callWithRetry<xbot_positioning::srv::GPSControlSrv>(*gpsClient, nodeContext, gps_srv.request);
  bool success = response != nullptr;
  if (!success) {
    if (!nodeContext->is_valid()) {
      return false;
    }
    RCLCPP_ERROR(lg(), "[mower_logic] Error setting GPS. Going to emergency. THIS SHOULD NEVER HAPPEN");
    setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_GPS, "[mower_logic] Error setting GPS",
                     0.0);
  }

  return success;
}

/// @brief If the BLADE Motor is not in the requested status (enabled), we call the
///        the mower_service/mow_enabled service to enable/disable.
/// @param power - power in range 0.0 - 1.0, not scaled to max mower power
bool setMowerEnabledEx(bool enabled, float power, bool direction) {
  const auto config_copy = getConfig();

  if (!config_copy.enable_mower && enabled) {
    RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 10000,
                                "[mower_logic] setMowerEnabled() - Mower should be enabled but is hard-disabled in the "
                                "config.");
    enabled = false;
  }

  power = config_copy.mower_power_max * power;
  power = std::min<float>(power, 1.0);

  mower_logic::ServiceCall<mower_msgs::srv::MowerControlSrv> mow_srv;
  mow_srv.request.mow_enabled = enabled;
  mow_srv.request.mow_power = power;
  mow_srv.request.mow_direction = direction;

  auto response =
      mower_logic::callWithRetry<mower_msgs::srv::MowerControlSrv>(*mowClient, nodeContext, mow_srv.request);
  if (!response) {
    if (nodeContext->is_valid()) {
      RCLCPP_ERROR(lg(), "[mower_logic] Error setting mower enabled. THIS SHOULD NEVER HAPPEN");
    }
  }

  return true;
}

bool setMowerEnabled(bool enabled) {
  return setMowerEnabledEx(enabled, getConfig().mower_power, true);
}

/// @brief Halt all bot movement
// it only temporary overrides autonomous velocity commands for a time configured in twist_mux config
void stopMoving(std::string reason) {
  RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 10000,
                              "[mower_logic] stopMoving() - stopping bot movement with reason [" << reason << "]");
  geometry_msgs::msg::Twist stop;
  stop.angular.z = 0;
  stop.linear.x = 0;
  cmd_vel_pub->publish(stop);
}

/// @brief Stop BLADE motor and any movement
void setEmergencyMode(bool set_reset, uint8_t emergency_bit, std::string reason, double duration_sec) {
  if (!nodeContext || !nodeContext->is_valid()) {
    // Shutdown in progress. Creating entities on an invalidated context is exactly the abort that
    // task-275 mechanism A produced, so stop here instead of retrying.
    return;
  }
  if (set_reset) {
    // we immediately stop blade and motion
    // it must be restored to normal state by the active behavior
    setMowerEnabled(false);
    stopMoving("emergency: " + reason);
  }
  mower_logic::ServiceCall<mower_msgs::srv::EmergencyModeSrv> emergencyMode;
  emergencyMode.request.set_reset = set_reset;
  emergencyMode.request.emergency_bit = emergency_bit;
  emergencyMode.request.reason = reason;
  emergencyMode.request.duration = mower_logic::durationMsg(duration_sec);

  auto response =
      mower_logic::callWithRetry<mower_msgs::srv::EmergencyModeSrv>(*emergencyClient, nodeContext, emergencyMode.request);
  if (!response) {
    if (nodeContext->is_valid()) {
      RCLCPP_ERROR(lg(), "[mower_logic] Error setting emergency enabled to %d bit %d. THIS SHOULD NEVER HAPPEN",
                   static_cast<int>(set_reset), static_cast<int>(emergency_bit));
    }
  }
}

void updateUI() {
  if (currentBehavior == &MowingBehavior::INSTANCE) {
    try {
      high_level_status.current_area = MowingBehavior::INSTANCE.get_current_area();
    } catch (const std::runtime_error& re) {
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] Error getting current area: " << re.what());
    }
    try {
      high_level_status.current_path = MowingBehavior::INSTANCE.get_current_path();
    } catch (const std::runtime_error& re) {
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] Error getting current path: " << re.what());
    }
    try {
      high_level_status.current_pose_index = MowingBehavior::INSTANCE.get_current_pose_index();
    } catch (const std::runtime_error& re) {
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] Error getting current path index: " << re.what());
    }
  } else {
    high_level_status.current_area = -1;
    high_level_status.current_path = -1;
    high_level_status.current_pose_index = -1;
  }

  if (currentBehavior) {
    high_level_status.state_name = currentBehavior->state_name();
    high_level_status.state = (currentBehavior->get_state() & 0b11111) |
                              (currentBehavior->get_sub_state() << mower_msgs::msg::HighLevelStatus::SUBSTATE_SHIFT);
    high_level_status.sub_state_name = currentBehavior->sub_state_name();
  } else {
    high_level_status.state_name = "NULL";
    high_level_status.sub_state_name = "";
    high_level_status.state = mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_NULL;
  }
  high_level_state_publisher->publish(high_level_status);
}

bool isGpsGood() {
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  // GPS is good if orientation is valid, we have low accuracy and we have a recent GPS update.
  // TODO: think about the "recent gps flag" since it only looks at the time. E.g. if we were standing still this would
  // still pause even if no GPS updates are needed during standstill.
  return last_config.ignore_gps_errors ||
         (last_pose2D.orientation_valid && last_pose2D.position_accuracy < last_config.max_position_accuracy &&
          (last_pose2D.flags & xbot_msgs::msg::AbsolutePose::FLAG_SENSOR_FUSION_RECENT_ABSOLUTE_POSE));
}

double getNormalGravityAngle() {
  tf2::Vector3 normalGravityVector(0.0, 0.0, 9.81);
  tf2::Quaternion q;
  tf2::fromMsg(last_odom3D.pose.pose.orientation, q);
  tf2::Vector3 actualGravityVector = tf2::quatRotate(q, normalGravityVector);
  return normalGravityVector.angle(actualGravityVector);
}

/// @brief Called every 0.5s, used to control BLADE motor via mower_enabled variable and stop any movement in case of
/// /odom and /mower/status outages
void checkSafety() {
  if (!nodeContext->is_valid()) {
    return;  // a timer callback that fires during shutdown must not create entities
  }
  rclcpp::Time now = nowT();
  const auto status_copy = getStatus();
  const auto config_copy = getConfig();
  const auto last_pose = getPose();
  const auto pose_t = getPoseTime();
  const auto odom_t = getOdomTime();
  const auto status_t = getStatusTime();
  const auto good_gps = getLastGoodGPS();

  high_level_status.emergency = status_copy.emergency;
  high_level_status.is_charging = status_copy.charging;

  // send to idle if emergency and we're not recording
  if (currentBehavior != nullptr) {
    if (status_copy.emergency) {
      if (currentBehavior->get_state() == mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_AUTONOMOUS) {
        // abort or pause only autonomous motion behaviors
        if (status_copy.temporary_emergency) {
          currentBehavior->requestPause(ePauseReason::PAUSE_AUTO);
        } else {
          abortExecution("emergency received");
        }
      } else {
        if (status_copy.v_charge > config_copy.charger_min_voltage) {
          // emergency and docked and idle or area recording, so it's safe to reset the emergency mode, reset it. It's
          // safe since we won't start moving in this mode.
          setEmergencyMode(false, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_LOW_BATTERY,
                           "[mower_logic] Docked and charger battery reset", 0.0);
        }
      }
    } else {
      currentBehavior->requestContinue(ePauseReason::PAUSE_AUTO);
    }
  }

  if (status_copy.imu_timeout) {
    RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 5000, "[mower_logic] EMERGENCY IMU timeout");
    setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_STATUS_TIMEOUT,
                     "[mower_logic] IMU timeout", 0.0);
    return;
  }

  // TODO: Have a single point where we check for this timeout instead of twice (here and in the behavior)
  // check if odometry is current. If not, the GPS was bad so we stop moving.
  // Note that the mowing behavior will pause as well by itself.
  if (now - pose_t > rclcpp::Duration(std::chrono::seconds(1)) || now - odom_t > rclcpp::Duration(std::chrono::seconds(1))) {
    RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 5000,
                                "[mower_logic] EMERGENCY pose/odom values stopped. pose dt: "
                                    << (nowT() - pose_t).seconds() << " odom dt: " << (nowT() - odom_t).seconds());
    setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_POSE, "[mower_logic] pose/odom values timeout",
                     0.0);
    return;
  }

  double normalGravityAngle = getNormalGravityAngle();
  // convert to degree
  normalGravityAngle *= 180 / M_PI;
  if (normalGravityAngle > 30) {
    RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 5000, "[mower_logic] EMERGENCY pose gravity angle "
                                                       << normalGravityAngle << " is out of bound "
                                                       << (nowT() - pose_t).seconds());
    setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_POSE,
                     "[mower_logic] pose gravity angle is out of bound", 0.0);
    return;
  } else {
    if (normalGravityAngle < 25) {
      setEmergencyMode(false, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_POSE,
                       "[mower_logic] pose gravity angle is ok", 0.0);
    }
  }

  // check if status is current. if not, we have a problem since it contains wheel ticks and so on.
  // Since these should never drop out, we enter emergency instead of "only" stopping
  if (now - status_t > rclcpp::Duration(std::chrono::seconds(3)) || status_copy.ll_timeout) {
    RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 5000,
                                "[mower_logic] EMERGENCY /mower/status values stopped. dt was: "
                                    << (nowT() - status_t).seconds());
    setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_STATUS_TIMEOUT,
                     "[mower_logic] /mower/status or LL timeout", 0.0);
    return;
  }

  // If the motor controllers error, we enter emergency mode in the hope to save them. They should not error.
  if (status_copy.rear_right_esc_status.status <= mower_msgs::msg::ESCStatus::ESC_STATUS_ERROR ||
      status_copy.rear_left_esc_status.status <= mower_msgs::msg::ESCStatus::ESC_STATUS_ERROR ||
      status_copy.front_right_esc_status.status <= mower_msgs::msg::ESCStatus::ESC_STATUS_ERROR ||
      status_copy.front_left_esc_status.status <= mower_msgs::msg::ESCStatus::ESC_STATUS_ERROR ||
      (config_copy.enable_mower && status_copy.mow_esc_status.status <= mower_msgs::msg::ESCStatus::ESC_STATUS_ERROR)) {
    RCLCPP_ERROR(lg(),
                 "[mower_logic] EMERGENCY: at least one motor control errored. errors RL: %d, RR: %d, FL: %d, FR: %d, "
                 "MOW: %d",
                 status_copy.rear_left_esc_status.status, status_copy.rear_right_esc_status.status,
                 status_copy.front_left_esc_status.status, status_copy.front_right_esc_status.status,
                 status_copy.mow_esc_status.status);
    setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ESC, "[mower_logic] motor control errored",
                     0.0);
    return;
  } else {
    if (status_copy.rear_right_esc_status.status == mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED ||
        status_copy.rear_left_esc_status.status == mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED ||
        status_copy.front_right_esc_status.status == mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED ||
        status_copy.front_left_esc_status.status == mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED ||
        status_copy.mow_esc_status.status == mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED) {
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] EMERGENCY for 5 minutes: at least one motor or ESC is overheated");
      setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_TEMPERATURE,
                       "[mower_logic] motor or ESC is overheated", 300.0);
      return;
    }
  }

  // Emergency if mower blade RPM stays below 1000 for 10+ seconds while mower should be on
  bool mowerShouldBeOn = config_copy.enable_mower && currentBehavior != nullptr && currentBehavior->mower_enabled() &&
                         config_copy.mower_power_max * config_copy.mower_power > 0;
  if (mowerShouldBeOn && status_copy.mow_esc_status.rpm < 1000) {
    if (low_mow_rpm_start.nanoseconds() == 0) {
      low_mow_rpm_start = now;
    } else if ((now - low_mow_rpm_start).seconds() >= 10.0) {
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] EMERGENCY: mower blade RPM=" << status_copy.mow_esc_status.rpm
                                                                          << " below 1000 for over 10 seconds while mower "
                                                                             "should be running");
      setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ESC, "[mower_logic] mower blade low RPM",
                       0.0);
      return;
    }
  } else {
    low_mow_rpm_start = mower_logic::zeroTime();
  }

  // Wheel motor thermal overload check (two sliding windows)
  if (config_copy.wheel_motor_thermal_enabled) {
    double max_energy_long = config_copy.wheel_motor_overload_power_long * WHEEL_THERMAL_WINDOW_LONG;
    double max_energy_short = config_copy.wheel_motor_overload_power_short * WHEEL_THERMAL_WINDOW_SHORT;
    int worst_motor_long = 0, worst_motor_short = 0;
    double worst_sum_long = 0.0, worst_sum_short = 0.0;

    for (int i = 0; i < 4; i++) {
      if (wheel_thermal_long[i].sum > worst_sum_long) {
        worst_sum_long = wheel_thermal_long[i].sum;
        worst_motor_long = i;
      }
      if (wheel_thermal_short[i].sum > worst_sum_short) {
        worst_sum_short = wheel_thermal_short[i].sum;
        worst_motor_short = i;
      }
    }

    if (worst_sum_long > max_energy_long) {
      double avg_p = worst_sum_long / WHEEL_THERMAL_WINDOW_LONG;
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] EMERGENCY: wheel motor "
                                    << worst_motor_long << " thermal overload, avg I^2R = " << avg_p << "W (max "
                                    << config_copy.wheel_motor_overload_power_long << "W) over "
                                    << WHEEL_THERMAL_WINDOW_LONG << "s");
      setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_TEMPERATURE,
                       "[mower_logic] wheel motor long thermal overload", 300.0);
    } else if (worst_sum_short > max_energy_short) {
      double avg_p = worst_sum_short / WHEEL_THERMAL_WINDOW_SHORT;
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] EMERGENCY: wheel motor "
                                    << worst_motor_short << " thermal overload, avg I^2R = " << avg_p << "W (max "
                                    << config_copy.wheel_motor_overload_power_short << "W) over "
                                    << WHEEL_THERMAL_WINDOW_SHORT << "s");
      setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_TEMPERATURE,
                       "[mower_logic] wheel motor short thermal overload", 30.0);
    } else {
      RCLCPP_INFO_STREAM_THROTTLE(lg(), clk(), 5000, "[mower_logic] wheel thermal long="
                                                         << worst_sum_long / WHEEL_THERMAL_WINDOW_LONG
                                                         << "W short=" << worst_sum_short / WHEEL_THERMAL_WINDOW_SHORT
                                                         << "W");
    }
  }

  // We need orientation and a positional accuracy less than configured
  bool gpsGoodNow = isGpsGood();
  if (gpsGoodNow || config_copy.ignore_gps_errors) {
    setLastGoodGPS(nowT());
    high_level_status.gps_quality_percent = 1.0 - fmin(1.0, last_pose.position_accuracy / config_copy.max_position_accuracy);
    RCLCPP_INFO_STREAM_THROTTLE(lg(), clk(), 10000,
                                "[mower_logic] GPS quality: " << high_level_status.gps_quality_percent);
  } else {
    // GPS = bad, set quality to 0
    high_level_status.gps_quality_percent = 0;
    if (last_pose.orientation_valid) {
      // set this if we don't even have an orientation
      high_level_status.gps_quality_percent = -1;
    }
    RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 1000, "[mower_logic] Low quality GPS");
  }

  bool gpsTimeout = (now - good_gps).seconds() > config_copy.gps_timeout;

  if (gpsTimeout) {
    // GPS = bad, set quality to 0
    high_level_status.gps_quality_percent = 0;
    RCLCPP_WARN_STREAM_THROTTLE(lg(), clk(), 1000, "[mower_logic] GPS timeout");
  }

  if (currentBehavior != nullptr && currentBehavior->needs_gps()) {
    currentBehavior->setGoodGPS(!gpsTimeout);
    // Stop the mower
    if (gpsTimeout) {
      setMowerEnabled(false);
      stopMoving("gps timeout");
      return;
    }
  }

  if (currentBehavior != nullptr && currentBehavior->redirect_joystick()) {
    if ((now - joy_vel_time).seconds() > 10) {
      stopMoving("joystick timeout");  // To avoid cmd_vel receive timeout in mower_comms
    }
  }

  // enable the mower if is still true after checks and behavior agrees
  if (currentBehavior != nullptr && currentBehavior->mower_enabled()) {
    if (currentBehavior->redirect_joystick()) {
      // manual/joystick mower mode
      if ((now - joy_mower_power_time).seconds() < 5) {
        setMowerEnabledEx(true, joy_mower_power, true);  // we are getting joystick commands now
      } else if (joy_mower_power_time.nanoseconds() > 0) {  // we received once a joystick command
        joy_mower_power = joy_mower_power * 0.99;          // cooldown
        setMowerEnabledEx(true, joy_mower_power, true);
      } else {
        // web app mower mode
        setMowerEnabled(true);
      }
    } else {
      // automatic mower mode
      setMowerEnabled(true);
    }
  } else {
    setMowerEnabled(false);
  }

  uint8_t battery_percent = status_copy.battery_soc;
  if (battery_percent > 100) {
    battery_percent = 100;
  } else if (battery_percent < 0) {
    battery_percent = 0;
  }
  high_level_status.battery_percent = battery_percent;

  // we are in non emergency, check if we should pause. This could be empty battery, rain or hot mower motor etc.
  bool dockingNeeded = false;

  std::stringstream dockingReason(std::ios_base::ate | std::ios_base::in | std::ios_base::out);

  if (config_copy.manual_pause_mowing) {
    dockingReason << "Manual pause";
    dockingNeeded = true;
  }

  // Dock if below critical voltage to avoid BMS undervoltage protection
  if (!dockingNeeded && ((config_copy.battery_shutdown_soc != 0 && battery_percent < config_copy.battery_shutdown_soc) ||
                         (config_copy.battery_shutdown_voltage != 0 &&
                          status_copy.v_battery < config_copy.battery_shutdown_voltage))) {
    dockingReason << "Battery voltage or SOC critical: " << status_copy.v_battery;
    dockingNeeded = true;
  }

  // Otherwise take the max battery voltage over 20s to ignore droop during short current spikes
  max_v_battery_seen = std::max<double>(max_v_battery_seen, status_copy.v_battery);
  if (nowT() - last_v_battery_check > rclcpp::Duration(std::chrono::seconds(20))) {
    if (!dockingNeeded && ((config_copy.battery_low_voltage != 0 && max_v_battery_seen < config_copy.battery_low_voltage) ||
                           (config_copy.battery_low_soc != 0 && status_copy.battery_soc < config_copy.battery_low_soc))) {
      dockingReason << "Battery average voltage low or SOC low: " << max_v_battery_seen;
      dockingNeeded = true;
    }
    max_v_battery_seen = 0.0;
    last_v_battery_check = nowT();
  }

  if (!dockingNeeded && status_copy.mow_esc_status.temperature_motor >= config_copy.motor_hot_temperature) {
    dockingReason << "Mow motor over temp: " << status_copy.mow_esc_status.temperature_motor;
    dockingNeeded = true;
  }

  // Rain detected is initialized to true and flips to false if rain is not detected
  // continuously for rain_check_seconds. This is to avoid false positives due to noise
  rain_detected = rain_detected && status_copy.rain_detected;
  if (config_copy.rain_check_seconds == 0 ||
      nowT() - last_rain_check > rclcpp::Duration(std::chrono::seconds(config_copy.rain_check_seconds))) {
    if (rain_detected) {
      // Reset rain resume time
      rain_resume = nowT() + rclcpp::Duration(std::chrono::seconds(config_copy.rain_check_seconds +
                                                                  config_copy.rain_delay_minutes * 60));
    }
    if (!dockingNeeded && rain_detected && config_copy.rain_mode) {
      dockingReason << "Rain detected";
      dockingNeeded = true;
      if (config_copy.rain_mode == 3) {
        auto new_config = getConfig();
        new_config.manual_pause_mowing = true;
        setConfig(new_config);
      }
    }
    last_rain_check = nowT();
    rain_detected = true;
  }

  if (dockingNeeded && currentBehavior != &DockingBehavior::INSTANCE &&
      currentBehavior != &UndockingBehavior::RETRY_INSTANCE && currentBehavior != &IdleBehavior::INSTANCE &&
      currentBehavior != &IdleBehavior::DOCKED_INSTANCE) {
    RCLCPP_INFO_STREAM(lg(), "[mower_logic] " << dockingReason.rdbuf());
    abortExecution(dockingReason.str());
  }
}

// The dynamic_reconfigure callback is gone with the server. What replaces the "the app changed a
// parameter" path is the ROS 2 parameter-change callback below: it re-reads the declared set into
// last_config, which is what reconfigureCB did.
//
// It returns a verdict, and that is the runtime half of F2. A change this node cannot parse is
// REFUSED: the store keeps its previous value and `last_config` is not touched. Applying it and
// falling back to the default is what let a battery threshold become 0 while the machine kept mowing.
rcl_interfaces::msg::SetParametersResult onParametersSet(const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  // Only the 61 names of cfg/MowerLogic.cfg are this callback's business. rclcpp also calls it for
  // the node's own endpoint declarations — use_sim_time, qos_overrides, and the rest — and in the
  // recorded product-graph run that was 18 calls that had nothing to do with the config. Each one
  // used to re-read all 61 parameters and re-log every deployment error in the set, so the eight
  // bad battery values printed 136 times and the line that mattered was buried under its own
  // echo. An unrelated parameter change now returns quietly.
  std::vector<rclcpp::Parameter> relevant;
  relevant.reserve(parameters.size());
  for (const auto &p : parameters) {
    if (mower_logic::isConfigParameter(p.get_name())) {
      relevant.push_back(p);
    }
  }
  if (relevant.empty()) {
    return result;
  }

  auto rejected = mower_logic::validateChange(relevant);
  std::lock_guard<std::recursive_mutex> lk{mower_logic_mutex};
  if (rejected.empty()) {
    // Defensive second check: the store can also hold a value that did not arrive through this
    // callback (a params file reloaded by another path). Same rule — refuse, do not default.
    auto read = mower_logic::readConfig(n);
    rejected = std::move(read.rejected);
    if (rejected.empty()) {
      RCLCPP_INFO_STREAM(lg(),
                         "[mower_logic] Setting mower_logic config (" << relevant.size() << " parameter change(s))");
      last_config = std::move(read.config);
      return result;
    }
  }

  std::ostringstream why;
  bool first = true;
  for (const auto& r : rejected) {
    why << (first ? "" : "; ") << r;
    first = false;
  }
  RCLCPP_ERROR(lg(), "[mower_logic] refusing %zu parameter change(s) this node cannot parse — %s. The previous "
                     "values stay in force.",
               relevant.size(), why.str().c_str());
  result.successful = false;
  result.reason = why.str();
  return result;
}

bool handleNewMapAction(const std::string& map_name);

void highLevelCommand(const std::shared_ptr<rmw_request_id_t> /*request_header*/,
                      const std::shared_ptr<mower_msgs::srv::HighLevelControlSrv_Request> req,
                      std::shared_ptr<mower_msgs::srv::HighLevelControlSrv_Response> res) {
  switch (req->command) {
    case mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_HOME:
      RCLCPP_INFO_STREAM(lg(), "[mower_logic] COMMAND_HOME");
      if (currentBehavior) {
        currentBehavior->command_home();
      }
      break;
    case mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_START:
      RCLCPP_INFO_STREAM(lg(), "[mower_logic] COMMAND_START");
      if (currentBehavior) {
        currentBehavior->command_start();
      }
      break;
    case mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_S1:
      RCLCPP_INFO_STREAM(lg(), "[mower_logic] COMMAND_S1");
      if (currentBehavior) {
        currentBehavior->command_s1();
      }
      break;
    case mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_S2:
      RCLCPP_INFO_STREAM(lg(), "[mower_logic] COMMAND_S2");
      if (currentBehavior) {
        currentBehavior->command_s2();
      }
      break;
    case mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_DELETE_MAPS: {
      RCLCPP_WARN_STREAM(lg(), "[mower_logic] COMMAND_DELETE_MAPS");
      if (currentBehavior != &AreaRecordingBehavior::INSTANCE && currentBehavior != &IdleBehavior::INSTANCE &&
          currentBehavior != &IdleBehavior::DOCKED_INSTANCE && currentBehavior != nullptr) {
        RCLCPP_ERROR_STREAM(lg(), "[mower_logic] Deleting maps is only allowed during IDLE or AreaRecording!");
        return;
      }
      mower_logic::ServiceCall<mower_map::srv::ClearMapSrv> clear_map_srv;
      // TODO check result
      mower_logic::callService<mower_map::srv::ClearMapSrv>(*clearMapClient, nodeContext, clear_map_srv.request);

      // Abort the current behavior. Idle will refresh and go to AreaRecorder, AreaRecorder will to to Idle wich will go
      // to a fresh AreaRecorder
      currentBehavior->abort();
    } break;
    case mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_NEW_MAP:
      RCLCPP_WARN_STREAM(lg(), "[mower_logic] COMMAND_NEW_MAP");
      handleNewMapAction("new_map");
      break;
    case mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_RESET_EMERGENCY:
      RCLCPP_WARN_STREAM(lg(), "[mower_logic] COMMAND_RESET_EMERGENCY");
      setEmergencyMode(false, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ALL, "[mower_logic] COMMAND_RESET_EMERGENCY",
                       0.0);
      break;
  }
}

bool handleNewMapAction(const std::string& map_name) {
  if (currentBehavior != &AreaRecordingBehavior::INSTANCE && currentBehavior != &IdleBehavior::INSTANCE &&
      currentBehavior != &IdleBehavior::DOCKED_INSTANCE && currentBehavior != nullptr) {
    RCLCPP_ERROR_STREAM(lg(), "[mower_logic] Creating new map is only allowed during IDLE or AreaRecording!");
    return false;
  }
  if (!has_gnss_info || last_gnss_info.rtcm1005_age_sec <= 0 || last_gnss_info.rtcm1005_age_sec >= 60.0) {
    RCLCPP_ERROR_STREAM(lg(), "[mower_logic] Cannot create new map - RTCM 1005 base station data unavailable or stale "
                              "(age=" << (has_gnss_info ? last_gnss_info.rtcm1005_age_sec : -1) << "s)");
    return false;
  }
  RCLCPP_WARN_STREAM(lg(), "[mower_logic] Creating new map: " << map_name);
  RCLCPP_INFO_STREAM(lg(), "[mower_logic] Using base station LL(" << last_gnss_info.base_lon_deg << ", "
                                                                 << last_gnss_info.base_lat_deg << ", "
                                                                 << last_gnss_info.base_height_m << ")");
  mower_logic::ServiceCall<mower_map::srv::NewMapSrv> new_map_srv;
  new_map_srv.request.map_name = map_name;
  new_map_srv.request.latitude = last_gnss_info.base_lat_deg;
  new_map_srv.request.longitude = last_gnss_info.base_lon_deg;
  new_map_srv.request.height = last_gnss_info.base_height_m;
  auto response =
      mower_logic::callService<mower_map::srv::NewMapSrv>(*newMapClient, nodeContext, new_map_srv.request);
  if (!response || !response->success) {
    RCLCPP_ERROR_STREAM(lg(), "[mower_logic] Failed to create new map");
    return false;
  }
  currentBehavior->abort();
  return true;
}

void actionReceived(const std_msgs::msg::String::SharedPtr action) {
  if (action->data == "mower_logic/reset_emergency") {
    RCLCPP_WARN_STREAM(lg(), "Got reset emergency action.");
    setEmergencyMode(false, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ALL, "[mower_logic] reset action", 0.0);
    return;
  }

  if (action->data == "mower_logic/new_map") {
    handleNewMapAction("new_map");
    return;
  }

  if (currentBehavior) {
    currentBehavior->handle_action(action->data);
  }
}

void actionExtReceived(const xbot_msgs::msg::ActionData::SharedPtr action) {
  if (action->action_id == "mower_logic/reset_emergency") {
    RCLCPP_WARN_STREAM(lg(), "Got reset emergency action.");
    setEmergencyMode(false, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ALL, "[mower_logic] reset action", 0.0);
    return;
  }

  if (action->action_id == "mower_logic/new_map") {
    handleNewMapAction(action->parameters);
    return;
  }

  if (currentBehavior) {
    currentBehavior->handle_action(action->action_id, action->parameters);
  }
}

void gnssInfoReceived(const xbot_msgs::msg::GNSSInfo::SharedPtr msg) {
  last_gnss_info = *msg;
  has_gnss_info = true;
}

void joyVelReceived(const geometry_msgs::msg::Twist::SharedPtr joy_vel) {
  joy_vel_time = nowT();
  if (currentBehavior && currentBehavior->redirect_joystick()) {
    RCLCPP_INFO_STREAM_THROTTLE(lg(), clk(), 2000, "[mower_logic] redirect joystick cmd " << joy_vel->linear.x << ", "
                                                                                          << joy_vel->angular.z);
    if (joy_vel->linear.x < 0) {
      // reverse angular speed for more intuitive reverse control
      geometry_msgs::msg::Twist reverse_joy_vel;
      reverse_joy_vel.linear.x = joy_vel->linear.x;
      reverse_joy_vel.angular.z = -joy_vel->angular.z;
      cmd_vel_pub->publish(reverse_joy_vel);
    } else {
      cmd_vel_pub->publish(*joy_vel);
    }
  }
}

void joyMowerReceived(const std_msgs::msg::Float32::SharedPtr joy_mower) {
  if (currentBehavior && currentBehavior->redirect_joystick() && currentBehavior->mower_enabled()) {
    RCLCPP_INFO_STREAM_THROTTLE(lg(), clk(), 2000, "[mower_logic] joy mower cmd " << joy_mower->data);
    float power = (joy_mower->data + 1.0) / 2.0;
    joy_mower_power = power;
    joy_mower_power_time = nowT();
    setMowerEnabledEx(true, power, true);
  }
}

void buildRootActions() {
  xbot_msgs::msg::ActionInfo reset_emergency_action;
  reset_emergency_action.action_id = "reset_emergency";
  reset_emergency_action.enabled = true;
  reset_emergency_action.action_name = "Reset Emergency";
  reset_emergency_action.e3_key = 0x03E0;
  rootActions.push_back(reset_emergency_action);

  xbot_msgs::msg::ActionInfo new_map_action;
  new_map_action.action_id = "new_map";
  new_map_action.enabled = true;
  new_map_action.action_name = "New Map";
  new_map_action.e3_key = 0x03E1;
  rootActions.push_back(new_map_action);
}

// Endpoint names. These are NOT part of the 61-parameter contract: they are new names introduced by
// this port so the ROS 2 endpoint set (plan §12.3) is a launch edit rather than a code edit. Each
// default is the name the ROS 2 launch tree produces.
struct EndpointNames {
  std::string plan_path, get_mowing_area, get_mowing_areas, clear_map, new_map, set_gps_state, set_robot_pose,
      register_actions, mow_enabled, emergency, get_docking_point, planner_get_progress, set_nav_point, clear_nav_point,
      follow_path, compute_path_to_pose;
};
EndpointNames endpoints;

void declareEndpointParameters() {
  auto declare = [](const char* name, const char* def) {
    n->declare_parameter(name, def);
    return n->get_parameter(name).as_string();
  };
  endpoints.plan_path = declare("srv_plan_path", "slic3r_coverage_planner/plan_path");
  endpoints.get_mowing_area = declare("srv_get_mowing_area", "mower_map_service/get_mowing_area");
  endpoints.get_mowing_areas = declare("srv_get_mowing_areas", "mower_map_service/get_mowing_areas");
  endpoints.clear_map = declare("srv_clear_map", "mower_map_service/clear_map");
  endpoints.new_map = declare("srv_new_map", "mower_map_service/new_map");
  endpoints.set_gps_state = declare("srv_set_gps_state", "xbot_positioning/set_gps_state");
  endpoints.set_robot_pose = declare("srv_set_robot_pose", "xbot_positioning/set_robot_pose");
  endpoints.register_actions = declare("srv_register_actions", "xbot/register_actions");
  endpoints.mow_enabled = declare("srv_mow_enabled", "mower_service/mow_enabled");
  endpoints.emergency = declare("srv_emergency", "mower_service/emergency");
  endpoints.get_docking_point = declare("srv_get_docking_point", "mower_map_service/get_docking_point");
  // ROS 1: /move_base_flex/FTCPlanner/planner_get_progress. The ROS 2 FTC plugin registers
  // <plugin name>/planner_get_progress on controller_server (ftc_planner.cpp create_service), so
  // the ROS 2 default is FTCPlanner/planner_get_progress.
  endpoints.planner_get_progress = declare("srv_planner_get_progress", "FTCPlanner/planner_get_progress");
  endpoints.set_nav_point = declare("srv_set_nav_point", "mower_map_service/set_nav_point");
  endpoints.clear_nav_point = declare("srv_clear_nav_point", "mower_map_service/clear_nav_point");
  endpoints.follow_path = declare("action_follow_path", "/follow_path");
  endpoints.compute_path_to_pose = declare("action_compute_path_to_pose", "/compute_path_to_pose");
}

// Release order on EVERY exit path: executor, then timers, then subscriptions, then publishers,
// then the service server, then clients, then the node. task-275 mechanism A is a node that keeps
// using a context after the signal handler invalidated it; releasing in this order is what makes
// the remaining paths deterministic instead of relying on static destruction after main() returns.
std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
std::thread spinThread;
bool spinStarted = false;

void releaseEverything() {
  if (safety_timer) {
    safety_timer->cancel();
  }
  if (ui_timer) {
    ui_timer->cancel();
  }
  if (spinStarted) {
    executor->cancel();
    if (spinThread.joinable()) {
      spinThread.join();
    }
    spinStarted = false;
  }
  executor.reset();

  if (safety_timer) {
    safety_timer.reset();
  }
  if (ui_timer) {
    ui_timer.reset();
  }
  status_sub.reset();
  pose_sub.reset();
  odom_3d_sub.reset();
  joy_move_cmd.reset();
  joy_mower_cmd.reset();
  action_sub.reset();
  action_ext_sub.reset();
  gnss_info_sub.reset();

  cmd_vel_pub.reset();
  path_pub.reset();
  high_level_state_publisher.reset();

  param_cb_handle.reset();

  high_level_control_srv.reset();

  pathClient.reset();
  getAreaClient.reset();
  getAreasClient.reset();
  dockingPointClient.reset();
  gpsClient.reset();
  mowClient.reset();
  emergencyClient.reset();
  pathProgressClient.reset();
  setNavPointClient.reset();
  clearNavPointClient.reset();
  clearMapClient.reset();
  newMapClient.reset();
  positioningClient.reset();
  actionRegistrationClient.reset();

  // The action adapters hold clients created on the node, so they go before the node.
  if (driveToPoseOwner) {
    driveToPoseOwner->shutdown();
    driveToPoseOwner.reset();
  }
  if (followPathOwner) {
    followPathOwner->shutdown();
    followPathOwner.reset();
  }
  mbfClient = nullptr;
  mbfClientExePath = nullptr;

  n.reset();
}

// One place that turns "we are leaving" into a return code, so no exit path forgets a release.
int finish(int code) {
  releaseEverything();
  return code;
}

// The body of the node. It is a function rather than main() so main() can wrap it: an exception
// that escapes here becomes signal 6 (abort), which is the failure mode this port is meant to remove
// — and it was measured, not theorised: a parameter type mismatch at startup produced exactly that
// (see MowerLogicConfig.h, dynamicDescriptor()). Every path out of here goes through finish(), which
// releases the executor, then the subscriptions and publishers, then the parameter callback, the
// service server, the service clients and the action adapters, then the node.
static int run(int argc, char** argv) {
  rclcpp::init(argc, argv);

  n = std::make_shared<rclcpp::Node>("mower_logic");
  nodeClock = n->get_clock();
  nodeContext = n->get_node_base_interface()->get_context();
  // task-299. Every entity created without an explicit callback group lands in the node's ONE
  // default group, and this release creates that group as MutuallyExclusive
  // (rclcpp/src/rclcpp/node_interfaces/node_base.cpp, branch jazzy: "Default callback group is
  // mutually exclusive …" -> create_callback_group(CallbackGroupType::MutuallyExclusive, true)).
  // While one callback of such a group is running the executor skips every other entity of it
  // (rclcpp/src/rclcpp/executor.cpp: `if (!callback_group || !callback_group->can_be_taken_from())
  // continue;`, and `can_be_taken_from().store(false)` before the execute, restored after).
  // Every service call in this package waits for its reply on the calling thread, because ROS 1's
  // `client.call()` blocked and service_call.h keeps that contract (unbounded, sliced) — so a
  // blocking call made from a timer or subscription callback holds the very group that has to
  // take its own reply, and nothing in the node runs again: no timer, no subscription, no service
  // server. ROS 1 could not fail this way: its `call()` read the reply on the calling thread,
  // outside the callback queue, so AsyncSpinner(1) blocked in a call and still got the answer.
  // Giving the reply waitables their own group is what rclcpp's create_client parameter is for
  // ("group: Callback group to handle the reply to service calls", rclcpp/node.hpp of this
  // release). The caller's group and the reply's group are then separate, as they were in ROS 1.
  serviceClientGroup = n->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  RCLCPP_INFO(lg(), "[mower_logic] Main");
  buildRootActions();

  RCLCPP_INFO(lg(), "[mower_logic] Start initialization");

  // The 61 parameters of cfg/MowerLogic.cfg, declared with their recorded defaults.
  mower_logic::declareParameters(n);
  auto config_read = mower_logic::readConfig(n);
  if (!config_read.rejected.empty()) {
    // F2. A parameter the deployment SUPPLIED in a form this node cannot parse is not a parameter
    // this node may answer with a default. Name every one, with the value as it arrived, and stop:
    // `battery_empty_voltage` decides when the mower docks to charge, and 0.0 is not a milder answer,
    // it is a different machine. Exit 6 is this path and nothing else.
    RCLCPP_ERROR(lg(), "[mower_logic] %zu of the %zu parameters were supplied in a form this node cannot parse:",
                 config_read.rejected.size(), mower_logic::parameterCount());
    for (const auto& r : config_read.rejected) {
      RCLCPP_ERROR(lg(), "[mower_logic]   %s", r.c_str());
    }
    RCLCPP_ERROR(lg(), "[mower_logic] refusing to start. These are values the deployment set; running on the "
                       "built-in default instead is a mower configured wrong. Correct the value, or remove the "
                       "name to take the default deliberately.");
    return finish(6);
  }
  last_config = std::move(config_read.config);
  RCLCPP_INFO(lg(), "[mower_logic] Declared and read %zu parameters (the cfg/MowerLogic.cfg set)",
              mower_logic::parameterCount());
  param_cb_handle = n->add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter>& params) { return onParametersSet(params); });

  declareEndpointParameters();

  cmd_vel_pub = n->create_publisher<geometry_msgs::msg::Twist>("/logic_vel", 1);
  // latched in the ROS 1 file (advertise(..., true)) -> transient_local here
  path_pub = n->create_publisher<nav_msgs::msg::Path>("mower_logic/mowing_path", rclcpp::QoS(100).transient_local());
  high_level_state_publisher =
      n->create_publisher<mower_msgs::msg::HighLevelStatus>("mower_logic/current_state",
                                                            rclcpp::QoS(100).transient_local());

  pathClient = n->create_client<slic3r_coverage_planner::srv::PlanPath>(
      endpoints.plan_path, rclcpp::ServicesQoS(), serviceClientGroup);
  getAreaClient = n->create_client<mower_map::srv::GetMowingAreaSrv>(
      endpoints.get_mowing_area, rclcpp::ServicesQoS(), serviceClientGroup);
  getAreasClient = n->create_client<mower_map::srv::GetMowingAreasSrv>(
      endpoints.get_mowing_areas, rclcpp::ServicesQoS(), serviceClientGroup);
  clearMapClient = n->create_client<mower_map::srv::ClearMapSrv>(
      endpoints.clear_map, rclcpp::ServicesQoS(), serviceClientGroup);
  newMapClient = n->create_client<mower_map::srv::NewMapSrv>(
      endpoints.new_map, rclcpp::ServicesQoS(), serviceClientGroup);

  gpsClient = n->create_client<xbot_positioning::srv::GPSControlSrv>(
      endpoints.set_gps_state, rclcpp::ServicesQoS(), serviceClientGroup);
  positioningClient = n->create_client<xbot_positioning::srv::SetPoseSrv>(
      endpoints.set_robot_pose, rclcpp::ServicesQoS(), serviceClientGroup);
  actionRegistrationClient = n->create_client<xbot_msgs::srv::RegisterActionsSrv>(
      endpoints.register_actions, rclcpp::ServicesQoS(), serviceClientGroup);

  mowClient = n->create_client<mower_msgs::srv::MowerControlSrv>(
      endpoints.mow_enabled, rclcpp::ServicesQoS(), serviceClientGroup);
  emergencyClient = n->create_client<mower_msgs::srv::EmergencyModeSrv>(
      endpoints.emergency, rclcpp::ServicesQoS(), serviceClientGroup);

  dockingPointClient = n->create_client<mower_map::srv::GetDockingPointSrv>(
      endpoints.get_docking_point, rclcpp::ServicesQoS(), serviceClientGroup);
  pathProgressClient = n->create_client<ftc_local_planner::srv::PlannerGetProgress>(
      endpoints.planner_get_progress, rclcpp::ServicesQoS(), serviceClientGroup);

  setNavPointClient = n->create_client<mower_map::srv::SetNavPointSrv>(
      endpoints.set_nav_point, rclcpp::ServicesQoS(), serviceClientGroup);
  clearNavPointClient = n->create_client<mower_map::srv::ClearNavPointSrv>(
      endpoints.clear_nav_point, rclcpp::ServicesQoS(), serviceClientGroup);
  RCLCPP_INFO(lg(), "[mower_logic] Got all services");

  followPathOwner = std::make_unique<mower_logic::FollowPathClient>(n, endpoints.follow_path);
  driveToPoseOwner =
      std::make_unique<mower_logic::DriveToPoseClient>(n, endpoints.compute_path_to_pose, endpoints.follow_path,
                                                       followPathOwner.get());
  mbfClientExePath = followPathOwner.get();
  mbfClient = driveToPoseOwner.get();

  // ROS 1 used queue size 0 (unbounded) with the default reliable transport and tcpNoDelay.
  // rclcpp has no unbounded depth, so: reliable (unchanged) with depth 50. tcpNoDelay has no
  // rclcpp equivalent; the transport is DDS, not TCP.
  rclcpp::QoS sub_qos(50);
  status_sub = n->create_subscription<mower_msgs::msg::Status>("/mower/status", sub_qos, statusReceived);
  pose_sub = n->create_subscription<xbot_msgs::msg::AbsolutePose>("/xbot_positioning/xb_pose", sub_qos, poseReceived);
  odom_3d_sub = n->create_subscription<nav_msgs::msg::Odometry>("/xbot_positioning/odom_3d_out", sub_qos, odomReceived);
  joy_move_cmd = n->create_subscription<geometry_msgs::msg::Twist>("/joy_vel", sub_qos, joyVelReceived);
  joy_mower_cmd = n->create_subscription<std_msgs::msg::Float32>("/joy_mower", sub_qos, joyMowerReceived);
  action_sub = n->create_subscription<std_msgs::msg::String>("xbot/action", 10, actionReceived);
  action_ext_sub = n->create_subscription<xbot_msgs::msg::ActionData>("xbot/action_ext", 10, actionExtReceived);
  gnss_info_sub = n->create_subscription<xbot_msgs::msg::GNSSInfo>("xbot_driver_gps/gnss_info", 10, gnssInfoReceived);

  RCLCPP_INFO(lg(), "[mower_logic] Subscribed to all topics");
  high_level_control_srv = n->create_service<mower_msgs::srv::HighLevelControlSrv>("mower_service/high_level_control",
                                                                                   highLevelCommand);

  // The AsyncSpinner(1) replacement. MultiThreadedExecutor, 2 threads: the behaviour loop blocks in
  // service calls from the main thread, and a response must still be delivered — with a single
  // thread that wait deadlocks, which is the rclcpp failure mode the ROS 1 code never had because
  // ros::ServiceClient::call() used its own socket.
  executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
  executor->add_node(n->get_node_base_interface());
  spinThread = std::thread([] { executor->spin(); });
  spinStarted = true;

  rclcpp::Rate r(1.0);

  // Every startup wait below re-checks the context, and no entity is created after the context
  // went away. That is the mechanism-A fix, and the two-case test (interrupt during the wait,
  // interrupt after startup) is in the task's acceptance page.
  RCLCPP_INFO(lg(), "[mower_logic] Waiting for a status message");
  while (status_time.nanoseconds() == 0) {
    if (!nodeContext->is_valid()) {
      return finish(1);
    }
    r.sleep();
  }
  RCLCPP_INFO(lg(), "[mower_logic] Waiting for a pose message");
  while (pose_time.nanoseconds() == 0) {
    if (!nodeContext->is_valid()) {
      return finish(1);
    }
    r.sleep();
  }

  RCLCPP_INFO(lg(), "[mower_logic] Waiting for a odom message");
  while (odom_time.nanoseconds() == 0) {
    if (!nodeContext->is_valid()) {
      return finish(1);
    }
    r.sleep();
  }

  auto waitService = [&](auto& client, const char* what) -> bool {
    RCLCPP_INFO_STREAM(lg(), "[mower_logic] Waiting for " << what);
    if (!nodeContext->is_valid()) {
      return false;
    }
    if (!client.wait_for_service(std::chrono::seconds(60))) {
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] " << what << " not found.");
      return false;
    }
    return true;
  };

  if (!waitService(*emergencyClient, "emergency service")) {
    return finish(1);
  }
  if (!waitService(*pathClient, "path server")) {
    return finish(1);
  }
  if (!waitService(*mowClient, "mower service")) {
    return finish(1);
  }
  if (!waitService(*gpsClient, "gps service")) {
    return finish(1);
  }
  if (!waitService(*positioningClient, "positioning service")) {
    return finish(1);
  }
  if (!waitService(*getAreaClient, "map server")) {
    return finish(2);
  }
  if (!waitService(*getAreasClient, "map areas server")) {
    return finish(2);
  }
  if (!waitService(*dockingPointClient, "docking point server")) {
    return finish(2);
  }
  if (!waitService(*setNavPointClient, "nav point server")) {
    return finish(2);
  }
  if (!waitService(*clearNavPointClient, "clear nav point server")) {
    return finish(2);
  }

  RCLCPP_INFO(lg(), "[mower_logic] Waiting for navigation action servers");
  if (!nodeContext->is_valid()) {
    return finish(3);
  }
  if (!mbfClient->waitServer(std::chrono::seconds(60))) {
    RCLCPP_ERROR_STREAM(lg(), "[mower_logic] " << endpoints.compute_path_to_pose << " action server not found.");
    return finish(3);
  }
  if (!mbfClientExePath->waitServer(std::chrono::seconds(60))) {
    RCLCPP_ERROR_STREAM(lg(), "[mower_logic] " << endpoints.follow_path << " action server not found.");
    return finish(3);
  }

  RCLCPP_INFO(lg(), "[mower_logic] Waiting for mowing path progress server");
  if (!nodeContext->is_valid()) {
    return finish(3);
  }
  if (!pathProgressClient->wait_for_service(std::chrono::seconds(60))) {
    RCLCPP_ERROR(lg(), "[mower_logic] FTCLocalPlanner progress server not found.");
    return finish(3);
  }

  rclcpp::Time started = nowT();
  while ((nowT() - started).seconds() < 10.0) {
    if (!nodeContext->is_valid()) {
      return finish(1);
    }
    RCLCPP_INFO_STREAM(lg(), "[mower_logic] Waiting for an emergency status message");
    r.sleep();
    if (last_status.emergency) {
      RCLCPP_INFO_STREAM(lg(), "[mower_logic] Got emergency, resetting it");
      setEmergencyMode(false, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ALL,
                       "[mower_logic] Startup expected emergency reset", 0.0);
      break;
    }
  }

  if (!nodeContext->is_valid()) {
    return finish(1);
  }

  RCLCPP_INFO(lg(), "[mower_logic] registering actions");
  registerActions("mower_logic", rootActions);

  RCLCPP_INFO(lg(), "[mower_logic]  Got all servers, we can mow");

  rain_resume = last_rain_check = last_v_battery_check = nowT();
  for (int i = 0; i < 4; i++) {
    wheel_thermal_long[i].sum = 0.0;
    wheel_thermal_short[i].sum = 0.0;
  }
  safety_timer = n->create_wall_timer(std::chrono::milliseconds(500), checkSafety);
  ui_timer = n->create_wall_timer(std::chrono::milliseconds(1000), updateUI);

  // release emergency if it was set
  setEmergencyMode(false, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ALL,
                   "[mower_logic] Final startup emergency reset", 0.0);

  // initialise the shared state object to be passed into the behaviors
  auto shared_state = std::make_shared<sSharedState>();
  shared_state->active_semiautomatic_task = false;
  shared_state->semiautomatic_task_paused = false;

  // Behavior execution loop
  while (nodeContext->is_valid()) {
    if (currentBehavior != nullptr) {
      currentBehavior->start(last_config, shared_state);
      if (currentBehavior->redirect_joystick()) {
        // reset joystick mower power and command time until received
        joy_mower_power = 0;
        joy_mower_power_time = mower_logic::zeroTime();
      }
      Behavior* newBehavior = currentBehavior->execute();
      currentBehavior->exit();
      currentBehavior = newBehavior;
    } else {
      high_level_status.state_name = "NULL";
      high_level_status.state = mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_NULL;
      high_level_state_publisher->publish(high_level_status);
      // we have no defined behavior, set emergency
      RCLCPP_ERROR_STREAM(lg(), "[mower_logic] null behavior - emergency mode");
      setEmergencyMode(true, mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_BEHAVIOR, "[mower_logic] null behavior",
                       0.0);
      rclcpp::Rate null_rate(1.0);
      null_rate.sleep();
    }
  }

  return finish(0);
}

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const rclcpp::exceptions::RCLError& e) {
    // The context went away under an entity creation — the mechanism-A shape. Report and come out
    // through the same release path as every other exit.
    RCLCPP_ERROR(rclcpp::get_logger("mower_logic"), "[mower_logic] startup interrupted by an rcl error: %s",
                 e.message.c_str());
    return finish(4);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("mower_logic"), "[mower_logic] startup failed: %s", e.what());
    return finish(5);
  }
}
