//
// Created by Clemens Elflein on 15.03.22.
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
// ROS 2 (Jazzy) port of the simulation comms node. ROS 1 is not carried on this branch:
// this file is the ROS 2 version, and the ROS 1 version lives in git history and on the
// ROS 1 branch. There are no dual-compat conditionals here — see
// team/acceptance/M2.3/run.md for the list of mechanism changes, which are all one-way.
//
// Two includes the ROS 1 file carried and never used (dynamic_reconfigure/client.h and
// mower_logic/MowerLogicConfig.h) were dropped rather than ported: zero references in this
// file. The live dynamic_reconfigure client is in mower_comms.cpp, which is deferred.

#include <algorithm>
#include <bitset>
#include <chrono>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>

#include <contact_sensor_layer/msg/contact.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mower_msgs/msg/esc_status.hpp>
#include <mower_msgs/msg/high_level_status.hpp>
#include <mower_msgs/msg/status.hpp>
#include <mower_msgs/srv/emergency_mode_srv.hpp>
#include <mower_msgs/srv/high_level_control_srv.hpp>
#include <mower_msgs/srv/mower_control_srv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <xbot_positioning/srv/set_pose_srv.hpp>

namespace {
// ROS 1 had ros::Time::ZERO as the "no emergency expiry" sentinel. rclcpp has no such
// constant, so zero nanoseconds is the sentinel here and every test is explicit.
constexpr int64_t kNoExpiry = 0;

// Simulated blade shaft speed — a constant the simulator fabricates, not a reading from
// anything. A real STRIGA blade driven at this config's mower_power_max * mower_power
// (defaults 0.5 * 0.75 = 0.375) sits well above the 1000 rpm that mower_logic counts as
// "the blade is turning" while it is commanded on; 3000 at full power is the value chosen
// here for that envelope, and the only part the safety check can see is above-or-below its
// threshold. The ramp constant is sized for this node's 20 ms status tick (~0.6 s to full),
// so the shaft spins up over seconds rather than snapping.
constexpr double kBladeRpmAtFullPower = 3000.0;
constexpr double kBladeRpmRampPerTick = 60.0;

int64_t duration_to_ns(const builtin_interfaces::msg::Duration &d) {
  // ROS 1's Duration accepted fractional seconds; the message does not normalise, so a
  // caller may send nanosec >= 1e9. Sum rather than assume.
  return static_cast<int64_t>(d.sec) * 1000000000LL + d.nanosec;
}
}  // namespace

class MowerCommsSim : public rclcpp::Node {
 public:
  MowerCommsSim() : Node("mower_comms") {
    // The three parameters ROS 1 treated as mandatory stay mandatory: the node quits with
    // the same reason instead of running on a default.
    rcl_interfaces::msg::ParameterDescriptor required_param;
    required_param.read_only = true;
    this->declare_parameter("wheel_radius_m", rclcpp::PARAMETER_DOUBLE, required_param);
    this->declare_parameter("wheel_separation_m", rclcpp::PARAMETER_DOUBLE, required_param);
    this->declare_parameter("mower_esc_enabled", rclcpp::PARAMETER_BOOL, required_param);
    this->declare_parameter("cmd_vel_timout", 1.0);   // spelling kept: it is the deployed name
    this->declare_parameter("publish_mag", false);
    this->declare_parameter("initial_pose_x", 0.0);
    this->declare_parameter("initial_pose_y", 0.0);
    this->declare_parameter("initial_pose_z", 0.0);
    this->declare_parameter("initial_pose_yaw", 0.0);

    if (!this->get_parameter("wheel_radius_m", wheel_radius_m)) {
      RCLCPP_ERROR(this->get_logger(), "[mower_comms_sim] Wheel radius must be specified for odometry. Quitting.");
      throw std::runtime_error("wheel_radius_m not set");
    }
    if (!this->get_parameter("wheel_separation_m", wheel_separation_m)) {
      RCLCPP_ERROR(this->get_logger(), "[mower_comms_sim] Wheel separation must be specified for odometry. Quitting.");
      throw std::runtime_error("wheel_separation_m not set");
    }
    if (!this->get_parameter("mower_esc_enabled", mower_esc_enabled)) {
      RCLCPP_ERROR(this->get_logger(), "[mower_comms_sim] Mower ESC enabled parameter is not specified. Quitting.");
      throw std::runtime_error("mower_esc_enabled not set");
    }
    this->get_parameter("cmd_vel_timout", cmd_vel_timout);
    this->get_parameter("publish_mag", publish_mag);

    RCLCPP_INFO(this->get_logger(), "[mower_comms_sim] Wheel radius [m]: %f , separation [m]: %f", wheel_radius_m,
                wheel_separation_m);

    last_cmd_twist.linear.x = 0;
    last_cmd_twist.angular.z = 0;
    speed_mow = 0;

    status_pub = this->create_publisher<mower_msgs::msg::Status>("mower/status", 1);
    uss_pub = this->create_publisher<sensor_msgs::msg::Range>("mower/uss", 5);
    contact_pub = this->create_publisher<contact_sensor_layer::msg::Contact>("mower/bumper", 4);
    sensor_imu_pub = this->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 1);
    cmd_vel_safe_pub = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_safe", 1);
    measured_vel_pub = this->create_publisher<geometry_msgs::msg::TwistStamped>("mower/measured_vel", 1);

    positioning_client = this->create_client<xbot_positioning::srv::SetPoseSrv>("xbot_positioning/set_robot_pose");
    high_level_client = this->create_client<mower_msgs::srv::HighLevelControlSrv>("mower_service/high_level_control");

    mow_service = this->create_service<mower_msgs::srv::MowerControlSrv>(
        "mower_service/mow_enabled",
        std::bind(&MowerCommsSim::setMowEnabled, this, std::placeholders::_1, std::placeholders::_2));
    emergency_service = this->create_service<mower_msgs::srv::EmergencyModeSrv>(
        "mower_service/emergency",
        std::bind(&MowerCommsSim::setEmergencyMode, this, std::placeholders::_1, std::placeholders::_2));

    // ROS 1 depth 0 meant "infinite"; 100 is the practical ROS 2 equivalent.
    cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 100, std::bind(&MowerCommsSim::onCmdVelReceived, this, std::placeholders::_1));
    high_level_status_sub = this->create_subscription<mower_msgs::msg::HighLevelStatus>(
        "/mower_logic/current_state", 100, std::bind(&MowerCommsSim::highLevelStatusReceived, this, std::placeholders::_1));

    publish_timer = this->create_wall_timer(std::chrono::milliseconds(20),
                                            std::bind(&MowerCommsSim::publishActuatorsTimerTask, this));
    imu_timer = this->create_wall_timer(std::chrono::milliseconds(100),
                                        std::bind(&MowerCommsSim::handleLowLevelIMU, this));
  }

  void setInitialPose() {
    double x = 0, y = 0, z = 0, yaw = 0;
    this->get_parameter("initial_pose_x", x);
    this->get_parameter("initial_pose_y", y);
    this->get_parameter("initial_pose_z", z);
    this->get_parameter("initial_pose_yaw", yaw);
    setPose(x, y, z, yaw);
  }

  void shutdownActuators() {
    last_cmd_twist.linear.x = 0;
    last_cmd_twist.angular.z = 0;
    publishActuators();
  }

 private:
  bool isEmergency() {
    return emergency_high_level_bits > 0 || emergency_low_level_bits > 0;
  }

  bool isTemporaryEmergency() {
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (emergency_high_level_bits & (1 << bit) && emergency_high_level_end[bit] == kNoExpiry) {
        return false;
      }
    }
    return true && (emergency_low_level_bits == 1 << 6 || emergency_low_level_bits == 0);
  }

  void updateEmergencyBits() {
    const int64_t now_ns = this->get_clock()->now().nanoseconds();
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (emergency_high_level_bits & (1 << bit) && emergency_high_level_end[bit] != kNoExpiry &&
          emergency_high_level_end[bit] < now_ns) {
        RCLCPP_WARN(this->get_logger(), "[mower_comms_sim] Autoreset emergency bit %d having reason %s", bit,
                    emergency_high_level_reasons[bit].c_str());
        emergency_high_level_bits &= ~(1 << bit);
        emergency_high_level_end[bit] = kNoExpiry;
      }
    }
  }

  void publishActuators() {
    geometry_msgs::msg::Twist execute_vel;
    execute_vel.linear.x = last_cmd_twist.linear.x;
    execute_vel.angular.z = last_cmd_twist.angular.z;
    const int64_t now_ns = this->get_clock()->now().nanoseconds();
    // emergency or timeout -> send 0 speeds
    if (isEmergency()) {
      execute_vel.linear.x = 0;
      execute_vel.angular.z = 0;
      speed_mow = 0;
    }
    if (now_ns - last_cmd_twist_time_ns > static_cast<int64_t>(cmd_vel_timout * 1e9)) {
      execute_vel.linear.x = 0;
      execute_vel.angular.z = 0;
    }
    if (now_ns - last_cmd_twist_time_ns > 25LL * 1000000000LL) {
      execute_vel.linear.x = 0;
      execute_vel.angular.z = 0;
      speed_mow = 0;
    }

    last_cmd_vel_safe = execute_vel;
    cmd_vel_safe_pub->publish(execute_vel);
  }

  void fillEscStatus(mower_msgs::msg::ESCStatus &status) {
    status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OK;
    status.temperature_pcb = 45;
    status.temperature_motor = 40;
    status.rpm = 0;
    status.tacho = 0;
    status.current = 0;
  }

  void updateBladeRpm() {
    // The simulator's own blade state: speed_mow is set only by mower_service/mow_enabled
    // and is zeroed by emergency and by the cmd_vel timeout (publishActuators). A blade that
    // is not powered, and a blade ESC the launch declared disabled (mower_esc_enabled —
    // fed from the same OM_ENABLE_MOWER as the logic-side enable_mower), report zero.
    // The sign follows speed_mow (mow_direction), as a real shaft's rpm sign does.
    double target_rpm = 0.0;
    if (mower_esc_enabled && mower_enabled != 0) {
      target_rpm = kBladeRpmAtFullPower * static_cast<double>(speed_mow);
    }
    if (sim_blade_rpm < target_rpm) {
      sim_blade_rpm = std::min(target_rpm, sim_blade_rpm + kBladeRpmRampPerTick);
    } else if (sim_blade_rpm > target_rpm) {
      sim_blade_rpm = std::max(target_rpm, sim_blade_rpm - kBladeRpmRampPerTick);
    }
  }

  void publishStatus() {
    mower_msgs::msg::Status status_msg;
    status_msg.stamp = this->get_clock()->now();

    status_msg.mower_status = mower_msgs::msg::Status::MOWER_STATUS_OK;

    status_msg.raspberry_pi_power = true;
    status_msg.charging = false;
    // simulate low level board reaction to high level status IDLE
    status_msg.esc_power = last_high_level_status.state != mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_IDLE;
    status_msg.rain_detected = false;
    status_msg.uss_timeout = false;
    status_msg.imu_timeout = false;
    status_msg.battery_empty = false;
    status_msg.bms_timeout = false;
    status_msg.ll_timeout = false;
    // task-12: was a constant true. The real mower_comms reports the last state the logic
    // asked the board for (mower_comms.cpp: status_msg.mow_enabled = mower_enabled), and the
    // constant was half of the lie this task removes: a static blade reported as enabled.
    // Same field, same type — the value is now honest.
    status_msg.mow_enabled = mower_enabled != 0;

    for (int i = 0; i < 5; i++) {
      sensor_msgs::msg::Range range_msg;
      range_msg.header.stamp = this->get_clock()->now();
      std::ostringstream uss_frame_id;
      uss_frame_id << "uss_" << i;
      range_msg.header.frame_id = uss_frame_id.str();
      range_msg.range = 2.5;  // fake uss range
      range_msg.field_of_view = 60 * M_PI / 180;
      range_msg.min_range = 0.0;
      range_msg.max_range = 2.55;
      range_msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
      uss_pub->publish(range_msg);
    }

    for (int i = 0; i < 4; i++) {
      contact_sensor_layer::msg::Contact contact_msg;
      contact_msg.header.stamp = this->get_clock()->now();
      std::ostringstream contact_frame_id;
      contact_frame_id << "contact_" << i;
      contact_msg.header.frame_id = contact_frame_id.str();
      contact_msg.is_active = false;
      contact_pub->publish(contact_msg);
    }

    // overwrite emergency with the LL value.
    emergency_low_level_bits = 0;
    if (emergency_high_level_bits > 0) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "[mower_comms_sim] High Level Emergency. Bitmask: %d",
                            static_cast<int>(emergency_high_level_bits));
    }

    status_msg.emergency = isEmergency();
    status_msg.temporary_emergency = isTemporaryEmergency();

    status_msg.v_battery = 39.0;
    status_msg.v_charge = 0.0;
    status_msg.battery_current = 0.0;
    status_msg.battery_soc = 95;
    status_msg.battery_temperature = 20.0;
    status_msg.balancer_temperature = 20.0;

    fillEscStatus(status_msg.front_left_esc_status);
    fillEscStatus(status_msg.rear_left_esc_status);
    fillEscStatus(status_msg.front_right_esc_status);
    fillEscStatus(status_msg.rear_right_esc_status);
    fillEscStatus(status_msg.mow_esc_status);
    // The blade shaft is the one ESC this simulator models; the wheels' rotation is not
    // (their motion feeds odometry through the measured_vel path), so their rpm stays 0.
    // int16 rpm truncates toward zero — at a 60 rpm/tick ramp the truncation is below one
    // tick of the ramp and nothing in this tree reads sub-rpm precision.
    status_msg.mow_esc_status.rpm = static_cast<int16_t>(sim_blade_rpm);

    status_pub->publish(status_msg);

    sendWheelTickAndMeasuredTwist(status_msg.stamp);
  }

  void sendWheelTickAndMeasuredTwist(const builtin_interfaces::msg::Time &stamp) {
    geometry_msgs::msg::TwistStamped measured_wheel_tick_twist;
    measured_wheel_tick_twist.header.frame_id = "base_link";
    measured_wheel_tick_twist.header.stamp = stamp;
    measured_wheel_tick_twist.twist.linear.x = last_cmd_vel_safe.linear.x;
    measured_wheel_tick_twist.twist.angular.z = last_cmd_vel_safe.angular.z;

    measured_vel_pub->publish(measured_wheel_tick_twist);
  }

  void publishActuatorsTimerTask() {
    updateEmergencyBits();
    publishActuators();
    updateBladeRpm();
    publishStatus();
  }

  void setMowEnabled(const std::shared_ptr<mower_msgs::srv::MowerControlSrv::Request> req,
                     std::shared_ptr<mower_msgs::srv::MowerControlSrv::Response> res) {
    if (req->mow_enabled != mower_enabled) {
      RCLCPP_INFO(this->get_logger(), "[mower_comms_sim] setMowEnabled(en=%u, dir=%u)",
                  static_cast<unsigned>(req->mow_enabled), static_cast<unsigned>(req->mow_direction));
    }
    mower_enabled = req->mow_enabled;
    mower_direction = req->mow_direction;
    if (mower_enabled && !isEmergency()) {
      speed_mow = req->mow_direction ? req->mow_power : -req->mow_power;
    } else {
      speed_mow = 0;
    }
    // The response is empty: in ROS 1 the handler returned true, and in ROS 2 sending a
    // response is the success signal. There is no `success` field to set — the compiler
    // refused one when it was invented here.
  }

  void setEmergencyMode(const std::shared_ptr<mower_msgs::srv::EmergencyModeSrv::Request> req,
                        std::shared_ptr<mower_msgs::srv::EmergencyModeSrv::Response> res) {
    uint8_t emergency_bit = req->emergency_bit;
    uint8_t emergency_code = 1 << emergency_bit;
    if (emergency_bit == mower_msgs::srv::EmergencyModeSrv::Request::EMERGENCY_ALL) {
      RCLCPP_WARN(this->get_logger(), "[mower_comms_sim] Emergency ALL action");
      for (uint8_t bit = 0; bit < 8; bit++) {
        req->emergency_bit = bit;
        setEmergencyMode(req, res);
      }
      req->emergency_bit = mower_msgs::srv::EmergencyModeSrv::Request::EMERGENCY_ALL;
      return;
    }
    if (req->set_reset) {
      const int64_t dur_ns = duration_to_ns(req->duration);
      if (emergency_high_level_bits & emergency_code && emergency_high_level_end[emergency_bit] == kNoExpiry &&
          dur_ns != 0) {
        // active high level emergency has infinite duration, do not override it
        RCLCPP_WARN(this->get_logger(),
                    "[mower_comms_sim] Do not overide previous inifinite duration emergency with reason [%s]",
                    req->reason.c_str());
      } else {
        RCLCPP_ERROR(this->get_logger(), "[mower_comms_sim] Setting emergency bit %d with reason [%s] duration %.3f",
                     static_cast<int>(emergency_bit), req->reason.c_str(), dur_ns / 1e9);
        emergency_high_level_reasons[emergency_bit] = req->reason;
        emergency_high_level_end[emergency_bit] =
            dur_ns == 0 ? kNoExpiry : this->get_clock()->now().nanoseconds() + dur_ns;
      }
      emergency_high_level_bits |= emergency_code;
    } else {
      if (emergency_high_level_bits & emergency_code) {
        RCLCPP_WARN(this->get_logger(), "[mower_comms_sim] Clear emergency bit %d with reason [%s]",
                    static_cast<int>(emergency_bit), req->reason.c_str());
        emergency_high_level_reasons[emergency_bit] = req->reason;
        emergency_high_level_end[emergency_bit] = kNoExpiry;
      }
      emergency_high_level_bits &= ~emergency_code;
    }

    publishActuators();
  }

  void highLevelStatusReceived(const std::shared_ptr<mower_msgs::msg::HighLevelStatus> msg) {
    last_high_level_status = *msg;
  }

  void onCmdVelReceived(const std::shared_ptr<geometry_msgs::msg::Twist> msg) {
    last_cmd_twist = *msg;
    last_cmd_twist_time_ns = this->get_clock()->now().nanoseconds();
  }

  void handleLowLevelIMU() {
    sensor_imu_msg.header.stamp = this->get_clock()->now();
    // std_msgs/Header has no seq field in ROS 2; the ROS 1 file incremented one. Dropped,
    // and recorded — nothing in this tree reads header.seq.
    sensor_imu_msg.header.frame_id = "base_link";
    sensor_imu_msg.linear_acceleration.x = 0.0;
    sensor_imu_msg.linear_acceleration.y = 0.0;
    sensor_imu_msg.linear_acceleration.z = 9.8;
    sensor_imu_msg.angular_velocity.x = 0.0;
    sensor_imu_msg.angular_velocity.y = 0.0;
    sensor_imu_msg.angular_velocity.z = last_cmd_vel_safe.angular.z;

    sensor_imu_pub->publish(sensor_imu_msg);
  }

  void setPose(double x, double y, double z, double yaw) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);

    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation = tf2::toMsg(q);

    auto request = std::make_shared<xbot_positioning::srv::SetPoseSrv::Request>();
    request->robot_pose = pose;
    request->reason = "simulation";

    // ROS 1 polled positioningClient.exists() ten times at 1 Hz. wait_for_service is the
    // same loop with the same budget; the node still does not fail if the pose service
    // never appears, exactly as before.
    for (int i = 0; i < 10; i++) {
      if (positioning_client->wait_for_service(std::chrono::seconds(1))) {
        auto future = positioning_client->async_send_request(request);
        if (rclcpp::spin_until_future_complete(shared_from_this(), future, std::chrono::seconds(5)) ==
            rclcpp::FutureReturnCode::SUCCESS) {
          return;
        }
        RCLCPP_ERROR(this->get_logger(), "[mower_comms_sim] Error setting robot pose. Retrying.");
      } else {
        RCLCPP_INFO(this->get_logger(), "[mower_comms_sim] Waiting for robot pose service");
      }
    }
  }

  uint8_t emergency_high_level_bits = 0;
  std::string emergency_high_level_reasons[8] = {"", "", "", "", "", "", "", ""};
  int64_t emergency_high_level_end[8] = {kNoExpiry, kNoExpiry, kNoExpiry, kNoExpiry,
                                         kNoExpiry, kNoExpiry, kNoExpiry, kNoExpiry};

  uint8_t emergency_low_level_bits = 0;

  mower_msgs::msg::HighLevelStatus last_high_level_status;

  geometry_msgs::msg::Twist last_cmd_twist;
  int64_t last_cmd_twist_time_ns = 0;
  geometry_msgs::msg::Twist last_cmd_vel_safe;
  float speed_mow = 0;
  uint8_t mower_enabled = 0;
  uint8_t mower_direction = 0;
  // Simulated blade shaft speed, ramped once per status tick by updateBladeRpm(); see the
  // kBladeRpm* constants — the value is a simulator constant by construction, never a reading.
  double sim_blade_rpm = 0.0;

  double wheel_radius_m = 0.0;
  double wheel_separation_m = 0.0;
  double cmd_vel_timout = 0.0;
  bool publish_mag = false;

  bool mower_esc_enabled = false;

  sensor_msgs::msg::Imu sensor_imu_msg;

  rclcpp::Publisher<mower_msgs::msg::Status>::SharedPtr status_pub;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr sensor_imu_pub;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr uss_pub;
  rclcpp::Publisher<contact_sensor_layer::msg::Contact>::SharedPtr contact_pub;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_safe_pub;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr measured_vel_pub;

  rclcpp::Client<xbot_positioning::srv::SetPoseSrv>::SharedPtr positioning_client;
  rclcpp::Client<mower_msgs::srv::HighLevelControlSrv>::SharedPtr high_level_client;

  rclcpp::Service<mower_msgs::srv::MowerControlSrv>::SharedPtr mow_service;
  rclcpp::Service<mower_msgs::srv::EmergencyModeSrv>::SharedPtr emergency_service;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
  rclcpp::Subscription<mower_msgs::msg::HighLevelStatus>::SharedPtr high_level_status_sub;
  rclcpp::TimerBase::SharedPtr publish_timer;
  rclcpp::TimerBase::SharedPtr imu_timer;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<MowerCommsSim>();
    node->setInitialPose();
    rclcpp::spin(node);
    node->shutdownActuators();
  } catch (const std::exception &exc) {
    // The ROS 1 main returned 1 for a missing mandatory parameter; a thrown exception here
    // is caught and turned into the same non-zero exit rather than a stack trace.
    RCLCPP_ERROR(rclcpp::get_logger("mower_comms_sim"), "[mower_comms_sim] Refusing to start: %s", exc.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
