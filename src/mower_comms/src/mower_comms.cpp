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

//#define HOVERBOARD_ODOM

// ── ROS 2 port notes (H5, h5-brief §3.1; coordinator ruling 2026-12-09 on the config plane) ──
// The structure (globals, free functions, the LL read loop in main) is kept deliberately close
// to the ROS 1 original — this is the highest-safety package in the epic (README :21, ladder
// "highest safety stakes"), so the port is a translation, not a redesign. Every safety gate in
// publishActuators keeps its exact order and spelling (§2.1), including the typo'd parameter
// name cmd_vel_timout (§2.6).
//
// HOOK SITE 7 (design §4, task-63): the global `serial::Serial serial_port;` at :104 of the
// pre-port file becomes `std::unique_ptr<hwcomm_proxy::ISerialPort> serial_port` — composition
// only, the vendored library is never edited (H0 blob gate). The binary always constructs
// ProxySerial; ReplayPort is the test-only backend and is never referenced from this file.
// Read granularity stays per-byte: the loop issues read(1) per iteration (§0.3 per-byte ruling,
// coalescing banked under the owner-veto path Ⓥ1).
//
// THE CONFIG PLANE (coordinator ruling, adopting the H1-blessed shape): the ROS 1
// dynamic_reconfigure client (:1169 at the pre-port file) has no Jazzy counterpart — H1 removed
// the server with it (MowerLogicConfig.h header note, mower_logic.cpp:262). What replaces it is
// an rclcpp::AsyncParametersClient to the /mower_logic node's parameter services: startup
// batch-fetch of the 61 cfg names, refetch on /parameter_events filtered to that node (the
// reconfigureCB push-equivalent), all calls async — a synchronous parameter read on the
// executor thread aborted a process once before and `respawn` hid it (mower_logic README:265-273,
// PORT-NOTES §4; cited here per the ruling). The :976 setConfiguration WRITE-BACK KEEPS, as
// set_parameters on the same client; a refusal from the parameter store is logged per name,
// non-fatal — the C-series refusal discipline.
//
// Shutdown shape (H4's rc-134 lesson): every exit path releases the node's endpoints and the
// node itself before rclcpp::shutdown(), so nothing outlives the context.

#include "HoverboardDrive.hpp"
#include "ODriveDrive.hpp"

#include <mower_msgs/msg/status.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <contact_sensor_layer/msg/contact.hpp>

#include <hwcomm_proxy/i_serial_port.h>
#include <hwcomm_proxy/proxy_serial.h>

#include <xesc_driver/xesc_driver.h>
#include <xesc_msgs/msg/xesc_state_stamped.hpp>

#include <algorithm>
#include <atomic>
#include <bitset>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <future>
#include <memory>
#include <sstream>
#include <thread>
#include <vector>

#include "COBS.h"
#include "boost/crc.hpp"
#include "ll_datatypes.h"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>

#include "mower_logic/MowerLogicConfig.h"
#include <mower_msgs/srv/emergency_mode_srv.hpp>
#include <mower_msgs/srv/high_level_control_srv.hpp>
#include <mower_msgs/msg/high_level_status.hpp>
#include <mower_msgs/srv/mower_control_srv.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>

#define LL_PORT_BAUD_RATE 115200

rclcpp::Node::SharedPtr node;  // the global handle the ROS 1 `n` maps to

rclcpp::Publisher<mower_msgs::msg::Status>::SharedPtr status_pub;

rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr sensor_imu_pub;
rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr sensor_mag_pub;
rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr uss_pub;
rclcpp::Publisher<contact_sensor_layer::msg::Contact>::SharedPtr contact_pub;

rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_safe_pub;
rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr measured_vel_pub;

COBS cobs;

// A default-constructed rclcpp::Time carries RCL_SYSTEM_TIME; every zero-stamp in this file is
// compared against the NODE CLOCK (RCL_ROS_TIME) — Jazzy's Time operators throw on a source
// mismatch ("can't subtract times with different time sources [1 != 2]", reproduced at
// acceptance/H5/raw/35). All zero/initial Time stamps are therefore built ROS-sourced.
rclcpp::Time zeroRosTime() { return rclcpp::Time(0, 0, RCL_ROS_TIME); }

// 8 bits of high level emergency set/reset in ROS
uint8_t emergency_high_level_bits = 0;
std::string emergency_high_level_reasons[] = {"", "", "", "", "", "", "", ""};
rclcpp::Time emergency_high_level_end[] = {zeroRosTime(), zeroRosTime(), zeroRosTime(), zeroRosTime(),
                                           zeroRosTime(), zeroRosTime(), zeroRosTime(), zeroRosTime()};

// True, if the LL board thinks there should be an emergency
uint8_t emergency_low_level_bits = 0;

// True, if we can send to the low level board
bool allow_send = false;

// Current speeds (duty cycle) for the three ESCs
geometry_msgs::msg::Twist last_cmd_twist;
rclcpp::Time last_cmd_twist_time = zeroRosTime();
float speed_mow = 0;
uint8_t mower_enabled = 0;
uint8_t mower_direction = 0;

// Ticks / m and wheel distance for this robot
double wheel_radius_m = 0.0;
double wheel_separation_m = 0.0;
double cmd_vel_timout = 0.0;
bool publish_mag = false;

bool mower_esc_enabled = false;

// LL/HL configuration

// The configuration client to /mower_logic (ruling A; see the header note): parameters client,
// not a DR client, because H1's port carries the 61 names as plain node parameters
// (include/mower_logic/MowerLogicConfig.h).
std::shared_ptr<rclcpp::AsyncParametersClient> reconfigClient;
rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr logic_param_events_sub;
std::atomic<bool> logic_config_fetched{false};   // set once the first batch-read answered
mower_logic::MowerLogicConfig mower_logic_config;

// Serial port and buffer for the low level connection
// HOOK SITE 7: seam type, composition-only (design §4; §0.3 per-byte ruling stands with it).
std::unique_ptr<hwcomm_proxy::ISerialPort> serial_port;
uint8_t out_buf[1000];

boost::crc_ccitt_type crc;

// mower_msgs::msg::HighLevelStatus last_high_level_status;
// rclcpp::Time last_high_level_status_time(0.0);

xesc_driver::XescDriver *mow_xesc_interface;
std::unique_ptr<DriveInterface> wheel_drive;

#ifdef HOVERBOARD_ODOM
  nav_msgs::msg::Odometry last_rear_odom;
  nav_msgs::msg::Odometry last_front_odom;
#endif
xesc_msgs::msg::XescStateStamped last_mow_status;

double prev_wheel_pos_rl, prev_wheel_pos_fl, prev_wheel_pos_rr, prev_wheel_pos_fr;
rclcpp::Time prev_wheel_pos_stamp = zeroRosTime();

bool has_prev_wheel_tick_msg= false;

std::mutex ll_status_mutex;
struct ll_status last_ll_status = {0};
rclcpp::Time last_ll_status_time = zeroRosTime();
rclcpp::Time last_ll_status_processed_time = zeroRosTime();
rclcpp::Time last_ll_status_esc_enabled = zeroRosTime();
rclcpp::Time last_uss_probe_time[USS_COUNT];

int contact_mode[CONTACT_COUNT];
int emebrgncy_bit_position[] = {EMERGENCY_CONTACT1_BIT, EMERGENCY_CONTACT2_BIT, EMERGENCY_CONTACT3_BIT, EMERGENCY_CONTACT4_BIT};
int kill_switch_emergeny_mask = 0;
int latch_contact_mask = 0;

// Sensorboard uptime monitoring
uint32_t last_sensorboard_uptime = 0;
bool sensorboard_uptime_initialized = false;

sensor_msgs::msg::MagneticField sensor_mag_msg;
sensor_msgs::msg::Imu sensor_imu_msg;
double imu_gyro_multiplier[] = {0.0, 0.0, 0.0};
int imu_gyro_idx[] = {-1, -1, -1};
double imu_accel_multiplier[] = {0.0, 0.0, 0.0};
int imu_accel_idx[] = {-1, -1, -1};

rclcpp::Client<mower_msgs::srv::HighLevelControlSrv>::SharedPtr highLevelClient;  // dead in ROS 1 too (only commented call sites)

// The handles main() keeps alive (ROS 1 kept them as locals in main; hoisting them to the
// globals block is the mechanical equivalent that lets EVERY exit path release them before
// rclcpp::shutdown() — the H4 rc-134 discipline: rclcpp::shutdown with endpoints alive aborts
// teardown with exit 134).
rclcpp::Service<mower_msgs::srv::MowerControlSrv>::SharedPtr mow_service;
rclcpp::Service<mower_msgs::srv::EmergencyModeSrv>::SharedPtr emergency_service;
rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
rclcpp::Subscription<mower_msgs::msg::HighLevelStatus>::SharedPtr high_level_status_sub;
rclcpp::TimerBase::SharedPtr publish_timer, uptime_timer, config_retry_timer;
#ifdef HOVERBOARD_ODOM
rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr rear_odom_sub, front_odom_sub;
#endif

void releaseAll() {
  if (publish_timer) publish_timer->cancel();
  if (uptime_timer) uptime_timer->cancel();
  if (config_retry_timer) config_retry_timer->cancel();
  logic_param_events_sub.reset();
  cmd_vel_sub.reset();
  high_level_status_sub.reset();
#ifdef HOVERBOARD_ODOM
  rear_odom_sub.reset();
  front_odom_sub.reset();
#endif
  emergency_service.reset();
  mow_service.reset();
  highLevelClient.reset();
  if (wheel_drive) wheel_drive->release();
  measured_vel_pub.reset();
  cmd_vel_safe_pub.reset();
  sensor_mag_pub.reset();
  sensor_imu_pub.reset();
  contact_pub.reset();
  uss_pub.reset();
  status_pub.reset();
  reconfigClient.reset();
}

void sendWheelTickAndMeasuredTwist(const rclcpp::Time& stamp);

rclcpp::Time nowTime() {  // ros::Time::now() equivalence: the node clock (follows use_sim_time)
  return node->get_clock()->now();
}

void sendLLMessage(uint8_t *msg, size_t size) {
  crc.reset();
  crc.process_bytes(msg, size - 2);
  unsigned short crcVal = crc.checksum();
  msg[size - 1] = (crcVal >> 8) & 0xFF;
  msg[size - 2] = crcVal & 0xFF;

  // Print full message as hex bytes
  //std::string hex_str;
  //for (size_t i = 0; i < size; i++) {
  //  char buf[4];
  //  snprintf(buf, sizeof(buf), "%02X ", msg[i]);
  //  hex_str += buf;
  //}
  //RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] sendLL [" << hex_str << "] type=0x"
  //      << std::hex << (int)msg[0] << " crc=0x" << (int)crcVal << std::dec);

  size_t encoded_size = cobs.encode(msg, size, out_buf);
  out_buf[encoded_size] = 0;
  encoded_size++;

  if (serial_port->isOpen() && allow_send) {
    try {
      // Seam write takes the whole encoded frame in ONE call (§2.3): the tap exports it as one
      // write record; the frame, not the byte, is the write-side unit at this site.
      serial_port->write(std::vector<uint8_t>(out_buf, out_buf + encoded_size));
    } catch (std::exception &e) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Error writing to serial port");
    }
  }
}

bool isEmergency() {
  return emergency_high_level_bits > 0 || emergency_low_level_bits > 0;
}

bool isTemporaryEmergency() {
  for (uint8_t bit = 0; bit < 8; bit++) {
    if (emergency_high_level_bits & (1 << bit) && emergency_high_level_end[bit].nanoseconds() == 0) {
      return false;
    }
  }
  return true && (emergency_low_level_bits == 1<<EMERGENCY_HIGH_LEVEL || emergency_low_level_bits == 0);
}

void updateEmergencyBits() {
  for (uint8_t bit = 0; bit < 8; bit++) {
    if (emergency_high_level_bits & (1 << bit) && emergency_high_level_end[bit].nanoseconds() != 0 &&
        emergency_high_level_end[bit] < nowTime()) {
      RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Autoreset emergency bit " << bit << " having reason "
                                                               << emergency_high_level_reasons[bit]);
      emergency_high_level_bits &= ~(1 << bit);
      emergency_high_level_end[bit] = zeroRosTime();
    }
  }

  uint8_t curr_kill_switch_em_bits = last_ll_status.emergency_bitmask & kill_switch_emergeny_mask;

// old, esc emergency reset only bahavior
//  if (curr_kill_switch_em_bits > 0 &&
//      (emergency_high_level_bits & (1 << mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ESC)) > 0) {
//    RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms]  Autoreset ESC emergency due to Emergency Button 1 pressed");
//    emergency_high_level_bits &= ~(1 << mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ESC);
//    emergency_high_level_end[mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ESC] = rclcpp::Time(0);
//  }


  // Kill switch press (1->0 in emergency_bitmask) clears all HL emergency bits
  static uint8_t prev_kill_switch_em_bits = 0;
  if ((~curr_kill_switch_em_bits & prev_kill_switch_em_bits) 
  && emergency_high_level_bits) {
    RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Kill switch pressed, resetting all HL emergency bits");
    for (uint8_t bit = 0; bit < 8; bit++) {
      emergency_high_level_reasons[bit] = "";
      emergency_high_level_end[bit] = zeroRosTime();
    }
    emergency_high_level_bits = 0;
  }
  prev_kill_switch_em_bits = curr_kill_switch_em_bits;
}

void publishActuators() {
  rclcpp::Time now = nowTime();
  geometry_msgs::msg::Twist execute_vel;
  execute_vel.linear.x = last_cmd_twist.linear.x;
  execute_vel.angular.z = last_cmd_twist.angular.z;
  // emergency or timeout -> send 0 speeds
  if (isEmergency()) {
    // TODO: publish speed topic?
    execute_vel.linear.x = 0;
    execute_vel.angular.z = 0;
    speed_mow = 0;
  }
  if (now - last_cmd_twist_time > rclcpp::Duration::from_seconds(cmd_vel_timout)) {
    // TODO: publish speed topic?
    execute_vel.linear.x = 0;
    execute_vel.angular.z = 0;
  }
  if (now - last_cmd_twist_time > rclcpp::Duration::from_seconds(25.0)) {
    // TODO: publish speed topic?
    execute_vel.linear.x = 0;
    execute_vel.angular.z = 0;
    speed_mow = 0;
  }

  if (mow_xesc_interface) {
    mow_xesc_interface->setDutyCycle(speed_mow);
  }
  cmd_vel_safe_pub->publish(execute_vel);

  // Reset velocity integrator when robot is idle (zero commanded velocity)
  {
    static rclcpp::Time zero_vel_start = zeroRosTime();
    static rclcpp::Time last_integrator_reset = zeroRosTime();
    static constexpr double INTEGRATOR_RESET_INTERVAL_SEC = 10.0;

    bool is_zero_vel = (execute_vel.linear.x == 0.0 && execute_vel.angular.z == 0.0);

    if (is_zero_vel) {
        if (zero_vel_start.nanoseconds() == 0) zero_vel_start = now;
        
        double idle_elapsed = (now - zero_vel_start).seconds();
        double since_reset = last_integrator_reset.nanoseconds() == 0
            ? std::numeric_limits<double>::max()
            : (now - last_integrator_reset).seconds();
        
        if (idle_elapsed >= INTEGRATOR_RESET_INTERVAL_SEC && since_reset >= INTEGRATOR_RESET_INTERVAL_SEC) {
            RCLCPP_INFO(node->get_logger(), "[mower_comms] Velocity integrator reset on all wheels");
            wheel_drive->resetVelocityIntegrators();
            last_integrator_reset = now;
        }
    } else {
        zero_vel_start = now;
        last_integrator_reset = now;
    }
  }

  struct ll_heartbeat heartbeat = {.type = PACKET_ID_LL_HEARTBEAT,
                                   // send high level emergency bits
                                   .power_request = (POWER_REQUEST_BITS_ON << (POWER_REQUEST_POWER_RAIL<<1)) | 
                                                    (POWER_REQUEST_BITS_ON << (POWER_REQUEST_MOTOR<<1)) |
                                                    (POWER_REQUEST_BITS_ON << (POWER_REQUEST_LED<<1)) |
                                                    (POWER_REQUEST_BITS_ON << (POWER_REQUEST_RESERVED<<1)),
                                   .emergency_high_level = emergency_high_level_bits};
  sendLLMessage((uint8_t *)&heartbeat, sizeof(struct ll_heartbeat));
}

void convertXescStatus(bool esc_power, xesc_msgs::msg::XescStateStamped &vesc_status,
                       mower_msgs::msg::ESCStatus &ros_esc_status) {
  uint8_t statusNoTemperatures = vesc_status.state.fault_code & ~(xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_MOTOR |
                                                                  xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_PCB);

  if (!esc_power || (nowTime() - last_ll_status_esc_enabled).seconds() < 5.0) {
    // report esc off status when disabled or started less than 5 seconds ago to prevent report disconnected status
    ros_esc_status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OFF;
  } else if (vesc_status.state.connection_state != xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_CONNECTED &&
             vesc_status.state.connection_state !=
                 xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_CONNECTED_INCOMPATIBLE_FW) {
    // ESC is disconnected
    ros_esc_status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_DISCONNECTED;
  } else if (statusNoTemperatures) {
    RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "[mower_comms] xESC controller fault code: " << vesc_status.state.fault_code);
    // ESC has a fault
    ros_esc_status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_ERROR;
  } else {
    // ESC is OK
    ros_esc_status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OK;

    // If evrything looks ok at the moment, check temperatures
    if (vesc_status.state.fault_code & xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_PCB) {
      ros_esc_status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED;
    }
    if (vesc_status.state.fault_code & xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_MOTOR) {
      ros_esc_status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED;
    }
  }

  ros_esc_status.tacho = vesc_status.state.tacho;
  ros_esc_status.rpm = vesc_status.state.rpm;
  ros_esc_status.current = vesc_status.state.current_input;
  ros_esc_status.temperature_motor = vesc_status.state.temperature_motor;
  ros_esc_status.temperature_pcb = vesc_status.state.temperature_pcb;
}

void publishSensors() {
  size_t ll_packet_size_uart_bits = sizeof(last_ll_status)*10;
  double ll_transfer_time_sec = ((double)ll_packet_size_uart_bits) / LL_PORT_BAUD_RATE;

  for (int i = 0; i < USS_COUNT; i++) {
    sensor_msgs::msg::Range range_msg;

    if (last_ll_status.uss_age_ms[i] > 500) {
      //we have missing uss probe. publish dummy max distance reading after 500ms
      rclcpp::Time dummy_probe_time = last_ll_status_time - rclcpp::Duration::from_seconds(0.25);//publish stamp 250ms past
      double dummy_probe_diff_s = (dummy_probe_time - last_uss_probe_time[i]).seconds();
      //skip publish to frequently
      if(abs(dummy_probe_diff_s)<0.5) {
        continue;
      }
      last_uss_probe_time[i] = dummy_probe_time;
      range_msg.range = 2.55;//fixed 2.55 range 
      //continue;
    } else {
      rclcpp::Time uss_probe_time = last_ll_status_time - rclcpp::Duration::from_seconds( 
                                    ((double)last_ll_status.uss_age_ms[i])/1000 //probe age reported by sensorboard
                                    + ll_transfer_time_sec) ;//mimimum packet transfer time
      double uss_probe_diff_s = (uss_probe_time - last_uss_probe_time[i]).seconds();
      //skip same readings. exepcted rate of uss measurement is 4-5Hz, 50ms is very conservative
      if(abs(uss_probe_diff_s)<0.05) {
        continue;
      }
      last_uss_probe_time[i] = uss_probe_time;
      range_msg.range = ((float)last_ll_status.uss_ranges_cm[i])/100;
    }

    range_msg.header.stamp = last_uss_probe_time[i];

    std::ostringstream uss_frame_id;
    uss_frame_id << "uss_" << i;
    range_msg.header.frame_id=uss_frame_id.str();
    range_msg.field_of_view = 60 * M_PI / 180;
    range_msg.min_range=0.0;
    range_msg.max_range=2.55;
    range_msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    uss_pub->publish(range_msg);
  }

  for (int i=0;i<CONTACT_COUNT;i++) {
    if (contact_mode[i]!=ContactMode::MONITOR) {
      continue;
    }
    contact_sensor_layer::msg::Contact contact_msg;
    contact_msg.header.stamp = last_ll_status_time;
    std::ostringstream contact_frame_id;
    contact_frame_id << "contact_" << i;
    contact_msg.header.frame_id = contact_frame_id.str();
    contact_msg.is_active = last_ll_status.contacts & (1 << i);
    contact_pub->publish(contact_msg);
  }
}

void publishStatus() {
  mower_msgs::msg::Status status_msg;
  status_msg.stamp = nowTime();

  if (last_ll_status.status_bitmask & (1 << STATUS_INIT_BIT)) {
    // LL OK, fill the message
    status_msg.mower_status = mower_msgs::msg::Status::MOWER_STATUS_OK;
  } else {
    // LL initializing
    status_msg.mower_status = mower_msgs::msg::Status::MOWER_STATUS_INITIALIZING;
  }
  double llAge = (rclcpp::Time(status_msg.stamp) - last_ll_status_time).seconds();
  double imuAge = (rclcpp::Time(status_msg.stamp) - rclcpp::Time(sensor_imu_msg.header.stamp)).seconds();

  status_msg.raspberry_pi_power = (last_ll_status.status_bitmask & (1 << STATUS_POWER_RAIL_BIT)) != 0;
  status_msg.charging = (last_ll_status.status_bitmask & (1 << STATUS_CHARGING_BIT)) != 0;
  status_msg.esc_power = (last_ll_status.status_bitmask & (1 << STATUS_ESC_ENABLED_BIT)) != 0;
  status_msg.rain_detected = (last_ll_status.status_bitmask & (1 << STATUS_RAIN_BIT)) != 0;
  status_msg.uss_timeout = (last_ll_status.status_bitmask & (1 << STATUS_USS_TIMEOUT_BIT)) != 0;
  status_msg.imu_timeout = imuAge > 0.2 || (last_ll_status.status_bitmask & (1 << STATUS_IMU_TIMEOUT_BIT)) != 0;
  status_msg.battery_empty = (last_ll_status.status_bitmask & (1 << STATUS_BATTERY_EMPTY_BIT)) != 0;
  status_msg.bms_timeout = (last_ll_status.status_bitmask & (1 << STATUS_BMS_TIMEOUT_BIT)) != 0;
  status_msg.ll_timeout = llAge > 1.0;
  status_msg.mow_enabled = mower_enabled;
  if(status_msg.imu_timeout || status_msg.ll_timeout) {
    RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "[mower_comms] IMU ("<< ((int)status_msg.imu_timeout) <<") or LL ("<<((int)status_msg.ll_timeout)<<") timeout");
  }

  //update to uss and contact comes only from last_ll_status. no need to update if no new last_ll_status
  if(last_ll_status_processed_time!=last_ll_status_time) {
    publishSensors();
  }

  // Latched bumper emergency: set HL bit 7 when any L-mode contact active
  if (last_ll_status.contacts & latch_contact_mask) {
    if(mower_logic_config.sensor_behavior != 0) {
      emergency_high_level_bits |= (1 << mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_7);
    }
  }

  // overwrite emergency with the LL value.
  emergency_low_level_bits = last_ll_status.emergency_bitmask;
  if (emergency_low_level_bits > 0) {
    RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "[mower_comms] Low Level Emergency. Bitmask: " << (int)last_ll_status.emergency_bitmask
                                                                            << " Age " << llAge << "s");
  }
  if (emergency_high_level_bits > 0) {
    RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "[mower_comms] High Level Emergency. Bitmask: " << (int)emergency_high_level_bits);
  }

  // True, if high or low level emergency condition is present
  status_msg.emergency = isEmergency();
  status_msg.temporary_emergency = isTemporaryEmergency();
  status_msg.emergency_low_level = emergency_low_level_bits;
  status_msg.emergency_high_level = emergency_high_level_bits;

  status_msg.v_battery = last_ll_status.v_battery;
  status_msg.v_charge = last_ll_status.v_charge;
  status_msg.battery_current = last_ll_status.battery_current;
  status_msg.battery_soc = last_ll_status.battery_soc;
  status_msg.battery_temperature=last_ll_status.battery_temperature;
  status_msg.balancer_temperature=last_ll_status.balancer_temperature;

  if (mow_xesc_interface && status_msg.esc_power) {
    mow_xesc_interface->getStatus(last_mow_status);
  } else {
    last_mow_status.header.stamp = nowTime();
    last_mow_status.state.connection_state = xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_DISCONNECTED;
  }

  convertXescStatus(status_msg.esc_power, last_mow_status, status_msg.mow_esc_status);
  wheel_drive->getESCStatus(WheelId::REAR_LEFT,   status_msg.esc_power, last_ll_status_esc_enabled, status_msg.rear_left_esc_status);
  wheel_drive->getESCStatus(WheelId::REAR_RIGHT,  status_msg.esc_power, last_ll_status_esc_enabled, status_msg.rear_right_esc_status);
  wheel_drive->getESCStatus(WheelId::FRONT_LEFT,  status_msg.esc_power, last_ll_status_esc_enabled, status_msg.front_left_esc_status);
  wheel_drive->getESCStatus(WheelId::FRONT_RIGHT, status_msg.esc_power, last_ll_status_esc_enabled, status_msg.front_right_esc_status);

  // publish LL message
  uint8_t rear_status_age_s_uint8_t  = wheel_drive->getAxleStatusAge(WheelId::REAR_LEFT,  WheelId::REAR_RIGHT);
  uint8_t front_status_age_s_uint8_t = wheel_drive->getAxleStatusAge(WheelId::FRONT_LEFT, WheelId::FRONT_RIGHT);

  double mow_status_age_s_double = (nowTime() - rclcpp::Time(last_mow_status.header.stamp)).seconds();
  uint8_t mow_status_age_s_uint8_t = mow_status_age_s_double;
  if (mow_status_age_s_double > UINT8_MAX ||
      last_mow_status.state.connection_state == xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_DISCONNECTED) {
    mow_status_age_s_uint8_t = UINT8_MAX;
  }

  struct ll_motor_state ll_motor_state = {
      .type = PACKET_ID_LL_MOTOR_STATE,
      .status = {
         static_cast<uint16_t>(status_msg.rear_left_esc_status.xesc_status  | status_msg.rear_right_esc_status.xesc_status),
         static_cast<uint16_t>(status_msg.front_left_esc_status.xesc_status | status_msg.front_right_esc_status.xesc_status),
         last_mow_status.state.fault_code
      },
      .status_age_s = {rear_status_age_s_uint8_t, front_status_age_s_uint8_t, mow_status_age_s_uint8_t}
  };

  sendLLMessage((uint8_t *)&ll_motor_state, sizeof(struct ll_motor_state));

  status_pub->publish(status_msg);
  sendWheelTickAndMeasuredTwist(rclcpp::Time(status_msg.stamp));

  last_ll_status_processed_time = last_ll_status_time;
}

void sendWheelTickAndMeasuredTwist(const rclcpp::Time& stamp) {

  double dt = (stamp - prev_wheel_pos_stamp).seconds();
  double rl = wheel_drive->getWheelPosition(WheelId::REAR_LEFT);
  double fl = wheel_drive->getWheelPosition(WheelId::FRONT_LEFT);
  double rr = wheel_drive->getWheelPosition(WheelId::REAR_RIGHT);
  double fr = wheel_drive->getWheelPosition(WheelId::FRONT_RIGHT);

  double rl_delta_rad = rl - prev_wheel_pos_rl;
  double fl_delta_rad = fl - prev_wheel_pos_fl;
  double rr_delta_rad = rr - prev_wheel_pos_rr;
  double fr_delta_rad = fr - prev_wheel_pos_fr;

  prev_wheel_pos_stamp = stamp;
  prev_wheel_pos_rl = rl;
  prev_wheel_pos_fl = fl;
  prev_wheel_pos_rr = rr;
  prev_wheel_pos_fr = fr;

  //prev_wheel_tick_msg = wheel_tick_msg;
  if (!has_prev_wheel_tick_msg) {
    has_prev_wheel_tick_msg = true;
    return;
  }


  double d_wheel_l_rad = (rl_delta_rad + fl_delta_rad) / 2;
  double d_wheel_r_rad = (rr_delta_rad + fr_delta_rad) / 2;

  double d_wheel_l = d_wheel_l_rad * wheel_radius_m;
  double d_wheel_r = d_wheel_r_rad * wheel_radius_m;

  double d_linear = (d_wheel_r + d_wheel_l) / 2.0;
  double d_angular = (d_wheel_r - d_wheel_l) / wheel_separation_m;
  geometry_msgs::msg::TwistStamped measured_wheel_tick_twist;
  measured_wheel_tick_twist.header.frame_id = "base_link";
  measured_wheel_tick_twist.header.stamp = stamp;
  measured_wheel_tick_twist.twist.linear.x = d_linear/dt;
  measured_wheel_tick_twist.twist.angular.z = d_angular/dt;

  measured_vel_pub->publish(measured_wheel_tick_twist);

  #ifdef HOVERBOARD_ODOM
    geometry_msgs::msg::TwistStamped measured_odom_twist;
    measured_odom_twist.header.frame_id = "base_link";
    measured_odom_twist.header.stamp = stamp;
    measured_odom_twist.twist.linear.x = (last_rear_odom.twist.twist.linear.x + last_front_odom.twist.twist.linear.x)/2;
    measured_odom_twist.twist.angular.z = (last_rear_odom.twist.twist.angular.z + last_front_odom.twist.twist.angular.z)/2;
    //measured_vel_pub->publish(measured_odom_twist);
  #endif

  //RCLCPP_INFO(node->get_logger(), "[mower_comms] WheelTickTwist %+5.3f %+5.3f OdomTwist %+5.3f %+5.3f",
  //  measured_wheel_tick_twist.twist.linear.x,measured_wheel_tick_twist.twist.angular.z,
  //  measured_odom_twist.twist.linear.x,measured_odom_twist.twist.angular.z);
}

/*std::string getHallConfigsString(const HallConfig *hall_configs, const size_t size) {
  std::string str;

  // Parse hall_configs and build a readable string
  for (size_t i = 0; i < size; i++) {
    if (str.length()) str.append(", ");
    if (hall_configs->active_low) str.append("!");
    switch (HallMode::OFF) {
      case HallMode::OFF: str.append("I"); break;
      case HallMode::LIFT_TILT: str.append("L"); break;
      case HallMode::STOP: str.append("S"); break;
      case HallMode::UNDEFINED: str.append("U"); break;
      default: break;
    }
    hall_configs++;
  }

  return str;
}*/

void  publishLowLevelConfig(const uint8_t address,const uint8_t address2,const ConfigValue value) {
  uint8_t type = (address >= ConfigAddress::END)
      ? PACKET_ID_LL_HIGH_LEVEL_CONFIG_GET
      : PACKET_ID_LL_HIGH_LEVEL_CONFIG_SET;
  struct ll_high_level_config ll_config = {
      .type = type,
      .address = address,
      .address2 = address2,
      .value = value};
  RCLCPP_INFO(node->get_logger(), "[mower_comms] Sending LL config %d,%d=%d type=%s",
    (int)ll_config.address,(int)ll_config.address2,(int)ll_config.value.int32Value,
    type == PACKET_ID_LL_HIGH_LEVEL_CONFIG_GET ? "GET" : "SET");
  sendLLMessage((uint8_t *)&ll_config, sizeof(struct ll_high_level_config));
}

struct AddressAndValue {
  uint8_t address;
  uint8_t address2;//3 bits actually
  ConfigValue value;
};

const char* restartReasonToString(uint8_t r) {
    switch(r) {
        case 0: return "Unknown";
        case 1: return "Power-On";
        case 2: return "Run-Pin";
        case 3: return "Soft-Reset";
        case 4: return "Watchdog";
        case 5: return "Debug";
        case 6: return "Glitch";
        case 7: return "Brownout";
        default: return "Invalid";
    }
}

// Push the whole in-process config back to /mower_logic (the ROS 1
// reconfigClient->setConfiguration(:976) equivalent — KEEPS per the coordinator ruling).
// Async-only, per mower_logic README:265-273. A refused name is a NAMED, non-fatal refusal:
// the store answers per-parameter results (rcl_interfaces SetParametersResult) and each failed
// one is logged by name — the C-series refusal discipline; the node keeps running, because the
// write-back path already could fail in ROS 1 (an unreachable config server) without stopping
// the safety loop.
void writeConfigToLogic() {
  std::vector<rclcpp::Parameter> params;
  params.reserve(mower_logic::parameterCount());
  for (const auto &p : mower_logic::intParams())
    params.emplace_back(p.name, static_cast<int64_t>(mower_logic_config.*(p.field)));
  for (const auto &p : mower_logic::dblParams())
    params.emplace_back(p.name, mower_logic_config.*(p.field));
  for (const auto &p : mower_logic::boolParams())
    params.emplace_back(p.name, mower_logic_config.*(p.field));
  for (const auto &p : mower_logic::strParams())
    params.emplace_back(p.name, mower_logic_config.*(p.field));
  // SetParametersResult carries no name; results are positional with the sent vector
  // (measured at the Jazzy header), so the per-name refusal needs the names captured.
  std::vector<std::string> names;
  names.reserve(params.size());
  for (const auto &p : params) names.push_back(p.get_name());
  reconfigClient->set_parameters(params, [names](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> fut) {
    // the async client delivers the per-parameter results as a future — measured at compile:
    // the plain-vector callback form does not bind on Jazzy (same discovery as get_parameters,
    // recorded in the config-plane row of acceptance/H5/run.md).
    const std::vector<rcl_interfaces::msg::SetParametersResult> results = fut.get();
    for (size_t i = 0; i < results.size(); ++i) {
      if (!results[i].successful) {
        RCLCPP_ERROR_STREAM(node->get_logger(),
            "[mower_comms] write-back refused by /mower_logic: '"
            << (i < names.size() ? names[i] : std::string("<unnamed>"))
            << "': " << results[i].reason);
      }
    }
  });
}

/**
 * @brief A simple config tracker (struct-class) for managing lost response packets as well as simpler handling of
 * LowLevel reboots or flash period.
 */
struct {
  rclcpp::Time last_config_req = zeroRosTime();    // Time when last config request was sent
  unsigned int tries_left = 0;  // Remaining request tries before giving up
  std::vector<AddressAndValue> scheduledUpdates;
  std::vector<AddressAndValue> executedUpdates;

  void clean() {
    scheduledUpdates.clear();
    executedUpdates.clear();
  }

  void scheduleUpdate(ConfigAddress address, uint8_t address2,ConfigValue value){
    RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Schedule config packet "<<(int)address <<","<<(int)address2<<"="<<(int)value.int32Value);
    struct AddressAndValue request = {
      .address = address,
      .address2 = address2,
      .value = value};
    scheduledUpdates.push_back(request);
    tries_left = 5;
  }

  void scheduleUpdate(ConfigAddress address, uint8_t address2,double value){
    scheduleUpdate(address, address2, ConfigValue{.floatValue = (float)value});
  }
  void scheduleUpdate(ConfigAddress address, uint8_t address2,float value){
    scheduleUpdate(address, address2, ConfigValue{.floatValue = value});
  }
  void scheduleUpdate(ConfigAddress address, uint8_t address2,int32_t value){
    scheduleUpdate(address, address2, ConfigValue{.int32Value = value});
  }
  void scheduleUpdate(ConfigAddress address, uint8_t address2,int16_t value){
    scheduleUpdate(address, address2, ConfigValue{.int16Value = value});
  }
  void scheduleUpdate(ConfigAddress address, uint8_t address2,int8_t value){
    scheduleUpdate(address, address2, ConfigValue{.int8Value = value});
  }
  void scheduleUpdate(ConfigAddress address, uint8_t address2,bool value){
    scheduleUpdate(address, address2, ConfigValue{.boolValue = value});
  }

  void ackResponse(uint8_t type,AddressAndValue &response) {  // Call this on receive of a response packet to stop monitoring
    AddressAndValue &expected = scheduledUpdates.at(0);
    if(expected.address==response.address && expected.address2==response.address2) {
      if(type==PACKET_ID_LL_HIGH_LEVEL_CONFIG_ERR) {
        if(response.address==ConfigAddress::COMMAND) {
          RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Command "<<(int)response.value.int8Value<<" execution failed");
        }else{
          RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Get error config response "<<(int)response.address <<","<<(int)response.address2<<"="<<(int)response.value.int32Value);
        }
        return;
      } else if(type==PACKET_ID_LL_HIGH_LEVEL_CONFIG_SET) {
        if(response.address==ConfigAddress::COMMAND) {
          RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Command "<<(int)response.value.int8Value<<" executed successfully");
        } else {
          RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] New config value accepted "<<(int)response.address <<","<<(int)response.address2<<"="<<(int)response.value.int32Value);
          executedUpdates.push_back(response);
        }
      } else if(type==PACKET_ID_LL_HIGH_LEVEL_CONFIG_GET) {
        if(response.address == ConfigAddress::MEAS_RESTART_REASON) {
          RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Sensorboard restart reason: "
            << restartReasonToString(response.value.uint8Value)
            << " (" << (int)response.value.uint8Value << ")");
        } else if(response.address == ConfigAddress::MEAS_UPTIME) {
          uint32_t current_uptime = response.value.uint32Value;
          if (!sensorboard_uptime_initialized) {
            sensorboard_uptime_initialized = true;
          } else if (current_uptime < last_sensorboard_uptime) {
            RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Sensorboard restart detected! Uptime dropped from "
              << last_sensorboard_uptime << " ms to " << current_uptime << " ms");
            ConfigValue diag_val{};
            scheduleUpdate(ConfigAddress::MEAS_RESTART_REASON, 0, diag_val);
          }
          last_sensorboard_uptime = current_uptime;
          RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Sensorboard uptime: "
            << current_uptime << " ms");
        } else if(response.address == ConfigAddress::MEAS_FW_BUILD_NUMBER) {
          RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Sensorboard fw build: "
            << response.value.uint32Value);
        } else if(response.address == ConfigAddress::MEAS_FW_VERSION) {
          RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Sensorboard fw version: 0x"
            << std::hex << response.value.uint32Value << std::dec);
        } else {
          RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Config value unchanged "
            <<(int)response.address <<","<<(int)response.address2
            <<"="<<(int)response.value.int32Value);
        }
      }
      scheduledUpdates.erase(scheduledUpdates.begin());
      tries_left = 5;
    }else{
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Got unexpected config packet. Expected " << (int)expected.address <<","<<(int)expected.address2 << " received "<<(int)response.address <<","<<(int)response.address2);
    }
  };

  bool isComplete() {
    return scheduledUpdates.empty();
  }

  void executeUpdate() {
    if (!tries_left ||                                            // No request tries left (probably old LL-FW)
        !serial_port->isOpen() || !allow_send ||                  // Serial not ready
        (tries_left!=5 && nowTime() - last_config_req < rclcpp::Duration::from_seconds(0.5)))  // Timeout waiting for response not reached
      return;

    if(!scheduledUpdates.empty()) {
      AddressAndValue &update = scheduledUpdates.at(0);
      publishLowLevelConfig(update.address, update.address2, update.value);
    
      last_config_req = nowTime();
      tries_left--;
      if (!tries_left) {
        RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Didn't received a config packet from LowLevel in time. Is your LowLevel firmware up-to-date?");
      }
    }
  };
} configTracker;

void publishActuatorsTimerTask() {
  updateEmergencyBits();
  publishActuators();
  publishStatus();
  configTracker.executeUpdate();
}

void sensorboardUptimeMonitorTask() {
  ConfigValue diag_val{};
  configTracker.scheduleUpdate(ConfigAddress::MEAS_UPTIME, 0, diag_val);
}

void setMowEnabled(const std::shared_ptr<rmw_request_id_t>,
                   const std::shared_ptr<mower_msgs::srv::MowerControlSrv_Request> req,
                   std::shared_ptr<mower_msgs::srv::MowerControlSrv_Response> res) {
  if (req->mow_enabled != mower_enabled) {
    RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] setMowEnabled(en=" << static_cast<unsigned>(req->mow_enabled)
                                                      << ", dir=" << static_cast<unsigned>(req->mow_direction) << ")");
  }
  mower_enabled = req->mow_enabled;
  mower_direction = req->mow_direction;
  if (mower_enabled && !isEmergency()) {
    speed_mow = req->mow_direction ? req->mow_power : -req->mow_power;
  } else {
    speed_mow = 0;
  }
  //    RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Setting mow enabled to " << speed_mow);
  // Empty Response kept as-is (task-73 shape, h5-brief §0.10): the success field that a refusal
  // would need does not exist in mower_msgs/srv/MowerControlSrv.srv; H5 does not touch srv fields.
}

void setEmergencyMode(std::shared_ptr<rmw_request_id_t>,
                      std::shared_ptr<mower_msgs::srv::EmergencyModeSrv_Request> req,
                      std::shared_ptr<mower_msgs::srv::EmergencyModeSrv_Response> res) {
  uint8_t emergency_bit = req->emergency_bit;
  uint8_t emergency_code = 1 << emergency_bit;
  const rclcpp::Duration duration(req->duration);
  if (emergency_bit == mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ALL) {
    RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Emergency ALL action");
    for (uint8_t bit = 0; bit < 8; bit++) {
      req->emergency_bit = bit;
      setEmergencyMode(std::shared_ptr<rmw_request_id_t>(), req, res);
    }
    req->emergency_bit = mower_msgs::srv::EmergencyModeSrv_Request::EMERGENCY_ALL;
    return;
  }
  if (req->set_reset) {
    if (emergency_high_level_bits & emergency_code && emergency_high_level_end[emergency_bit].nanoseconds() == 0 &&
        duration.nanoseconds() != 0) {
      // active high level emergency has infinite duration, do not override it
      RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Do not overide previous inifinite duration emergency with reason [" << req->reason
                                                                                                         << "]");
    } else {
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Setting emergency bit " << (int)emergency_bit << " with reason [" << req->reason
                                                              << "] duration " << duration.seconds());
      emergency_high_level_reasons[emergency_bit] = req->reason;
      emergency_high_level_end[emergency_bit] =
          duration.nanoseconds() == 0 ? zeroRosTime() : nowTime() + duration;
    }
    emergency_high_level_bits |= emergency_code;
  } else {
    if (emergency_high_level_bits & emergency_code) {
      RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Clear emergency bit " << (int)emergency_bit << " with reason [" << req->reason
                                                           << "]");
      emergency_high_level_reasons[emergency_bit] = req->reason;
      emergency_high_level_end[emergency_bit] = zeroRosTime();
    }
    emergency_high_level_bits &= ~emergency_code;
  }

  // Set the high level emergency instantly. Low level value will be set on next update.
  // High level emergency already set with unlimited duration

  publishActuators();
  // Empty Response kept as-is (task-73 shape, §0.10): EmergencyModeSrv.srv has an empty
  // response; a refusal cannot cross the wire, log-only stays log-only. Fixing it is wire
  // schema for the final-port audit (task-68), not H5.
}

void highLevelStatusReceived(const mower_msgs::msg::HighLevelStatus::SharedPtr msg) {
  // RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] High level status received: "<< msg->state_name << "/" << msg->sub_state_name);
  struct ll_high_level_state hl_state = {.type = PACKET_ID_LL_HIGH_LEVEL_STATE,
                                         .current_mode = msg->state,
                                         .gps_quality = static_cast<uint8_t>(msg->gps_quality_percent * 100.0)};

  sendLLMessage((uint8_t *)&hl_state, sizeof(struct ll_high_level_state));
}

void onCmdVelReceived(const geometry_msgs::msg::Twist::SharedPtr msg) {
  // TODO: update this to rad/s values and implement xESC speed control
  // RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Got Twist: "<< +msg->linear.x << " " << +msg->angular.z);
  last_cmd_twist = *msg;
  last_cmd_twist_time = nowTime();
}

#ifdef HOVERBOARD_ODOM
void onRearOdomReceived(const nav_msgs::msg::Odometry::SharedPtr msg) {
  // RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Got front driver state: "<< +msg->state.connection_state);
  last_rear_odom = *msg;
}

void onFrontOdomReceived(const nav_msgs::msg::Odometry::SharedPtr msg) {
  // RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Got front driver state: "<< +msg->state.connection_state);
  last_front_odom = *msg;
}
#endif


// void handleLowLevelUIEvent(struct ll_ui_event *ui_event) {
//   RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Got UI button with code:" << +ui_event->button_id
//                                                            << " and duration: " << +ui_event->press_duration);

//   mower_msgs::srv::HighLevelControlSrv srv;

//   switch (ui_event->button_id) {
//     case 2:
//       // Home
//       srv.request.command = mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_HOME;
//       break;
//     case 3:
//       // Play
//       srv.request.command = mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_START;
//       break;
//     case 4:
//       // S1
//       srv.request.command = mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_S1;
//       break;
//     case 5:
//       // S2
//       if (ui_event->press_duration == 2) {
//         srv.request.command = mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_DELETE_MAPS;
//       } else {
//         srv.request.command = mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_S2;
//       }
//       break;
//     case 6:
//       // LOCK
//       if (ui_event->press_duration == 2) {
//         // very long press on lock
//         srv.request.command = mower_msgs::srv::HighLevelControlSrv_Request::COMMAND_RESET_EMERGENCY;
//       }
//       break;
//     default:
//       // Return, don't call the service.
//       return;
//   }

//   if (!highLevelClient.call(srv)) {
//     RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Error calling high level control service");
//   }
// }

/**
 * @brief getNewSetChanged return t_new and checks if the value changed in comparison to t_cur.
 * t_new can't be a reference because the same function is also used for packed structures.
 * @param t_cur source value
 * @param t_new reference
 * @return &bool get set to true if t_cur and t_new differ, otherwise changed doesn't get touched
 */
template <typename T>
T getNewSetChanged(const T t_cur, const T t_new, bool &changed) {
  bool equal;
  if (std::is_floating_point<T>::value)
    equal = fabs(t_cur - t_new) < std::numeric_limits<T>::epsilon();
  else
    equal = t_cur == t_new;

  if (!equal) changed = true;

  //RCLCPP_INFO_STREAM(node->get_logger(), "DEBUG mower_comms comp. member: cur " << t_cur << " ?= " << t_new << " == equal " << equal << ", changed " << changed);

  return t_new;
}

/**
 * Handle config packet on receive from LL (LL->HL config packet response)
 */
void handleLowLevelConfig(struct ll_high_level_config *ll_config) {
  // Inform config packet tracker about the response
  struct AddressAndValue response = {
      .address = ll_config->address,
      .address2 = ll_config->address2,
      .value = ll_config->value
  };

  configTracker.ackResponse(ll_config->type,response);
  if(configTracker.isComplete()) {
    std::vector<AddressAndValue> &allResponses = configTracker.executedUpdates;
    bool dirty = false;
    for(AddressAndValue &responseItem : allResponses) {
      // clang-format off
      switch(responseItem.address){
        case ConfigAddress::CHARGE_START_SOC:
          mower_logic_config.charge_start_soc= getNewSetChanged<double>(mower_logic_config.charge_start_soc, responseItem.value.int8Value, dirty);
          break;
        case ConfigAddress::CHARGE_START_VOLTAGE:
          mower_logic_config.charge_start_voltage = getNewSetChanged<double>(mower_logic_config.charge_start_voltage, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::CHARGE_STOP_SOC:
          mower_logic_config.charge_stop_soc= getNewSetChanged<double>(mower_logic_config.charge_stop_soc, responseItem.value.int8Value, dirty);
          break;
        case ConfigAddress::CHARGE_STOP_VOLTAGE:
          mower_logic_config.charge_stop_voltage = getNewSetChanged<double>(mower_logic_config.charge_stop_voltage, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::CHARGE_STOP_CURRENT:
          mower_logic_config.charge_stop_current = getNewSetChanged<double>(mower_logic_config.charge_stop_current, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::CHARGE_MAX_CURRENT:
          mower_logic_config.charge_max_current = getNewSetChanged<double>(mower_logic_config.charge_max_current, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::CHARGER_MAX_VOLTAGE:
          mower_logic_config.charger_max_voltage = getNewSetChanged<double>(mower_logic_config.charger_max_voltage, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::CHARGER_MIN_VOLTAGE:
          mower_logic_config.charger_min_voltage = getNewSetChanged<double>(mower_logic_config.charger_min_voltage, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::CHARGE_MIN_BATTERY_TEMPERATURE:
          mower_logic_config.charge_min_battery_temperature= getNewSetChanged<double>(mower_logic_config.charge_min_battery_temperature, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::CHARGE_MAX_BATTERY_TEMPERATURE:
          mower_logic_config.charge_max_battery_temperature = getNewSetChanged<double>(mower_logic_config.charge_max_battery_temperature, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::CHARGE_STOP_BALANCER_TEMPERATURE:
          mower_logic_config.charge_stop_balancer_temperature = getNewSetChanged<double>(mower_logic_config.charge_stop_balancer_temperature, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::BATTERY_EMPTY_VOLTAGE:
          mower_logic_config.battery_empty_voltage = getNewSetChanged<double>(mower_logic_config.battery_empty_voltage, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::BATTERY_FULL_VOLTAGE:
          mower_logic_config.battery_full_voltage = getNewSetChanged<double>(mower_logic_config.battery_full_voltage, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::BATTERY_LOW_WARNING_SOC:
          mower_logic_config.battery_low_soc = getNewSetChanged<double>(mower_logic_config.battery_low_soc, responseItem.value.int8Value, dirty);
          break;
        case ConfigAddress::BATTERY_LOW_WARNING_VOLTAGE:
          mower_logic_config.battery_low_voltage = getNewSetChanged<double>(mower_logic_config.battery_low_voltage, responseItem.value.floatValue, dirty);
          break;
        case ConfigAddress::BATTERY_SHUTDOWN_SOC:
          mower_logic_config.battery_shutdown_soc = getNewSetChanged<double>(mower_logic_config.battery_shutdown_soc, responseItem.value.int8Value, dirty);
          break;
        case ConfigAddress::BATTERY_SHUTDOWN_VOLTAGE:
          mower_logic_config.battery_shutdown_voltage = getNewSetChanged<double>(mower_logic_config.battery_shutdown_voltage, responseItem.value.floatValue, dirty);
          break;
        //contact group (4x8)
        //CONTACT_MODE = 40,//ContactMode, address2 is requred
        //CONTACT_ACTIVE_LOW = 41,//bool, address2 is requred
        //CONTACT_TIMEOUT = 42,//bool, address2 is requred

        //uss group (4x8)
        //USS_ACTIVE = 40+32,//bool, address2 is requred
        default:
          RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Unknown config response address "<<(int)responseItem.address <<","<<(int)responseItem.address2<<"="<<(int)responseItem.value.int32Value);
      }
      // clang-format on
    }

    if(dirty) writeConfigToLogic();  // setConfiguration(:976) equivalent — KEEPS (ruling)

    configTracker.clean();

  }
}

void handleLowLevelStatus(struct ll_status *status) {
  std::unique_lock<std::mutex> lk(ll_status_mutex);
  bool prev_esc_enabled = last_ll_status.status_bitmask & (1 << STATUS_ESC_ENABLED_BIT);
  bool new_esc_enabled = status->status_bitmask & (1 << STATUS_ESC_ENABLED_BIT);
  if (!prev_esc_enabled && new_esc_enabled) {
    last_ll_status_esc_enabled = nowTime();
  }
  last_ll_status = *status;
  last_ll_status_time = nowTime();
  //RCLCPP_INFO(node->get_logger(), "[mower_comms] LLStatus contacts: 0x%x, emergency: 0x%x", last_ll_status.contacts, last_ll_status.emergency_bitmask);
  //publishSensors();
}

void handleLowLevelIMU(struct ll_imu *imu) {
  // imu_msg.dt = imu->dt_millis;
  sensor_imu_msg.header.stamp = nowTime();
  // header.seq: the ROS 1 std_msgs/Header field is gone in Jazzy (mechanical drop; nothing
  // in this tree reads it, the IMU consumers are stamp/frame/value based).
  sensor_imu_msg.header.frame_id = "base_link";
  sensor_imu_msg.linear_acceleration.x = imu->acceleration_mss[imu_accel_idx[0]] * imu_accel_multiplier[0];
  sensor_imu_msg.linear_acceleration.y = imu->acceleration_mss[imu_accel_idx[1]] * imu_accel_multiplier[1];
  sensor_imu_msg.linear_acceleration.z = imu->acceleration_mss[imu_accel_idx[2]] * imu_accel_multiplier[2];
  sensor_imu_msg.angular_velocity.x = imu->gyro_rads[imu_gyro_idx[0]] * imu_gyro_multiplier[0];
  sensor_imu_msg.angular_velocity.y = imu->gyro_rads[imu_gyro_idx[1]] * imu_gyro_multiplier[1];
  sensor_imu_msg.angular_velocity.z = imu->gyro_rads[imu_gyro_idx[2]] * imu_gyro_multiplier[2];

  sensor_imu_pub->publish(sensor_imu_msg);

  if(publish_mag) {
    sensor_mag_msg.header.stamp = nowTime();
    sensor_mag_msg.header.frame_id = "base_link";
    sensor_mag_msg.magnetic_field.x = imu->mag_uT[0] / 1000.0;
    sensor_mag_msg.magnetic_field.y = imu->mag_uT[1] / 1000.0;
    sensor_mag_msg.magnetic_field.z = imu->mag_uT[2] / 1000.0;

    sensor_mag_pub->publish(sensor_mag_msg);
  }
}

int parseAxes(rclcpp::Node &paramNode, double *axes_multiplier, int *axes_idx, const std::string &axes_param) {
  const rclcpp::Parameter axes_param_value = paramNode.get_parameter(axes_param);
  if (axes_param_value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET ||
      axes_param_value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET /* never declared */) {
    RCLCPP_ERROR_STREAM(paramNode.get_logger(), "[mower_comms] IMU axes ("
                     << axes_param
                     << " param) orientation is not specified. Example \"+x-y-z\" for upside-down configuration");
    return 0;
  }
  std::string axes;
  try {
    axes = axes_param_value.as_string();
  } catch (const rclcpp::exceptions::InvalidParameterTypeException &) {
    // ROS 1's typed getParam would not answer for a differently-typed name either.
    RCLCPP_ERROR_STREAM(paramNode.get_logger(), "[mower_comms] IMU axes ("
                     << axes_param
                     << " param) orientation is not specified. Example \"+x-y-z\" for upside-down configuration");
    return 0;
  }
  if (axes.length() != 6) {
    RCLCPP_ERROR_STREAM(paramNode.get_logger(), "[mower_comms] IMU axes ("
                     << axes_param
                     << " param) orientation foramt is incorrect. Example \"+x-y-z\" for upside-down configuration");
    return 0;
  }
  axes_multiplier[0] = axes.at(0) == '+' ? 1.0 : axes.at(0) == '-' ? -1.0 : 0;
  axes_idx[0] = axes.at(1) == 'x' ? 0 : axes.at(1) == 'y' ? 1 : axes.at(1) == 'z' ? 2 : -1;
  axes_multiplier[1] = axes.at(2) == '+' ? 1.0 : axes.at(2) == '-' ? -1.0 : 0;
  axes_idx[1] = axes.at(3) == 'x' ? 0 : axes.at(3) == 'y' ? 1 : axes.at(3) == 'z' ? 2 : -1;
  axes_multiplier[2] = axes.at(4) == '+' ? 1.0 : axes.at(4) == '-' ? -1.0 : 0;
  axes_idx[2] = axes.at(5) == 'x' ? 0 : axes.at(5) == 'y' ? 1 : axes.at(5) == 'z' ? 2 : -1;
  if (axes_idx[0] == -1 || axes_idx[1] == -1 || axes_idx[2] == -1 || axes_multiplier[0] == 0 ||
      axes_multiplier[1] == 0 || axes_multiplier[2] == 0) {
    RCLCPP_ERROR_STREAM(paramNode.get_logger(), "[mower_comms] IMU axes ("
                     << axes_param
                     << " param) orientation foramt is incorrect. Example \"+x-y-z\" for upside-down configuration");
    return 0;
  }
  return 1;
}

void reconfigCB(const mower_logic::MowerLogicConfig &config) {
  RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] received new mower_logic config");

  mower_logic_config = config;

  // Copy changed mower_config's values to the related llhl_config values and
  // decide if LL need to be informed with a new config packet
  bool dirty = false;

  configTracker.scheduleUpdate(ConfigAddress::BATTERY_EMPTY_VOLTAGE,0,mower_logic_config.battery_empty_voltage);
  configTracker.scheduleUpdate(ConfigAddress::BATTERY_FULL_VOLTAGE,0,mower_logic_config.battery_full_voltage);

  configTracker.scheduleUpdate(ConfigAddress::CHARGE_MAX_CURRENT,0,mower_logic_config.charge_max_current);
  configTracker.scheduleUpdate(ConfigAddress::CHARGE_STOP_CURRENT,0,mower_logic_config.charge_stop_current);
  configTracker.scheduleUpdate(ConfigAddress::CHARGE_STOP_VOLTAGE,0,mower_logic_config.charge_stop_voltage);
  configTracker.scheduleUpdate(ConfigAddress::CHARGE_STOP_SOC,0,mower_logic_config.charge_stop_soc);
  configTracker.scheduleUpdate(ConfigAddress::CHARGE_START_VOLTAGE,0,mower_logic_config.charge_start_voltage);
  configTracker.scheduleUpdate(ConfigAddress::CHARGE_START_SOC,0,mower_logic_config.charge_start_soc);

  configTracker.scheduleUpdate(ConfigAddress::CHARGER_MIN_VOLTAGE,0,mower_logic_config.charger_min_voltage);
  configTracker.scheduleUpdate(ConfigAddress::CHARGER_MAX_VOLTAGE,0,mower_logic_config.charger_max_voltage);

  configTracker.scheduleUpdate(ConfigAddress::CHARGE_MIN_BATTERY_TEMPERATURE,0,mower_logic_config.charge_min_battery_temperature);
  configTracker.scheduleUpdate(ConfigAddress::CHARGE_MAX_BATTERY_TEMPERATURE,0,mower_logic_config.charge_max_battery_temperature);
  configTracker.scheduleUpdate(ConfigAddress::CHARGE_STOP_BALANCER_TEMPERATURE,0,mower_logic_config.charge_stop_balancer_temperature);

  configTracker.scheduleUpdate(ConfigAddress::BATTERY_LOW_WARNING_VOLTAGE,0,mower_logic_config.battery_low_voltage);
  configTracker.scheduleUpdate(ConfigAddress::BATTERY_LOW_WARNING_SOC,0,mower_logic_config.battery_low_soc);
  configTracker.scheduleUpdate(ConfigAddress::BATTERY_SHUTDOWN_VOLTAGE,0,mower_logic_config.battery_shutdown_voltage);
  configTracker.scheduleUpdate(ConfigAddress::BATTERY_SHUTDOWN_SOC,0,mower_logic_config.battery_shutdown_soc);


  // Parse emergency_input_config and set hall_configs
  kill_switch_emergeny_mask = 0;
  latch_contact_mask = 0;
  char *contact_token = strtok(strdup(mower_logic_config.emergency_input_config.c_str()), ",");
  uint8_t contact_idx = 0;
  while (contact_token != NULL) {
    bool low_active = false;
    ContactMode mode = ContactMode::OFF;
    uint16_t timeout=0;
    uint8_t digit=0;
    while (*contact_token != 0) {
      char c = *contact_token;
      if(c>='0' && c<='9') {
        timeout = timeout*10 + (c-'0');
      }else{
        switch (std::toupper(c)) {
          case '!': low_active = true; break;
          case 'I': //Off 
            mode = ContactMode::OFF; 
            break;
          case 'M': //Monitor mode
            mode = ContactMode::MONITOR; 
            break;
          case 'H': //High Level Emergeny Latch mode
            mode = ContactMode::MONITOR;
            latch_contact_mask |= (1 << contact_idx); 
            break;
          case 'E': //Low Level Emergeny (non-latch) mode
            mode = ContactMode::EMERGENCY_STOP; 
            break;
          case 'S': //Low Level Emergency (non-latch) + Kill Switch marker
            mode = ContactMode::EMERGENCY_STOP; 
            kill_switch_emergeny_mask |= (1 << emebrgncy_bit_position[contact_idx]); 
            break;
          default: break;
        }
      }
      contact_token++;
    }
    configTracker.scheduleUpdate(ConfigAddress::CONTACT_ACTIVE_LOW,contact_idx,low_active);
    configTracker.scheduleUpdate(ConfigAddress::CONTACT_MODE,contact_idx,(uint8_t)mode);
    configTracker.scheduleUpdate(ConfigAddress::CONTACT_TIMEOUT,contact_idx,timeout);
    contact_mode[contact_idx] = mode;

    contact_token = strtok(NULL, ",");
    contact_idx++;
  }

  char *uss_token = strtok(strdup(mower_logic_config.uss_input_config.c_str()), ",");
  uint8_t uss_idx = 0;
  while (uss_token != NULL) {
    bool active = false;
    while (*uss_token != 0) {
      switch (std::toupper(*uss_token)) {
        case 'E': active = true; break;
        default: break;
      }
      uss_token++;
    }
    configTracker.scheduleUpdate(ConfigAddress::USS_ACTIVE,uss_idx,active);
    
    uss_token = strtok(NULL, ",");
    uss_idx++;
  }

  configTracker.scheduleUpdate(ConfigAddress::COMMAND,0,ConfigCommand::CONFIGURATION_SAVE);

  if(kill_switch_emergeny_mask == 0) {
    RCLCPP_WARN(node->get_logger(), "[mower_comms] Kill switch emergency bit's are not defined. Use contact mode 'S' prefix in 'emergency_input_config' config");
  }
}

// Read the 61 cfg names off a cross-node parameter read (the get_parameters answer) into the
// struct, with the H1 rules (readConfig in include/mower_logic/MowerLogicConfig.h): not-set →
// default; the launch tree's string spelling coerced and warned; anything else named in a
// rejection line. Cross-node difference from readConfig: a rejected value here does not stop
// THIS node — the values live in /mower_logic's store, where the refuse-to-apply decision
// belongs (onParametersSet in mower_logic.cpp); a parse failure here is a named ERROR and the
// default, which is exactly what the ROS 1 DR client did on an ill-typed store.
void applyLogicParams(const std::vector<rclcpp::Parameter> &params) {
  mower_logic::MowerLogicConfig cfg;  // in-class defaults == the .cfg defaults (H1 header)
  std::vector<std::string> rejected;
  auto find = [&params](const char *name) -> const rclcpp::Parameter* {
    for (const auto &p : params) if (p.get_name() == name) return &p;
    return nullptr;
  };
  for (const auto &p : mower_logic::intParams()) {
    const rclcpp::Parameter *v = find(p.name);
    if (v && v->get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) cfg.*(p.field) = static_cast<int>(v->as_int());
    else if (v && v->get_type() == rclcpp::ParameterType::PARAMETER_STRING && mower_logic::coerceInt(*v, cfg.*(p.field)))
      RCLCPP_WARN(node->get_logger(), "[mower_comms] /mower_logic parameter '%s' arrived as string; read as int", p.name);
    else if (!v || v->get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET || mower_logic::isUnsetSpelling(*v))
      cfg.*(p.field) = p.def;
    else { rejected.push_back(mower_logic::rejectedText(p.name, *v, "integer")); cfg.*(p.field) = p.def; }
  }
  for (const auto &p : mower_logic::dblParams()) {
    const rclcpp::Parameter *v = find(p.name);
    if (v && v->get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) cfg.*(p.field) = v->as_double();
    else if (v && v->get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) cfg.*(p.field) = static_cast<double>(v->as_int());
    else if (v && v->get_type() == rclcpp::ParameterType::PARAMETER_STRING && mower_logic::coerceDouble(*v, cfg.*(p.field)))
      RCLCPP_WARN(node->get_logger(), "[mower_comms] /mower_logic parameter '%s' arrived as string; read as double", p.name);
    else if (!v || v->get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET || mower_logic::isUnsetSpelling(*v))
      cfg.*(p.field) = p.def;
    else { rejected.push_back(mower_logic::rejectedText(p.name, *v, "double")); cfg.*(p.field) = p.def; }
  }
  for (const auto &p : mower_logic::boolParams()) {
    const rclcpp::Parameter *v = find(p.name);
    if (v && v->get_type() == rclcpp::ParameterType::PARAMETER_BOOL) cfg.*(p.field) = v->as_bool();
    else if (v && v->get_type() == rclcpp::ParameterType::PARAMETER_STRING && mower_logic::coerceBool(*v, cfg.*(p.field)))
      RCLCPP_WARN(node->get_logger(), "[mower_comms] /mower_logic parameter '%s' arrived as string; read as bool", p.name);
    else if (!v || v->get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET || mower_logic::isUnsetSpelling(*v))
      cfg.*(p.field) = p.def;
    else { rejected.push_back(mower_logic::rejectedText(p.name, *v, "boolean")); cfg.*(p.field) = p.def; }
  }
  for (const auto &p : mower_logic::strParams()) {
    const rclcpp::Parameter *v = find(p.name);
    if (v && v->get_type() == rclcpp::ParameterType::PARAMETER_STRING) cfg.*(p.field) = v->as_string();
    else if (!v || v->get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET || mower_logic::isUnsetSpelling(*v))
      cfg.*(p.field) = p.def;
    else { rejected.push_back(mower_logic::rejectedText(p.name, *v, "string")); cfg.*(p.field) = p.def; }
  }
  for (const auto &r : rejected) {
    RCLCPP_ERROR(node->get_logger(), "[mower_comms] /mower_logic answered %s — defaulting it, the store owns this node's parse", r.c_str());
  }
  reconfigCB(cfg);
}

// Fetch all 61 names from /mower_logic (async; never blocks this thread — the executor runs
// the reply). The first answer is the reconfigureCB-equivalent initial push; later answers are
// triggered by /parameter_events.
void requestLogicConfig() {
  std::vector<std::string> names;
  names.reserve(mower_logic::parameterCount());
  for (const auto &p : mower_logic::intParams()) names.push_back(p.name);
  for (const auto &p : mower_logic::dblParams()) names.push_back(p.name);
  for (const auto &p : mower_logic::boolParams()) names.push_back(p.name);
  for (const auto &p : mower_logic::strParams()) names.push_back(p.name);
  reconfigClient->get_parameters(names, [](std::shared_future<std::vector<rclcpp::Parameter>> fut) {
    // the async client hands the ANSWER as a future (rclcpp GetParametersCallback — measured
    // at compile: the const-vector& form does not bind); .get() here runs on the executor thread
    // after the service reply, never on the caller — the shape stays async-only (README:265-273).
    const std::vector<rclcpp::Parameter> params = fut.get();
    if (params.empty()) {
      // /mower_logic not answering (service unavailable or empty answer): the ROS 1 DR client
      // simply had not connected yet either. A wall timer retries; nothing here blocks.
      RCLCPP_WARN_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 10000,
          "[mower_comms] /mower_logic parameter service answered empty — config not fetched yet");
      return;
    }
    const bool first = !logic_config_fetched.exchange(true);
    applyLogicParams(params);
    if (first) RCLCPP_INFO(node->get_logger(), "[mower_comms] mower_logic config fetched (initial)");
  });
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  node = std::make_shared<rclcpp::Node>("mower_comms");

  // the USS probe stamps are read before they are first written (the diff-vs-timeout logic);
  // seed them ROS-sourced — see zeroRosTime() above.
  for (int i = 0; i < USS_COUNT; ++i) last_uss_probe_time[i] = zeroRosTime();

  // ── Parameters (§2.6 name freeze, typo'd cmd_vel_timout included) ──
  // The four the ROS 1 original read through paramNh WITHOUT a default (getParam, `Quitting.`
  // on absence) are declared type-only; an absent value answers NOT_SET and takes the same
  // named refusal + exit 1 path, now with every endpoint released before rclcpp::shutdown()
  // (H4's rc-134 lesson).
  node->declare_parameter("ll_serial_port", rclcpp::ParameterType::PARAMETER_STRING);
  node->declare_parameter("wheel_radius_m", rclcpp::ParameterType::PARAMETER_DOUBLE);
  node->declare_parameter("wheel_separation_m", rclcpp::ParameterType::PARAMETER_DOUBLE);
  node->declare_parameter("mower_esc_enabled", rclcpp::ParameterType::PARAMETER_BOOL);
  node->declare_parameter("cmd_vel_timout", 1.0);
  node->declare_parameter("publish_mag", false);
  node->declare_parameter("drive_type", std::string("odrive"));
  node->declare_parameter("imu_accel_axes", std::string(""));
  node->declare_parameter("imu_gyro_axes", std::string(""));

  // Every exit path calls releaseAll() (the globals block) before rclcpp::shutdown() — the
  // H4 rc-134 lesson: endpoints that outlive the node abort teardown.

  highLevelClient = node->create_client<mower_msgs::srv::HighLevelControlSrv>("mower_service/high_level_control");
  // (dead in ROS 1 too: the only call sites are commented out, §2.1 records the client anyway)

  // mower_logic_config starts from the struct's in-class defaults (the __getDefault__()
  // equivalent); the fetched values overwrite them when the config client answers.
  reconfigClient = std::make_shared<rclcpp::AsyncParametersClient>(node, "/mower_logic");

  std::string ll_serial_port_name;
  {
    const auto p = node->get_parameter("ll_serial_port");
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Error getting low level serial port parameter. Quitting.");
      releaseAll();
      rclcpp::shutdown();
      return 1;
    }
    ll_serial_port_name = p.as_string();
  }

  // HOOK SITE 7 construction (design §4): immediately after the ll_serial_port parameter —
  // the ROS 1 original built the port object at startup, before publishers/services/timers
  // existed (catkin CMakeLists-era main(); kept ordering deliberately so no callback can ever
  // observe a null port). Record gate read ONCE into a plain bool, the H2/H4 idiom (§2.2);
  // the node name is /mower_comms, so the tap lands on /hwcomm/serial_traffic per §2.6.
  {
    bool record = false;
    // declare-if-unset: the H2 blade stack (VescDriver) declares these same names when it is
    // built first; the guard keeps this site from re-declaring (§2.2 idiom, H4 pattern).
    if (!node->has_parameter("hwcomm_publish")) node->declare_parameter("hwcomm_publish", false);
    if (!node->has_parameter("hwcomm_topic")) node->declare_parameter("hwcomm_topic", std::string(hwcomm_proxy::kSerialTrafficTopic));
    node->get_parameter("hwcomm_publish", record);
    std::string topic = node->get_parameter("hwcomm_topic").as_string();
    serial_port = std::make_unique<hwcomm_proxy::ProxySerial>(node.get(), ll_serial_port_name, record, topic);
  }

  {
    const auto p = node->get_parameter("wheel_radius_m");
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Wheel radius must be specified for odometry. Quitting.");
      releaseAll();
      rclcpp::shutdown();
      return 1;
    }
    wheel_radius_m = p.as_double();
  }

  {
    const auto p = node->get_parameter("wheel_separation_m");
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Wheel separation must be specified for odometry. Quitting.");
      releaseAll();
      rclcpp::shutdown();
      return 1;
    }
    wheel_separation_m = p.as_double();
  }

  {
    const auto p = node->get_parameter("mower_esc_enabled");
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Mower ESC enabled parameter is not specified. Quitting.");
      releaseAll();
      rclcpp::shutdown();
      return 1;
    }
    mower_esc_enabled = p.as_bool();
  }

  cmd_vel_timout = node->get_parameter("cmd_vel_timout").as_double();
  RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Configured cmd_vel_timout: " << cmd_vel_timout);

  publish_mag = node->get_parameter("publish_mag").as_bool();
  RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Configured publish_mag: " << publish_mag);

  std::string drive_type = node->get_parameter("drive_type").as_string();

  if (!parseAxes(*node, imu_accel_multiplier, imu_accel_idx, "imu_accel_axes")) {
    releaseAll();
    rclcpp::shutdown();
    return 1;
  }

  if (!parseAxes(*node, imu_gyro_multiplier, imu_gyro_idx, "imu_gyro_axes")) {
    releaseAll();
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Wheel radius [m]: " << wheel_radius_m << " , separation [m]: " << wheel_separation_m);

  last_cmd_twist.linear.x = 0;
  last_cmd_twist.angular.z = 0;
  speed_mow = 0;

  // ── Setup XESC interfaces ──
  // The ROS 1 blade parameters lived on the private subhandle ~/mower_xesc (:1164); the
  // deployed file keeps them nested (§2.6 parameter freeze, comms_params.yaml), which in rclcpp
  // lands them as `mower_xesc.<leaf>` names on THIS node. rclcpp has no subhandles, so the
  // bridge below declares-if-unset the dotted names (dynamic typing so the deployed spelling
  // lands) and copies each supplied value to the leaf name the H2 façade and the ported
  // VescDriver read on the node they are handed (xesc_driver.cpp:18-24, vesc_driver.cpp:71-118
  // — declared there; the declare-if-unset guard means this bridge never re-declares).
  // The set is the shipped nesting in comms_params.yaml — adding a key there without adding it
  // here leaves the blade on its "not specified" path, visibly in the log.
  static const char *blade_keys[] = {"xesc_type", "serial_port", "motor_pole_pairs", "has_motor_temp",
                                     "min_motor_rpm_critical", "min_motor_rpm", "max_motor_rpm"};
  bool blade_param_present = false;
  for (const char *leaf : blade_keys) {
    const std::string dotted = std::string("mower_xesc.") + leaf;
    if (!node->has_parameter(dotted)) {
      node->declare_parameter(dotted, rclcpp::ParameterValue(), mower_logic::dynamicDescriptor());
    }
    const auto v = node->get_parameter(dotted);
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) continue;
    if (std::strcmp(leaf, "xesc_type") == 0) blade_param_present = true;  // the hasParam("xesc_type") gate (:1218)
    if (!node->has_parameter(leaf)) {
      node->declare_parameter(leaf, rclcpp::ParameterValue(), mower_logic::dynamicDescriptor());
    }
    node->set_parameter(rclcpp::Parameter(leaf, v.get_parameter_value()));
  }
  if (blade_param_present && mower_esc_enabled) {
    mow_xesc_interface = new xesc_driver::XescDriver(node);
  } else {
    mow_xesc_interface = nullptr;
  }

  status_pub = node->create_publisher<mower_msgs::msg::Status>("mower/status", 1);
  uss_pub = node->create_publisher<sensor_msgs::msg::Range>("mower/uss", USS_COUNT);
  contact_pub = node->create_publisher<contact_sensor_layer::msg::Contact>("mower/bumper", CONTACT_COUNT);

  sensor_imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 1);
  if(publish_mag) {
    sensor_mag_pub = node->create_publisher<sensor_msgs::msg::MagneticField>("imu/mag", 1);
  }
  cmd_vel_safe_pub = node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_safe", 1);
  measured_vel_pub = node->create_publisher<geometry_msgs::msg::TwistStamped>("mower/measured_vel", 1);

  mow_service =
      node->create_service<mower_msgs::srv::MowerControlSrv>("mower_service/mow_enabled", setMowEnabled);
  emergency_service =
      node->create_service<mower_msgs::srv::EmergencyModeSrv>("mower_service/emergency", setEmergencyMode);
  // cmd_vel: ROS 1 depth 0 (infinite) + tcpNoDelay: depth 10 reliable stands in (no Jazzy QoS
  // semantic this gate depends on; §2.6), the pair at §2.6.
  cmd_vel_sub =
      node->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10, onCmdVelReceived);
  high_level_status_sub =
      node->create_subscription<mower_msgs::msg::HighLevelStatus>("/mower_logic/current_state", 10, highLevelStatusReceived);
  publish_timer =
      node->create_wall_timer(std::chrono::milliseconds(20), publishActuatorsTimerTask);
  uptime_timer =
      node->create_wall_timer(std::chrono::milliseconds(10000), sensorboardUptimeMonitorTask);

  // ── The configuration client surface (ruling A; see header note) ──
  // /parameter_events, filtered to /mower_logic, ∩ the 61 names — the push-equivalent of the
  // ROS 1 reconfigureCB. Any relevant change triggers an async re-fetch (the store is the
  // source; a change-event payload alone can be partial).
  logic_param_events_sub = node->create_subscription<rcl_interfaces::msg::ParameterEvent>(
      // QoS of the parameter-event publisher itself (rcl's profile), not a free choice.
      "/parameter_events", rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_parameter_events)),
      [](const rcl_interfaces::msg::ParameterEvent &event) {
        if (event.node != "/mower_logic") return;
        bool relevant = false;
        for (const auto &name : event.changed_parameters) {
          if (mower_logic::isConfigParameter(name.name)) { relevant = true; break; }
        }
        if (relevant) requestLogicConfig();
      });

  // Initial fetch (the DR client's initial push). If /mower_logic is not up yet, a wall timer
  // retries — never a blocking wait on this thread (README:265-273).
  requestLogicConfig();
  config_retry_timer = node->create_wall_timer(
      std::chrono::seconds(5), []() {
        if (!logic_config_fetched.load()) requestLogicConfig();
      });

  // drive_type selection: the if / if-else shape of :1242-1249 is PRESERVED verbatim —
  // drive_type=hoverboard is fatal at startup even in the ROS 1 original (fall-through into
  // the else's FATAL); recorded as a finding (task-78), a fix is a decision for the final-port
  // audit, not for this translation.
  if (drive_type == "hoverboard") {
      wheel_drive = std::make_unique<HoverboardDrive>();
  } if(drive_type == "odrive") {
      wheel_drive = std::make_unique<ODriveDrive>();
  } else {
      RCLCPP_FATAL_STREAM(node->get_logger(), "[mower_comms] Unknown drive_type: " << drive_type);
      if (mow_xesc_interface) delete mow_xesc_interface;
      mow_xesc_interface = nullptr;
      releaseAll();
      rclcpp::shutdown();
      return 1;
  }
  if (!wheel_drive->init(node)) {
      RCLCPP_FATAL(node->get_logger(), "[mower_comms] Failed to initialize wheel drive interface");
      if (mow_xesc_interface) delete mow_xesc_interface;
      mow_xesc_interface = nullptr;
      releaseAll();
      rclcpp::shutdown();
      return 1;
  }

  #ifdef HOVERBOARD_ODOM
    rear_odom_sub =
      node->create_subscription<nav_msgs::msg::Odometry>("/rear/velocity_controller/odom", 10, onRearOdomReceived);
    front_odom_sub =
      node->create_subscription<nav_msgs::msg::Odometry>("/front/velocity_controller/odom", 10, onFrontOdomReceived);
  #endif

  size_t buflen = 1000;
  // ROS 1 used a VLA here (a GNU extension, not standard C++); a sized vector is the
  // mechanical equivalent, same capacity, no behaviour change.
  std::vector<uint8_t> buffer(buflen);
  std::vector<uint8_t> buffer_decoded(buflen);
  size_t read = 0;
  // don't change, we need to wait for arduino to boot before actually sending stuff
  const std::chrono::seconds retryDelay(5);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spin_thread([&exec]() { exec.spin(); });  // the AsyncSpinner(1) equivalent
  while (rclcpp::ok()) {
    if (!serial_port->isOpen()) {
      RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] connecting serial interface: " << ll_serial_port_name);
      allow_send = false;
      try {
        serial_port->setPort(ll_serial_port_name);
        serial_port->setBaudrate(LL_PORT_BAUD_RATE);
        auto to = serial::Timeout::simpleTimeout(100);
        serial_port->setTimeout(to);
        serial_port->open();

        // wait for controller to boot
        rclcpp::sleep_for(retryDelay);
        // this will only be set if no error was set

        allow_send = true;

        // Request diagnostic measurements from sensorboard on every connect
        ConfigValue diag_val{};
        configTracker.scheduleUpdate(ConfigAddress::MEAS_RESTART_REASON, 0, diag_val);
        configTracker.scheduleUpdate(ConfigAddress::MEAS_UPTIME, 0, diag_val);
        configTracker.scheduleUpdate(ConfigAddress::MEAS_FW_BUILD_NUMBER, 0, diag_val);
        configTracker.scheduleUpdate(ConfigAddress::MEAS_FW_VERSION, 0, diag_val);
      } catch (std::exception &e) {
        rclcpp::sleep_for(retryDelay);
        RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Error during reconnect.");
      }
    }
    size_t bytes_read = 0;
    try {
      // Per-byte read at the seam, unchanged granularity (§0.3 ruling; the ON-path tap exports
      // one record per seam call, which is why the safety-port cost note Ⓥ2 carries the 11.5k
      // msg/s upper bound). ONE read(1) per loop iteration — do not "improve" this.
      const std::vector<uint8_t> chunk = serial_port->read(1);
      bytes_read = chunk.size();
      if (bytes_read) buffer[read] = chunk[0];
    } catch (std::exception &e) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Error reading serial_port. Closing Connection.");
      serial_port->close();
      rclcpp::sleep_for(retryDelay);
    }
    if (read + bytes_read >= buflen) {
      read = 0;
      bytes_read = 0;
      RCLCPP_ERROR_STREAM(node->get_logger(), "[mower_comms] Prevented buffer overflow. There is a problem with the serial comms.");
    }
    if (bytes_read) {
      if (buffer[read] == 0) {
        // end of packet found
        size_t data_size = cobs.decode(buffer.data(), read, buffer_decoded.data());

        // first, check the CRC
        if (data_size < 3) {
          // We don't even have one byte of data
          // (type + crc = 3 bytes already)
          RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] Got empty packet from Low Level Board");
        } else {
          // We have at least 1 byte of data, check the CRC
          crc.reset();
          // We start at the second byte (ignore the type) and process (data_size- byte for type - 2 bytes for CRC)
          // bytes.
          crc.process_bytes(buffer_decoded.data(), data_size - 2);
          uint16_t checksum = crc.checksum();
          uint16_t received_checksum = *(uint16_t *)(buffer_decoded.data() + data_size - 2);
          if (checksum == received_checksum) {
            // Packet checksum is OK, log and process
            //std::string hex_str;
            //for (size_t i = 0; i < data_size; i++) {
            //  char buf[4];
            //  snprintf(buf, sizeof(buf), "%02X ", (uint8_t)buffer_decoded[i]);
            //  hex_str += buf;
            //}
            //RCLCPP_INFO_STREAM(node->get_logger(), "[mower_comms] recvLL [" << hex_str << "] type=0x"
            //      << std::hex << (int)buffer_decoded[0] << std::dec);

            // Packet checksum is OK, process it
            switch (buffer_decoded[0]) {
              case PACKET_ID_LL_STATUS:
                if (data_size == sizeof(struct ll_status)) {
                  handleLowLevelStatus((struct ll_status *)buffer_decoded.data());
                } else {
                  RCLCPP_WARN_STREAM(
                      node->get_logger(), "[mower_comms] Low Level Board sent a valid packet with the wrong size. Type was STATUS");
                }
                break;
              case PACKET_ID_LL_IMU:
                if (data_size == sizeof(struct ll_imu)) {
                  handleLowLevelIMU((struct ll_imu *)buffer_decoded.data());
                } else {
                  RCLCPP_WARN_STREAM(
                      node->get_logger(), "[mower_comms] Low Level Board sent a valid packet with the wrong size. Type was IMU");
                }
                break;
              // case PACKET_ID_LL_UI_EVENT:
              //   if (data_size == sizeof(struct ll_ui_event)) {
              //     handleLowLevelUIEvent((struct ll_ui_event *)buffer_decoded.data());
              //   } else {
              //     RCLCPP_WARN_STREAM(
              //         "[mower_comms] Low Level Board sent a valid packet with the wrong size. Type was UI_EVENT");
              //   }
              //   break;
              case PACKET_ID_LL_HIGH_LEVEL_CONFIG_GET:
              case PACKET_ID_LL_HIGH_LEVEL_CONFIG_SET:
              case PACKET_ID_LL_HIGH_LEVEL_CONFIG_ERR:
                if (data_size == sizeof(struct ll_high_level_config)) {
                  handleLowLevelConfig((struct ll_high_level_config *)buffer_decoded.data());
                } else {
                  RCLCPP_WARN_STREAM(
                      node->get_logger(), "[mower_comms] Low Level Board sent a valid packet with the wrong size. Type was HIGH_LEVEL_CONFIG");
                }
                break;
              default: RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Got unknown packet from Low Level Board"); break;
            }
          } else {
            RCLCPP_WARN_STREAM(node->get_logger(), "[mower_comms] Got invalid checksum from Low Level Board");
          }
        }

        read = 0;
      } else {
        read += bytes_read;
      }
    }
  }

  exec.cancel();
  spin_thread.join();

  if (mow_xesc_interface) {
    mow_xesc_interface->setDutyCycle(0.0);
    mow_xesc_interface->stop();
  }
  last_cmd_twist.linear.x = 0;
  last_cmd_twist.angular.z = 0;
  publishActuators();
  // left_xesc_interface->stop();
  // right_xesc_interface->stop();

  if (mow_xesc_interface) {
    delete mow_xesc_interface;
  }

  releaseAll();
  rclcpp::shutdown();
  return 0;
}
