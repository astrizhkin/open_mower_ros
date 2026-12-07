// Created by Clemens Elflein on 3/28/22.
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

// ROS 2 (ament / rclcpp) port — task-278.
//
// What this executable does is unchanged: it republishes the mower's sensors as
// xbot_monitoring/sensors/<id>/{info,data} and a combined xbot_monitoring/robot_state.
//
// The two things that had no ROS 2 equivalent and what replaced them:
//   * dynamic_reconfigure::Client on /mower_logic. There is no Jazzy dynamic_reconfigure, so the
//     config is read with a parameter client and re-read on a timer. The push model is gone; the
//     poll interval is 1 s, which is well inside the 2 Hz the sensor output is already rate-limited
//     to. The client is ASYNC and the timer reads the cache its responses fill, never a service:
//     the blocking client spun this node a second time while its own executor was spinning it, and
//     that aborted the node on every boot (task-295 — see the block at the parameter clients).
//   * ros::NodeHandle("/mower_comms") + paramNh->param(...). ROS 1 had a GLOBAL parameter server,
//     so this node could read another node's parameters by name. ROS 2 parameters belong to a node
//     and are read through a parameter client. The names are preserved except for the separator:
//     ROS 2 parameter names cannot contain '/', so `mower_xesc/min_motor_rpm` becomes
//     `mower_xesc.min_motor_rpm`. The defaults are unchanged, and on the deployed mower every one
//     of those keys is commented out in comms_params.yaml, so the defaults are what the deployed
//     machine actually uses.

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/parameter_client.hpp"

#include "mower_logic/MowerLogicConfig.h"
#include "mower_logic/node_state.h"

#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float32.hpp"

#include "mower_msgs/msg/high_level_status.hpp"
#include "mower_msgs/msg/status.hpp"
#include "xbot_msgs/msg/absolute_pose.hpp"
#include "xbot_msgs/msg/robot_state.hpp"
#include "xbot_msgs/msg/sensor_data_double.hpp"
#include "xbot_msgs/msg/sensor_info.hpp"

// node_state.h declares these; each executable in this package defines its own set.
rclcpp::Node::SharedPtr n;
rclcpp::Clock::SharedPtr nodeClock;
rclcpp::Context::SharedPtr nodeContext;

rclcpp::Publisher<xbot_msgs::msg::RobotState>::SharedPtr state_pub;
xbot_msgs::msg::RobotState state;

rclcpp::Time last_status_update = mower_logic::zeroTime();
rclcpp::Time last_pose_update = mower_logic::zeroTime();
rclcpp::Time last_odom_3d_update = mower_logic::zeroTime();

// The ROS 1 "/mower_comms" NodeHandle, and the dynamic_reconfigure client on /mower_logic.
//
// They are ASYNC clients, and the type is the fix, not a style choice (task-295). rclcpp's blocking
// SyncParametersClient spins the node it was constructed with:
// rclcpp/executors.hpp's spin_until_future_complete builds a temporary SingleThreadedExecutor and
// executors::spin_node_until_future_complete calls executor.add_node(node_ptr) (line 94 of the
// header in the pinned dev image). Handing it THIS node therefore added /monitoring to a second
// executor while the SingleThreadedExecutor in main() already owned it, and Executor::add_node
// answers that with std::runtime_error("Node '/monitoring' has already been added to an executor.")
// — the string is in the installed librclcpp.so. Thrown from the config timer's callback it escapes
// the spin, reaches std::terminate and aborts the node with signal 6 on every boot.
//
// AsyncParametersClient spins nothing: it returns a future, and the node's own executor completes
// it. The getters below read the cache those responses fill, so no callback in this file waits on a
// service — which is the rule rclcpp states for its own helper ("does not work recursively; can't
// call spin_node_until_future_complete inside a callback executed by an executor", same header,
// lines 92-93). The topic and message contract of this node is untouched by that: what changed is
// where a parameter value is read from, never what is published.
std::shared_ptr<rclcpp::AsyncParametersClient> commsParams;
std::shared_ptr<rclcpp::AsyncParametersClient> logicParams;

// What this file has asked each target for, and the last value received for each name. The names
// enter these sets from the read sites themselves, so the request set is exactly the set the file
// reads. One batched request per target per poll tick; nothing waits for it.
std::set<std::string> commsWanted;
std::set<std::string> logicWanted;
std::map<std::string, rclcpp::Parameter> commsValues;
std::map<std::string, rclcpp::Parameter> logicValues;
std::shared_future<std::vector<rclcpp::Parameter>> commsPending;
std::shared_future<std::vector<rclcpp::Parameter>> logicPending;
// The target's own declared parameter names, and the request that fetches them. Re-fetched every
// tick: it is what makes the value batch safe to send (see requestParameters) and it follows a
// target that restarts and re-declares.
std::shared_future<rcl_interfaces::msg::ListParametersResult> commsNamesPending;
std::shared_future<rcl_interfaces::msg::ListParametersResult> logicNamesPending;
std::set<std::string> commsDeclared;
std::set<std::string> logicDeclared;
mower_logic::MowerLogicConfig mower_logic_config;

// Node names are parameters so a rename is a launch edit, not a code edit.
std::string comms_node_name = "/mower_comms";
std::string logic_node_name = "/mower_logic";

using StatusPtr = mower_msgs::msg::Status::ConstSharedPtr;

// ROS 2 parameter names cannot contain '/'. The ROS 1 reads were `mower_xesc/max_pcb_temp`; the
// ROS 2 name is `mower_xesc.max_pcb_temp`. Leaf names and defaults are unchanged.
static std::string dotted(const std::string& path) {
  std::string out = path;
  std::replace(out.begin(), out.end(), '/', '.');
  return out;
}

// Cache reads. A name no one has answered yet — or answered with a type this reader does not use —
// yields the default. That is what the ROS 1 read yielded when the parameter server had no value,
// and it is what the blocking client returned when the target node was not there: on this branch
// /mower_comms is not built, so the defaults are the deployed answer for the xesc names either way.
static double cachedNumber(const std::map<std::string, rclcpp::Parameter>& values,
                           const std::string& name, double def) {
  const auto it = values.find(name);
  if (it == values.end()) return def;
  switch (it->second.get_type()) {
    case rclcpp::ParameterType::PARAMETER_DOUBLE: return it->second.as_double();
    case rclcpp::ParameterType::PARAMETER_INTEGER: return static_cast<double>(it->second.as_int());
    default: return def;
  }
}

static int64_t cachedInteger(const std::map<std::string, rclcpp::Parameter>& values,
                             const std::string& name, int64_t def) {
  const auto it = values.find(name);
  if (it == values.end()) return def;
  switch (it->second.get_type()) {
    case rclcpp::ParameterType::PARAMETER_INTEGER: return it->second.as_int();
    case rclcpp::ParameterType::PARAMETER_DOUBLE: return static_cast<int64_t>(it->second.as_double());
    default: return def;
  }
}

static bool cachedBool(const std::map<std::string, rclcpp::Parameter>& values,
                       const std::string& name, bool def) {
  const auto it = values.find(name);
  if (it == values.end()) return def;
  return it->second.get_type() == rclcpp::ParameterType::PARAMETER_BOOL ? it->second.as_bool() : def;
}

static std::string cachedString(const std::map<std::string, rclcpp::Parameter>& values,
                                const std::string& name, const char* def) {
  const auto it = values.find(name);
  if (it == values.end()) return std::string(def);
  return it->second.get_type() == rclcpp::ParameterType::PARAMETER_STRING ? it->second.as_string()
                                                                        : std::string(def);
}

static double commsParam(const std::string& path, double def) {
  if (!commsParams || !nodeContext->is_valid()) {
    return def;
  }
  const std::string name = dotted(path);
  commsWanted.insert(name);
  return cachedNumber(commsValues, name, def);
}

static bool commsParamBool(const std::string& path, bool def) {
  if (!commsParams || !nodeContext->is_valid()) {
    return def;
  }
  const std::string name = dotted(path);
  commsWanted.insert(name);
  return cachedBool(commsValues, name, def);
}

static bool logicParamBool(const std::string& name, bool def) {
  if (!logicParams || !nodeContext->is_valid()) {
    return def;
  }
  logicWanted.insert(name);
  return cachedBool(logicValues, name, def);
}

static int64_t logicParamInteger(const std::string& name, int64_t def) {
  if (!logicParams || !nodeContext->is_valid()) {
    return def;
  }
  logicWanted.insert(name);
  return cachedInteger(logicValues, name, def);
}

static double logicParamNumber(const std::string& name, double def) {
  if (!logicParams || !nodeContext->is_valid()) {
    return def;
  }
  logicWanted.insert(name);
  return cachedNumber(logicValues, name, def);
}

static std::string logicParamString(const std::string& name, const char* def) {
  if (!logicParams || !nodeContext->is_valid()) {
    return def;
  }
  logicWanted.insert(name);
  return cachedString(logicValues, name, def);
}

// Merge a received response into the cache. Returns whether any value moved or appeared, because
// that is what decides whether the latched sensor info has to be re-published. A response that has
// not arrived is left in flight: this function never waits, and that is the point — waiting here is
// what added this node to a second executor.
static bool harvest(std::shared_future<std::vector<rclcpp::Parameter>>& pending,
                    std::map<std::string, rclcpp::Parameter>& values) {
  if (!pending.valid() || pending.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    return false;
  }
  bool changed = false;
  for (const auto& parameter : pending.get()) {
    const auto it = values.find(parameter.get_name());
    if (it == values.end() || !(it->second == parameter)) {
      values[parameter.get_name()] = parameter;
      changed = true;
    }
  }
  pending = std::shared_future<std::vector<rclcpp::Parameter>>();
  return changed;
}

// One batched request per target per poll, and only while that target's parameter services are in
// the graph. service_is_ready() is a graph check, not a wait: a target that is not there gets no
// request this tick, which is the same answer the defaults already gave. A request left in flight
// by a target that went away is dropped, so the poll cannot stop for good when /mower_logic is
// restarted.
//
// The batch has to be restricted to names the TARGET declares, and that is a measured property of
// rcl, not a style choice: a get_parameters request that contains even one name the node has not
// declared is answered with an EMPTY value list. Measured on /mower_logic (task-295 evidence,
// 30-/32-param-service-probe): 15 declared names -> 15 values; ['battery_full_voltage',
// 'no_such_name_at_all'] -> 0 values, in either order; a single undeclared name -> 0 values, not one
// PARAMETER_NOT_SET entry. So the declared set is fetched with list_parameters each tick and the
// value batch is the intersection. A name the target does not declare keeps its default, which is
// the answer the pre-fix per-name read returned for it: the launch hands /mower_logic
// `ignore_charging_current` without that node declaring it (src/mower_logic/PORT-NOTES.md), and the
// xesc leaf names are commented out in the deployed comms_params.yaml.
static bool harvestNames(std::shared_future<rcl_interfaces::msg::ListParametersResult>& pending,
                         std::set<std::string>& declared) {
  if (!pending.valid() || pending.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    return false;
  }
  declared.clear();
  for (const auto& name : pending.get().names) {
    declared.insert(name);
  }
  pending = std::shared_future<rcl_interfaces::msg::ListParametersResult>();
  return true;
}

static std::vector<std::string> batchFor(const std::set<std::string>& wanted,
                                         const std::set<std::string>& declared) {
  std::vector<std::string> names;
  for (const auto& name : wanted) {
    if (declared.count(name) != 0) {
      names.push_back(name);
    }
  }
  return names;
}

static void requestParameters() {
  if (commsParams) {
    const bool commsReady = commsParams->service_is_ready();
    if (!commsReady) {
      commsPending = std::shared_future<std::vector<rclcpp::Parameter>>();
      commsNamesPending = std::shared_future<rcl_interfaces::msg::ListParametersResult>();
      commsDeclared.clear();
    } else {
      if (!commsNamesPending.valid()) {
        commsNamesPending = commsParams->list_parameters(std::vector<std::string>(), 0);
      }
      const std::vector<std::string> batch = batchFor(commsWanted, commsDeclared);
      if (!batch.empty() && !commsPending.valid()) {
        commsPending = commsParams->get_parameters(batch);
      }
    }
  }
  if (logicParams) {
    const bool logicReady = logicParams->service_is_ready();
    if (!logicReady) {
      logicPending = std::shared_future<std::vector<rclcpp::Parameter>>();
      logicNamesPending = std::shared_future<rcl_interfaces::msg::ListParametersResult>();
      logicDeclared.clear();
    } else {
      if (!logicNamesPending.valid()) {
        logicNamesPending = logicParams->list_parameters(std::vector<std::string>(), 0);
      }
      const std::vector<std::string> batch = batchFor(logicWanted, logicDeclared);
      if (!batch.empty() && !logicPending.valid()) {
        logicPending = logicParams->get_parameters(batch);
      }
    }
  }
}

// Sensor configuration
struct SensorConfig {
  std::string name;  // Speaking name, used in sensor widget
  std::string unit;  // Unit like A, V, ...
  uint8_t value_desc;
  uint16_t e3_key;   // E3 sensor key (0x04xx), 0 if not assigned
  std::function<double(StatusPtr)> getStatusSensorValueCB = nullptr;
  std::function<void(SensorConfig& sensor_config)> setSensorLimitsCB = nullptr;
  std::string param_path = "";              // Path to parameters
  std::function<bool()> existCB = nullptr;  // nullptr = no callback for exist check = enabled
  xbot_msgs::msg::SensorInfo si;            // SensorInfo Msg
  rclcpp::Publisher<xbot_msgs::msg::SensorInfo>::SharedPtr si_pub;
  rclcpp::Publisher<xbot_msgs::msg::SensorDataDouble>::SharedPtr data_pub;
};

// Forward declare set_limits_* callback functions
void set_limits_battery_v(SensorConfig& sensor_config);
void set_limits_battery_current(SensorConfig& sensor_config);
void set_limits_battery_soc(SensorConfig& sensor_config);
void set_limits_battery_temperature(SensorConfig& sensor_config);
void set_limits_charge_v(SensorConfig& sensor_config);
void set_limits_esc_temp(SensorConfig& sensor_config);
void set_limits_mow_motor_current(SensorConfig& sensor_config);
void set_limits_mow_motor_rpm(SensorConfig& sensor_config);
void set_limits_mow_motor_temp(SensorConfig& sensor_config);

// Place all sensors in a key=sensor.id -> SensorConfig map
// clang-format off
std::map<std::string, SensorConfig> sensor_configs{
  {"om_v_charge",          {"V Charge",         "V",   xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_VOLTAGE,   0x0400, [](StatusPtr msg) { return msg->v_charge; }, &set_limits_charge_v}},
  {"om_v_battery",         {"V Battery",        "V",   xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_VOLTAGE,   0x0401, [](StatusPtr msg) { return msg->v_battery; }, &set_limits_battery_v}},
  {"om_battery_soc",       {"Battery SOC",      "%",   xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_PERCENT,   0x0000, [](StatusPtr msg) { return msg->battery_soc; }, &set_limits_battery_soc}},
  {"om_battery_current",   {"Battery Current",  "A",   xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_CURRENT,   0x0403, [](StatusPtr msg) { return msg->battery_current; }, &set_limits_battery_current, "", [](){ return !logicParamBool("ignore_charging_current", false); }}},
  {"om_battery_temperature",{"Battery Temp",    "deg.C",xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,0x0404, [](StatusPtr msg) { return msg->battery_temperature; }, &set_limits_battery_temperature}},
  {"om_rear_esc_temp",     {"Rear ESC Temp",    "deg.C",xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,0x0405, [](StatusPtr msg) { return msg->rear_left_esc_status.temperature_pcb; }, &set_limits_esc_temp, "rear_left_xesc"}},
  //{"om_rear_left_esc_temp", {"Rear Left ESC Temp", "deg.C", xbot_msgs::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,  0x0406, [](StatusPtr msg) { return msg->rear_left_esc_status.temperature_pcb; }, &set_limits_esc_temp, "rear_left_xesc"}},
  //{"om_rear_right_esc_temp",{"Rear Right ESC Temp","deg.C", xbot_msgs::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,  0x0407, [](StatusPtr msg) { return msg->rear_right_esc_status.temperature_pcb; }, &set_limits_esc_temp, "rear_right_xesc"}},
  {"om_front_esc_temp",    {"Front ESC Temp",   "deg.C",xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,0x0408, [](StatusPtr msg) { return msg->front_left_esc_status.temperature_pcb; }, &set_limits_esc_temp, "front_left_xesc"}},
  //{"om_front_left_esc_temp", {"Front Left ESC Temp", "deg.C", xbot_msgs::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,0x0409, [](StatusPtr msg) { return msg->front_left_esc_status.temperature_pcb; }, &set_limits_esc_temp, "front_left_xesc"}},
  //{"om_front_right_esc_temp",{"Front Right ESC Temp","deg.C", xbot_msgs::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,0x040A, [](StatusPtr msg) { return msg->front_right_esc_status.temperature_pcb; }, &set_limits_esc_temp, "front_right_xesc"}},
  {"om_mow_esc_temp",      {"Mow ESC Temp",     "deg.C",xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,0x040B, [](StatusPtr msg) { return msg->mow_esc_status.temperature_pcb; }, &set_limits_esc_temp, "mower_xesc"}},
  {"om_mow_motor_temp",    {"Mow Motor Temp",   "deg.C",xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE,0x040C, [](StatusPtr msg) { return msg->mow_esc_status.temperature_motor; }, &set_limits_mow_motor_temp, "mower_xesc", [](){ return commsParamBool("mower_xesc/has_motor_temp", true); }}},
  {"om_mow_motor_current", {"Mow Motor Current","A",   xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_CURRENT,   0x040D, [](StatusPtr msg) { return msg->mow_esc_status.current; }, &set_limits_mow_motor_current, "mower_xesc"}},
  {"om_mow_motor_rpm",     {"Mow Motor RPM",    "rpm", xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_RPM,       0x040E, [](StatusPtr msg) { return msg->mow_esc_status.rpm; }, &set_limits_mow_motor_rpm, "mower_xesc"}},
  {"om_gps_accuracy",      {"GPS Accuracy",     "m",   xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_DISTANCE, 0x040F}},
  {"om_rssi",              {"Radio RSSI",       "dBm", xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_SIGNAL,   0x0410}},
  {"om_surface_angle",     {"Surface Angle",    "deg", xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_DEGREE,   0x0000}},
  {"om_height",            {"Height",           "m",   xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_DISTANCE, 0x0000}},
};
// clang-format on

void status(const mower_msgs::msg::Status::SharedPtr msg) {
  // Rate limit to 2Hz
  rclcpp::Time stamp(msg->stamp);
  if ((stamp - last_status_update).seconds() < 0.5) return;
  last_status_update = stamp;

  xbot_msgs::msg::SensorDataDouble sensor_data;
  sensor_data.stamp = msg->stamp;

  for (auto& sc_pair : sensor_configs) {
    // Skip if sensor doesn't exists or is disabled
    if (sc_pair.second.existCB && !sc_pair.second.existCB()) continue;

    if (sc_pair.second.getStatusSensorValueCB) {
      sensor_data.data = sc_pair.second.getStatusSensorValueCB(msg);
      sc_pair.second.data_pub->publish(sensor_data);
    }
  }

  state.emergency_high_level = msg->emergency_high_level;
  state.emergency_low_level = msg->emergency_low_level;
  state_pub->publish(state);
}

void high_level_status(const mower_msgs::msg::HighLevelStatus::SharedPtr msg) {
  state.gps_percentage = msg->gps_quality_percent;
  state.current_state = msg->state_name;
  state.current_sub_state = msg->sub_state_name;
  state.current_area = msg->current_area;
  state.current_path = msg->current_path;
  state.current_pose_index = msg->current_pose_index;
  state.battery_percentage = msg->battery_percent;
  state.emergency = msg->emergency;
  state.is_charging = msg->is_charging;
  state.state = msg->state;

  state_pub->publish(state);
}

double getNormalGravityAngle(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
  tf2::Vector3 normalGravityVector(0.0, 0.0, 9.81);
  // Built from the components instead of tf2::fromMsg(): the conversion's definition is not in the
  // tf2 library this package links (measured: undefined reference to
  // tf2::fromMsg(geometry_msgs::msg::Quaternion const&, tf2::Quaternion&)), and the four-argument
  // constructor is the same value with no conversion step.
  tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                    msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
  tf2::Vector3 actualGravityVector = tf2::quatRotate(q, normalGravityVector);
  return normalGravityVector.angle(actualGravityVector);
}

void odom_received(const nav_msgs::msg::Odometry::SharedPtr msg) {
  state.robot_odom_3d = *msg;

  // Rate limit to 2Hz
  rclcpp::Time stamp(msg->header.stamp);
  if ((stamp - last_odom_3d_update).seconds() < 0.5) return;
  last_odom_3d_update = stamp;

  xbot_msgs::msg::SensorDataDouble sensor_data;
  sensor_data.stamp = msg->header.stamp;

  sensor_data.data = getNormalGravityAngle(msg) * 180 / M_PI;
  auto sc_it = sensor_configs.find("om_surface_angle");
  if (sc_it != std::end(sensor_configs)) {
    sc_it->second.data_pub->publish(sensor_data);
  }

  sensor_data.data = msg->pose.pose.position.z;
  sc_it = sensor_configs.find("om_height");
  if (sc_it != std::end(sensor_configs)) {
    sc_it->second.data_pub->publish(sensor_data);
  }
}

void pose_received(const xbot_msgs::msg::AbsolutePose::SharedPtr msg) {
  state.robot_pose = *msg;

  // Rate limit to 2Hz
  rclcpp::Time stamp(msg->header.stamp);
  if ((stamp - last_pose_update).seconds() < 0.5) return;
  last_pose_update = stamp;

  xbot_msgs::msg::SensorDataDouble sensor_data;
  sensor_data.stamp = msg->header.stamp;

  sensor_data.data = msg->position_accuracy;
  auto sc_it = sensor_configs.find("om_gps_accuracy");
  if (sc_it != std::end(sensor_configs)) {
    sc_it->second.data_pub->publish(sensor_data);
  }
}

void rssi_received(const std_msgs::msg::Float32::SharedPtr msg) {
  // Publish immediately — don't wait for a Status message
  auto sc_it = sensor_configs.find("om_rssi");
  if (sc_it != std::end(sensor_configs)) {
    xbot_msgs::msg::SensorDataDouble sensor_data;
    sensor_data.stamp = mower_logic::nowMsg();
    sensor_data.data = msg->data;
    sc_it->second.data_pub->publish(sensor_data);
  }
}

void set_limits_battery_v(SensorConfig& sensor_config) {
  sensor_config.si.lower_critical_value = mower_logic_config.battery_low_voltage;
  sensor_config.si.min_value = mower_logic_config.battery_empty_voltage;
  sensor_config.si.max_value = mower_logic_config.battery_full_voltage;
  sensor_config.si.upper_critical_value = mower_logic_config.charge_stop_voltage;
}

void set_limits_battery_soc(SensorConfig& sensor_config) {
  sensor_config.si.lower_critical_value = mower_logic_config.battery_low_soc;  // maybe battery_shutdown_soc
  sensor_config.si.min_value = 0;
  sensor_config.si.max_value = 100;
  sensor_config.si.upper_critical_value = mower_logic_config.charge_stop_soc;
}

void set_limits_battery_temperature(SensorConfig& sensor_config) {
  sensor_config.si.lower_critical_value = mower_logic_config.charge_min_battery_temperature;
  sensor_config.si.upper_critical_value = mower_logic_config.charge_max_battery_temperature;
}

void set_limits_charge_v(SensorConfig& sensor_config) {
  sensor_config.si.upper_critical_value = mower_logic_config.charge_start_voltage;
  sensor_config.si.min_value = mower_logic_config.charger_min_voltage;
  sensor_config.si.max_value = mower_logic_config.charger_max_voltage;
  sensor_config.si.upper_critical_value = mower_logic_config.charge_stop_voltage;
}

void set_limits_battery_current(SensorConfig& sensor_config) {
  sensor_config.si.lower_critical_value = mower_logic_config.charge_stop_current;
  sensor_config.si.upper_critical_value = mower_logic_config.charge_max_current;
}

void set_limits_esc_temp(SensorConfig& sensor_config) {
  sensor_config.si.max_value = commsParam(sensor_config.param_path + "/max_pcb_temp", 0);
}

void set_limits_mow_motor_current(SensorConfig& sensor_config) {
  sensor_config.si.upper_critical_value = commsParam(sensor_config.param_path + "/motor_current_limit", 0.0f);
}

void set_limits_mow_motor_rpm(SensorConfig& sensor_config) {
  // Use the labeled YF-C500 mow motor value (3800 rpm) for default threshold estimations...
  sensor_config.si.lower_critical_value = commsParam(sensor_config.param_path + "/min_motor_rpm_critical", 2300);
  sensor_config.si.min_value = commsParam(sensor_config.param_path + "/min_motor_rpm", 2800);
  sensor_config.si.max_value = commsParam(sensor_config.param_path + "/max_motor_rpm", 3800);
}

void set_limits_mow_motor_temp(SensorConfig& sensor_config) {
  // mower_config settings have precedence before xesc param file because user editable
  sensor_config.si.max_value = (mower_logic_config.motor_hot_temperature ?: commsParam(sensor_config.param_path + "/max_motor_temp", 0.0f));
  sensor_config.si.min_value = (mower_logic_config.motor_cold_temperature ?: commsParam(sensor_config.param_path + "/min_motor_temp", 0.0f));
}

void registerSensors() {
  for (auto& sc_pair : sensor_configs) {
    if (sc_pair.second.existCB && !sc_pair.second.existCB()) {
      RCLCPP_INFO_STREAM(lg(), "Skipped monitoring of sensor " << sc_pair.first);
      continue;
    }

    sc_pair.second.si.sensor_id = sc_pair.first;
    sc_pair.second.si.sensor_name = sc_pair.second.name;

    sc_pair.second.si.unit = sc_pair.second.unit;
    sc_pair.second.si.e3_key = sc_pair.second.e3_key;
    sc_pair.second.si.value_type = xbot_msgs::msg::SensorInfo::TYPE_DOUBLE;
    sc_pair.second.si.value_description = sc_pair.second.value_desc;

    // Set sensor threshold values
    if (sc_pair.second.setSensorLimitsCB) sc_pair.second.setSensorLimitsCB(sc_pair.second);

    // Set has* sensor infos
    // FIXME: "has_min_max" is somehow confusing/misstakeable.
    // From the logic point of view, has_min_max should only be set if it has min as well as max limits,
    // but then it's somehow useless because i.e. for temperatures, we don't have a reasonable min value.
    // At least it doesn't make much sense to show i.e. a gauge from -15 to 80°C.
    // If has_min_max get set if min OR max is set, then it's useless again, because then we need to check
    // min as well as max for a limit value.
    // In my opinion, we can drop all has_* settings (except has_motor_temp) and let decide the view logic how to handle
    // the limits
    if (sc_pair.second.si.min_value && sc_pair.second.si.max_value) sc_pair.second.si.has_min_max = true;
    if (sc_pair.second.si.lower_critical_value) sc_pair.second.si.has_critical_low = true;
    if (sc_pair.second.si.upper_critical_value) sc_pair.second.si.has_critical_high = true;

    // The ROS 1 code re-advertised on every reconfigure. In rclcpp a second create_publisher on the
    // same name is a second publisher, not a re-declaration, so the publishers are created once and
    // the info message is re-published — same observable effect, no publisher leak.
    if (!sc_pair.second.si_pub) {
      // latched in the ROS 1 file (advertise(..., 1, true)) -> transient_local here
      sc_pair.second.si_pub = n->create_publisher<xbot_msgs::msg::SensorInfo>(
          "xbot_monitoring/sensors/" + sc_pair.first + "/info", rclcpp::QoS(1).transient_local());
    }
    if (!sc_pair.second.data_pub) {
      sc_pair.second.data_pub = n->create_publisher<xbot_msgs::msg::SensorDataDouble>(
          "xbot_monitoring/sensors/" + sc_pair.first + "/data", 10);
    }
    sc_pair.second.si_pub->publish(sc_pair.second.si);
  }
}

// The dynamic_reconfigure push is gone; this is the pull that replaces it. It compares the values
// the poll has already fetched for the 61 declared parameters of /mower_logic and, if anything
// changed, re-publishes the sensor info the way reconfigureCB did. It reads no service: the fetch is
// requestParameters()/harvest() above, and a read here that waited would put this node back into the
// second-executor abort (task-295).
void refreshLogicConfig(bool fetchedCommsChanged) {
  if (!logicParams || !nodeContext->is_valid()) {
    return;
  }
  mower_logic::MowerLogicConfig fresh;
  for (const auto& p : mower_logic::intParams()) {
    fresh.*(p.field) = static_cast<int>(logicParamInteger(p.name, static_cast<int64_t>(p.def)));
  }
  for (const auto& p : mower_logic::dblParams()) {
    fresh.*(p.field) = logicParamNumber(p.name, p.def);
  }
  for (const auto& p : mower_logic::boolParams()) {
    fresh.*(p.field) = logicParamBool(p.name, p.def);
  }
  for (const auto& p : mower_logic::strParams()) {
    fresh.*(p.field) = logicParamString(p.name, p.def);
  }

  const bool changed = fetchedCommsChanged ||
                       fresh.motor_hot_temperature != mower_logic_config.motor_hot_temperature ||
                       fresh.motor_cold_temperature != mower_logic_config.motor_cold_temperature ||
                       fresh.battery_low_voltage != mower_logic_config.battery_low_voltage ||
                       fresh.battery_empty_voltage != mower_logic_config.battery_empty_voltage ||
                       fresh.battery_full_voltage != mower_logic_config.battery_full_voltage ||
                       fresh.charge_stop_voltage != mower_logic_config.charge_stop_voltage ||
                       fresh.charge_start_voltage != mower_logic_config.charge_start_voltage ||
                       fresh.charge_stop_current != mower_logic_config.charge_stop_current ||
                       fresh.charge_max_current != mower_logic_config.charge_max_current ||
                       fresh.charge_min_battery_temperature != mower_logic_config.charge_min_battery_temperature ||
                       fresh.charge_max_battery_temperature != mower_logic_config.charge_max_battery_temperature ||
                       fresh.battery_low_soc != mower_logic_config.battery_low_soc ||
                       fresh.charge_stop_soc != mower_logic_config.charge_stop_soc ||
                       fresh.charger_min_voltage != mower_logic_config.charger_min_voltage ||
                       fresh.charger_max_voltage != mower_logic_config.charger_max_voltage;
  mower_logic_config = fresh;
  if (changed) {
    RCLCPP_INFO_STREAM(lg(), "Monitoring received new mower_logic config");
    registerSensors();
  }
}

// One tick of the config poll: take whatever has arrived, compare it, then ask for the next round.
// Nothing in this function waits for a service, which is why the node stays in exactly one executor —
// its own. The 1 s period is the value the port already had; it is well inside the 2 Hz the sensor
// output is rate-limited to.
void pollParameters() {
  if (!nodeContext->is_valid()) {
    return;
  }
  harvestNames(logicNamesPending, logicDeclared);
  harvestNames(commsNamesPending, commsDeclared);
  const bool commsMoved = harvest(commsPending, commsValues);
  harvest(logicPending, logicValues);
  refreshLogicConfig(commsMoved);
  requestParameters();
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  n = std::make_shared<rclcpp::Node>("monitoring");
  nodeClock = n->get_clock();
  nodeContext = n->get_node_base_interface()->get_context();

  n->declare_parameter("comms_node_name", comms_node_name);
  n->declare_parameter("logic_node_name", logic_node_name);
  comms_node_name = n->get_parameter("comms_node_name").as_string();
  logic_node_name = n->get_parameter("logic_node_name").as_string();

  // The defaults of the struct are the defaults of the .cfg record, which is what
  // MowerLogicConfig::__getDefault__() returned in the ROS 1 build.
  mower_logic_config = mower_logic::MowerLogicConfig{};

  logicParams = std::make_shared<rclcpp::AsyncParametersClient>(n, logic_node_name);
  commsParams = std::make_shared<rclcpp::AsyncParametersClient>(n, comms_node_name);

  registerSensors();

  // The config names this node compares, registered before the first request so the startup fetch
  // carries them. The same four tables refreshLogicConfig() reads, so the request set cannot drift
  // away from the compare set.
  for (const auto& p : mower_logic::intParams()) logicWanted.insert(p.name);
  for (const auto& p : mower_logic::dblParams()) logicWanted.insert(p.name);
  for (const auto& p : mower_logic::boolParams()) logicWanted.insert(p.name);
  for (const auto& p : mower_logic::strParams()) logicWanted.insert(p.name);

  // The startup fetch. Waiting on this node is legal only here — before it belongs to any executor —
  // and that is precisely where the pre-fix blocking reads were; rclcpp's own helper says as much
  // (executors.hpp:92-93). It runs in two rounds because the value batch has to be restricted to the
  // names the target declares: ask for the names, take them, then ask for the values and take them.
  // service_is_ready() guards every request, so a target that is not in the graph receives nothing
  // and the defaults stand, which is the same answer the pre-fix blocking read returned in that case.
  requestParameters();
  if (logicNamesPending.valid()) {
    rclcpp::spin_until_future_complete(n, logicNamesPending);
    harvestNames(logicNamesPending, logicDeclared);
  }
  if (commsNamesPending.valid()) {
    rclcpp::spin_until_future_complete(n, commsNamesPending);
    harvestNames(commsNamesPending, commsDeclared);
  }
  requestParameters();
  bool commsFetched = false;
  if (logicPending.valid()) {
    rclcpp::spin_until_future_complete(n, logicPending);
    harvest(logicPending, logicValues);
  }
  if (commsPending.valid()) {
    rclcpp::spin_until_future_complete(n, commsPending);
    commsFetched = harvest(commsPending, commsValues);
  }
  refreshLogicConfig(commsFetched);

  auto pose_sub = n->create_subscription<xbot_msgs::msg::AbsolutePose>("xbot_positioning/xb_pose", 10, pose_received);
  auto odom_3d_sub = n->create_subscription<nav_msgs::msg::Odometry>("xbot_positioning/odom_3d_out", 10, odom_received);
  auto state_sub = n->create_subscription<mower_msgs::msg::HighLevelStatus>("mower_logic/current_state", 10,
                                                                           high_level_status);
  auto status_sub = n->create_subscription<mower_msgs::msg::Status>("mower/status", 10, status);
  auto rssi_sub = n->create_subscription<std_msgs::msg::Float32>("xbot_radio/rssi", 10, rssi_received);

  state_pub = n->create_publisher<xbot_msgs::msg::RobotState>("xbot_monitoring/robot_state", 10);

  // replaces the dynamic_reconfigure push
  auto config_timer = n->create_wall_timer(std::chrono::seconds(1), pollParameters);

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(n->get_node_base_interface());
  executor->spin();

  // Release order on every exit path: executor, then timers, then subscriptions, then publishers,
  // then parameter clients, then the node.
  executor.reset();
  config_timer.reset();
  pose_sub.reset();
  odom_3d_sub.reset();
  state_sub.reset();
  status_sub.reset();
  rssi_sub.reset();
  state_pub.reset();
  for (auto& sc_pair : sensor_configs) {
    sc_pair.second.si_pub.reset();
    sc_pair.second.data_pub.reset();
  }
  logicParams.reset();
  commsParams.reset();
  n.reset();

  return 0;
}
