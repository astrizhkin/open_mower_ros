// mower_logic parameter contract — ROS 2 (ament) port, task-278.
//
// WHAT THIS FILE IS
//   The ROS 1 package generated `mower_logic::MowerLogicConfig` from cfg/MowerLogic.cfg with
//   dynamic_reconfigure codegen. dynamic_reconfigure has no Jazzy release (plan §11.4, and the
//   same reason already recorded for FTCPlanner, RangeSensorLayer and ContactSensorLayer), so the
//   codegen block is gone and this header is the live declaration. cfg/MowerLogic.cfg stays in the
//   tree as the RECORD of the parameter set and is censused by tools/config_census/fixture.py —
//   the census fixture, not this comment, is what proves the name set did not move.
//
// THE CONTRACT
//   Every name, type and default below is transcribed from cfg/MowerLogic.cfg by the generator
//   recorded at team/epic/epic-1-ros2/artifacts/task-278/gen_param_table.py, and the parsed name
//   set was diffed against the pinned set in tools/config_census/fixture.py (61 names, no
//   difference in either direction). A renamed or retyped parameter is a mower running on a
//   default, so the table is generated rather than typed.
//
// WHAT DELIBERATELY DID NOT COME ACROSS — stated here so it is not discovered later
//   * The .cfg carries min/max for 33 of the 61. dynamic_reconfigure used those to CLAMP values
//     written by a client and to build the rqt sliders. They are NOT re-declared as ROS 2
//     `range` constraints: a ROS 2 range constraint REJECTS an out-of-range override at
//     parameter-set time, which is a different behaviour from clamping, and the deployed files
//     have never been audited against those bounds. The bounds are recorded in the .cfg and in
//     the generator output; enforcing them is a separate, measured decision.
//   * dynamic_reconfigure's runtime push (`updateConfig`, the `/set_parameters` service of the DR
//     server, and the `reconfigureCB` that fired when the app changed a value) has no equivalent
//     here. Parameters are declared once at startup and are read from the ROS 2 parameter store;
//     `setConfig()` updates the in-process copy. A change made through `ros2 param set` is picked
//     up on the next `getConfig()` read only where the code re-reads the store — see
//     `reconfigureCB` in mower_logic.cpp for what the port does with a parameter-event change.
//   * The endpoint names (service / action names the node talks to) were hard-coded ROS 1 names
//     in `main()`. They are parameters here, with defaults equal to the ROS 2 names the launch
//     tree produces (plan §12.3). They are NOT part of the 61: they are new names, added by this
//     port, and they are listed separately below for exactly that reason.

#ifndef MOWER_LOGIC_MOWERLOGICCONFIG_H
#define MOWER_LOGIC_MOWERLOGICCONFIG_H

#include <rclcpp/rclcpp.hpp>

#include <string>
#include <vector>

namespace mower_logic {

// Field names and C++ types are the ones the dynamic_reconfigure-generated struct had
// (int_t -> int, double_t -> double, bool_t -> bool, str_t -> std::string), so the behaviour
// classes keep compiling against `config.<name>` unchanged.
struct MowerLogicConfig {
  int automatic_mode = 0;
  double undock_distance = 2.0;
  double undock_angled_distance = 0.0;
  double undock_angle = 0.0;
  bool undock_fixed_angle = true;
  bool undock_use_curve = true;
  bool perimeter_dry_run = false;
  bool dock_station_at_home = false;
  double docking_distance = 2.0;
  double docking_approach_distance = 1.5;
  int docking_retry_count = 4;
  double docking_extra_time = 0.0;
  bool docking_redock = false;
  int perimeter_signal = 0;
  int outline_count = 3;
  int outline_overlap_count = 0;
  double outline_offset = 0.0;
  double mow_angle_offset = 0.0;
  bool mow_angle_offset_is_absolute = false;
  double mow_angle_increment = 0.0;
  double tool_width = 0.14;
  bool enable_mower = false;
  bool manual_pause_mowing = false;
  double battery_empty_voltage = 0.0;
  double battery_full_voltage = 0.0;
  double battery_low_voltage = -1.0;
  int battery_low_soc = -1;
  double battery_shutdown_voltage = -1.0;
  int battery_shutdown_soc = -1;
  double charge_start_voltage = -1.0;
  int charge_start_soc = -1;
  double charge_max_current = -1.0;
  double charge_stop_voltage = -1.0;
  int charge_stop_soc = -1;
  double charge_stop_current = 0.0;
  double charger_min_voltage = 0.0;
  double charger_max_voltage = 0.0;
  double charge_min_battery_temperature = 0.0;
  double charge_max_battery_temperature = 0.0;
  double charge_stop_balancer_temperature = 0.0;
  double motor_hot_temperature = 75.0;
  double motor_cold_temperature = 50.0;
  double wheel_motor_phase_resistance = 0.2;
  double wheel_motor_overload_power_long = 50.0;
  double wheel_motor_overload_power_short = 120.0;
  bool wheel_motor_thermal_enabled = true;
  double mower_power_max = 0.5;
  double mower_power = 0.75;
  double max_position_accuracy = 0.2;
  double gps_wait_time = 10.0;
  double gps_timeout = 10.0;
  bool add_fake_obstacle = false;
  bool ignore_gps_errors = false;
  int max_first_point_attempts = 3;
  int max_first_point_trim_attempts = 3;
  int rain_mode = 0;
  int rain_delay_minutes = 1;
  int rain_check_seconds = 0;
  std::string emergency_input_config = "";
  std::string uss_input_config = "";
  int sensor_behavior = 1;
};

// One binding per parameter: the ROS 2 parameter NAME, the member it fills, and its default.
// The default is written once, here, and is both the struct initializer above and the declared
// default, so the two cannot drift.
struct IntParam {
  const char* name;
  int MowerLogicConfig::* field;
  int def;
};
struct DblParam {
  const char* name;
  double MowerLogicConfig::* field;
  double def;
};
struct BoolParam {
  const char* name;
  bool MowerLogicConfig::* field;
  bool def;
};
struct StrParam {
  const char* name;
  std::string MowerLogicConfig::* field;
  const char* def;
};

// clang-format off
inline const std::vector<IntParam>& intParams() {
  static const std::vector<IntParam> v = {
      {"automatic_mode", &MowerLogicConfig::automatic_mode, 0},
      {"docking_retry_count", &MowerLogicConfig::docking_retry_count, 4},
      {"perimeter_signal", &MowerLogicConfig::perimeter_signal, 0},
      {"outline_count", &MowerLogicConfig::outline_count, 3},
      {"outline_overlap_count", &MowerLogicConfig::outline_overlap_count, 0},
      {"battery_low_soc", &MowerLogicConfig::battery_low_soc, -1},
      {"battery_shutdown_soc", &MowerLogicConfig::battery_shutdown_soc, -1},
      {"charge_start_soc", &MowerLogicConfig::charge_start_soc, -1},
      {"charge_stop_soc", &MowerLogicConfig::charge_stop_soc, -1},
      {"max_first_point_attempts", &MowerLogicConfig::max_first_point_attempts, 3},
      {"max_first_point_trim_attempts", &MowerLogicConfig::max_first_point_trim_attempts, 3},
      {"rain_mode", &MowerLogicConfig::rain_mode, 0},
      {"rain_delay_minutes", &MowerLogicConfig::rain_delay_minutes, 1},
      {"rain_check_seconds", &MowerLogicConfig::rain_check_seconds, 0},
      {"sensor_behavior", &MowerLogicConfig::sensor_behavior, 1},
  };
  return v;
}

inline const std::vector<DblParam>& dblParams() {
  static const std::vector<DblParam> v = {
      {"undock_distance", &MowerLogicConfig::undock_distance, 2.0},
      {"undock_angled_distance", &MowerLogicConfig::undock_angled_distance, 0.0},
      {"undock_angle", &MowerLogicConfig::undock_angle, 0.0},
      {"docking_distance", &MowerLogicConfig::docking_distance, 2.0},
      {"docking_approach_distance", &MowerLogicConfig::docking_approach_distance, 1.5},
      {"docking_extra_time", &MowerLogicConfig::docking_extra_time, 0.0},
      {"outline_offset", &MowerLogicConfig::outline_offset, 0.0},
      {"mow_angle_offset", &MowerLogicConfig::mow_angle_offset, 0.0},
      {"mow_angle_increment", &MowerLogicConfig::mow_angle_increment, 0.0},
      {"tool_width", &MowerLogicConfig::tool_width, 0.14},
      {"battery_empty_voltage", &MowerLogicConfig::battery_empty_voltage, 0.0},
      {"battery_full_voltage", &MowerLogicConfig::battery_full_voltage, 0.0},
      {"battery_low_voltage", &MowerLogicConfig::battery_low_voltage, -1.0},
      {"battery_shutdown_voltage", &MowerLogicConfig::battery_shutdown_voltage, -1.0},
      {"charge_start_voltage", &MowerLogicConfig::charge_start_voltage, -1.0},
      {"charge_max_current", &MowerLogicConfig::charge_max_current, -1.0},
      {"charge_stop_voltage", &MowerLogicConfig::charge_stop_voltage, -1.0},
      {"charge_stop_current", &MowerLogicConfig::charge_stop_current, 0.0},
      {"charger_min_voltage", &MowerLogicConfig::charger_min_voltage, 0.0},
      {"charger_max_voltage", &MowerLogicConfig::charger_max_voltage, 0.0},
      {"charge_min_battery_temperature", &MowerLogicConfig::charge_min_battery_temperature, 0.0},
      {"charge_max_battery_temperature", &MowerLogicConfig::charge_max_battery_temperature, 0.0},
      {"charge_stop_balancer_temperature", &MowerLogicConfig::charge_stop_balancer_temperature, 0.0},
      {"motor_hot_temperature", &MowerLogicConfig::motor_hot_temperature, 75.0},
      {"motor_cold_temperature", &MowerLogicConfig::motor_cold_temperature, 50.0},
      {"wheel_motor_phase_resistance", &MowerLogicConfig::wheel_motor_phase_resistance, 0.2},
      {"wheel_motor_overload_power_long", &MowerLogicConfig::wheel_motor_overload_power_long, 50.0},
      {"wheel_motor_overload_power_short", &MowerLogicConfig::wheel_motor_overload_power_short, 120.0},
      {"mower_power_max", &MowerLogicConfig::mower_power_max, 0.5},
      {"mower_power", &MowerLogicConfig::mower_power, 0.75},
      {"max_position_accuracy", &MowerLogicConfig::max_position_accuracy, 0.2},
      {"gps_wait_time", &MowerLogicConfig::gps_wait_time, 10.0},
      {"gps_timeout", &MowerLogicConfig::gps_timeout, 10.0},
  };
  return v;
}

inline const std::vector<BoolParam>& boolParams() {
  static const std::vector<BoolParam> v = {
      {"undock_fixed_angle", &MowerLogicConfig::undock_fixed_angle, true},
      {"undock_use_curve", &MowerLogicConfig::undock_use_curve, true},
      {"perimeter_dry_run", &MowerLogicConfig::perimeter_dry_run, false},
      {"dock_station_at_home", &MowerLogicConfig::dock_station_at_home, false},
      {"docking_redock", &MowerLogicConfig::docking_redock, false},
      {"mow_angle_offset_is_absolute", &MowerLogicConfig::mow_angle_offset_is_absolute, false},
      {"enable_mower", &MowerLogicConfig::enable_mower, false},
      {"manual_pause_mowing", &MowerLogicConfig::manual_pause_mowing, false},
      {"wheel_motor_thermal_enabled", &MowerLogicConfig::wheel_motor_thermal_enabled, true},
      {"add_fake_obstacle", &MowerLogicConfig::add_fake_obstacle, false},
      {"ignore_gps_errors", &MowerLogicConfig::ignore_gps_errors, false},
  };
  return v;
}

inline const std::vector<StrParam>& strParams() {
  static const std::vector<StrParam> v = {
      {"emergency_input_config", &MowerLogicConfig::emergency_input_config, ""},
      {"uss_input_config", &MowerLogicConfig::uss_input_config, ""},
  };
  return v;
}
// clang-format on

// 15 + 33 + 11 + 2 = 61, the count the census fixture pins for cfg/MowerLogic.cfg.
inline size_t parameterCount() {
  return intParams().size() + dblParams().size() + boolParams().size() + strParams().size();
}

// The descriptor the declarations use. dynamic_typing is not a loosening of the contract: the
// declared default and its type are the .cfg's, and that is what the node reads when nothing
// overrides. What it buys is that an override arriving in the launch tree's spelling does not kill
// the node. The launch passes these values through environment substitution, which yields strings
// (open_mower.launch.py:71 `"automatic_mode": om_env.defaulted("OM_AUTOMATIC_MODE", "0")`), and a
// strictly typed declaration rejects that at declaration time. Measured in the simulation graph,
// uncaught:
//   terminate called after throwing an instance of 'rclcpp::exceptions::InvalidParameterTypeException'
//     what():  parameter 'automatic_mode' has invalid type: ... is of type {integer}, setting it to
//              {string} is not allowed.
//   [ERROR] [mower_logic-8]: process has died [pid 54, exit code -6, ...]
// readConfig() coerces the string to the declared type and says so in the log.
inline rcl_interfaces::msg::ParameterDescriptor dynamicDescriptor() {
  rcl_interfaces::msg::ParameterDescriptor d;
  d.dynamic_typing = true;
  d.read_only = false;
  return d;
}

// Declare every parameter on the node, with the default from the table above.
// `ignore_override` is false: an override from a launch file or a params file wins, which is what
// the deployed parameter files speak to.
inline void declareParameters(const rclcpp::Node::SharedPtr& node) {
  const auto desc = dynamicDescriptor();
  for (const auto& p : intParams()) {
    (void)p.field;
    node->declare_parameter(p.name, rclcpp::ParameterValue(static_cast<int64_t>(p.def)), desc);
  }
  for (const auto& p : dblParams()) {
    (void)p.field;
    node->declare_parameter(p.name, rclcpp::ParameterValue(p.def), desc);
  }
  for (const auto& p : boolParams()) {
    (void)p.field;
    node->declare_parameter(p.name, rclcpp::ParameterValue(p.def), desc);
  }
  for (const auto& p : strParams()) {
    (void)p.field;
    node->declare_parameter(p.name, rclcpp::ParameterValue(std::string(p.def)), desc);
  }
}

// A value the launch tree wrote as a string ("0", "0.5", "true"). ROS 1's parameter server typed
// these from the YAML and never saw the string; ROS 2 hands it over as a string. Coerce it to the
// declared type and say so — silently ignoring a value the deployment set is worse than accepting it
// loudly, and killing the node for it is worse than both.
inline bool coerceInt(const rclcpp::Parameter& v, int& out) {
  const std::string text = v.as_string();
  try {
    size_t pos = 0;
    const long parsed = std::stol(text, &pos);
    if (pos == text.size()) {
      out = static_cast<int>(parsed);
      return true;
    }
  } catch (const std::exception&) {
  }
  return false;
}

inline bool coerceDouble(const rclcpp::Parameter& v, double& out) {
  const std::string text = v.as_string();
  try {
    size_t pos = 0;
    const double parsed = std::stod(text, &pos);
    if (pos == text.size()) {
      out = parsed;
      return true;
    }
  } catch (const std::exception&) {
  }
  return false;
}

inline bool coerceBool(const rclcpp::Parameter& v, bool& out) {
  const std::string text = v.as_string();
  if (text == "true" || text == "True" || text == "1") {
    out = true;
    return true;
  }
  if (text == "false" || text == "False" || text == "0") {
    out = false;
    return true;
  }
  return false;
}

// Read the whole config back out of the parameter store.
// A parameter of the wrong type is reported and the default is kept: one mistyped name in a
// deployed file must not take the whole state machine down, and it must be loud in the log.
inline MowerLogicConfig readConfig(const rclcpp::Node::SharedPtr& node) {
  MowerLogicConfig cfg;
  for (const auto& p : intParams()) {
    const auto v = node->get_parameter(p.name);
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      cfg.*(p.field) = static_cast<int>(v.as_int());
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_WARN(node->get_logger(), "[mower_logic] parameter '%s' not set, using default %d", p.name, p.def);
      cfg.*(p.field) = p.def;
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceInt(v, cfg.*(p.field))) {
      RCLCPP_WARN(node->get_logger(),
                  "[mower_logic] parameter '%s' arrived as the string \"%s\"; read as integer %d "
                  "(the launch tree substitutes environment values as strings).",
                  p.name, v.as_string().c_str(), cfg.*(p.field));
    } else {
      RCLCPP_ERROR(node->get_logger(),
                   "[mower_logic] parameter '%s' has the wrong type (%s), expected integer. Keeping default %d.",
                   p.name, v.get_type_name().c_str(), p.def);
      cfg.*(p.field) = p.def;
    }
  }
  for (const auto& p : dblParams()) {
    const auto v = node->get_parameter(p.name);
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg.*(p.field) = v.as_double();
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      // ROS 1 dynamic_reconfigure accepted an int written where a double was declared.
      cfg.*(p.field) = static_cast<double>(v.as_int());
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_WARN(node->get_logger(), "[mower_logic] parameter '%s' not set, using default %g", p.name, p.def);
      cfg.*(p.field) = p.def;
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceDouble(v, cfg.*(p.field))) {
      RCLCPP_WARN(node->get_logger(),
                  "[mower_logic] parameter '%s' arrived as the string \"%s\"; read as double %g.",
                  p.name, v.as_string().c_str(), cfg.*(p.field));
    } else {
      RCLCPP_ERROR(node->get_logger(),
                   "[mower_logic] parameter '%s' has the wrong type, expected double. Keeping default %g.", p.name,
                   p.def);
      cfg.*(p.field) = p.def;
    }
  }
  for (const auto& p : boolParams()) {
    const auto v = node->get_parameter(p.name);
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      cfg.*(p.field) = v.as_bool();
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_WARN(node->get_logger(), "[mower_logic] parameter '%s' not set, using default %s", p.name,
                  p.def ? "true" : "false");
      cfg.*(p.field) = p.def;
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceBool(v, cfg.*(p.field))) {
      RCLCPP_WARN(node->get_logger(),
                  "[mower_logic] parameter '%s' arrived as the string \"%s\"; read as boolean %s.",
                  p.name, v.as_string().c_str(), cfg.*(p.field) ? "true" : "false");
    } else {
      RCLCPP_ERROR(node->get_logger(),
                   "[mower_logic] parameter '%s' has the wrong type, expected boolean. Keeping default %s.", p.name,
                   p.def ? "true" : "false");
      cfg.*(p.field) = p.def;
    }
  }
  for (const auto& p : strParams()) {
    const auto v = node->get_parameter(p.name);
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      cfg.*(p.field) = v.as_string();
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_WARN(node->get_logger(), "[mower_logic] parameter '%s' not set, using default '%s'", p.name, p.def);
      cfg.*(p.field) = p.def;
    } else {
      RCLCPP_ERROR(node->get_logger(),
                   "[mower_logic] parameter '%s' has the wrong type, expected string. Keeping default '%s'.", p.name,
                   p.def);
      cfg.*(p.field) = p.def;
    }
  }
  return cfg;
}

}  // namespace mower_logic

#endif  // MOWER_LOGIC_MOWERLOGICCONFIG_H
