// mower_logic parameter contract — ROS 2 (ament) port, task-278.
//
// WHAT THIS FILE IS
//   The ROS 1 package generated `mower_logic::MowerLogicConfig` from cfg/MowerLogic.cfg with
//   dynamic_reconfigure codegen. dynamic_reconfigure has no Jazzy release (plan §11.4, and the
//   same reason already recorded for FTCPlanner, RangeSensorLayer and ContactSensorLayer), so the
//   codegen block is gone and this header is the live declaration. cfg/MowerLogic.cfg stays in the
//   tree as the RECORD of the parameter set and is censused by the census fixture —
//   team/epic/epic-1-ros2/tools/config_census/fixture.py, which left this repository by the owner
//   ruling of 2026-12-21 (board task-150) and sat at tools/config_census/fixture.py in this tree
//   until then — and the census fixture, not this comment, is what proves the name set did not move.
//
// THE CONTRACT
//   Every name, type and default below is transcribed from cfg/MowerLogic.cfg by the generator
//   recorded at team/epic/epic-1-ros2/artifacts/task-278/gen_param_table.py, and the parsed name
//   set was diffed against the pinned set in that fixture (61 names, no difference in either
//   direction; the diff ran against the pin at its then-path inside this tree,
//   tools/config_census/fixture.py — the file's home, not the measurement, is what moved). A
//   renamed or retyped parameter is a mower running on a default, so the table is generated
//   rather than typed.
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

// "This value, for this parameter, is not of this type" — one line, with the value quoted so a
// trailing inline comment is visible in the log instead of inferred from the exit code.
inline std::string rejectedText(const char* name, const rclcpp::Parameter& v, const char* expected) {
  std::string shown;
  switch (v.get_type()) {
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      shown = std::to_string(v.as_int());
      break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      shown = std::to_string(v.as_double());
      break;
    case rclcpp::ParameterType::PARAMETER_BOOL:
      shown = v.as_bool() ? "true" : "false";
      break;
    case rclcpp::ParameterType::PARAMETER_STRING:
      shown = std::string("\"") + v.as_string() + "\"";
      break;
    default:
      shown = std::string("<") + v.get_type_name() + ">";
      break;
  }
  return std::string(name) + " = " + shown + " (received " + v.get_type_name() + ", expected " + expected + ")";
}

// A name the deployment did not set, in the launch tree's own spelling.
// `om_env.optional()` returns the empty string for an unset name, because roslaunch's
// `$(optenv NAME)` with no default substituted the empty string and the launch tree reproduces that
// on purpose — it logs it too: "NOTE $(optenv OM_PERIMETER_SIGNAL) has no default: substituting the
// empty string, as roslaunch does" (src/open_mower/launch/ros2/om_env.py). An empty string is
// therefore NOT SUPPLIED, and the declaration's default is the right answer for it. Treating it as
// "supplied and unparseable" would make the node refuse to start over a name the reference
// defaulted — a new failure mode nobody asked for. A NON-empty string this node cannot parse is the
// other case, and that one stops the node.
inline bool isUnsetSpelling(const rclcpp::Parameter& v) {
  return v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && v.as_string().empty();
}

// The result of reading the parameter store.
//
// `rejected` is the F2 contract, and it is why this is a struct and not a bare config. A parameter
// the deployment SUPPLIED in a form this node cannot parse is not the same event as a parameter
// that was not supplied. The first used to log an ERROR, keep the default, and carry on mowing on a
// threshold nobody set: in the port's own product-graph run that hit seven battery and charge
// voltages at once (`OM_BATTERY_EMPTY_VOLTAGE=40 #2.5*16` — Docker keeps an inline comment as part
// of the value), printed 136 times because the change callback re-read the whole set.
// `battery_empty_voltage` decides when the mower docks to charge. A node that quietly substitutes
// defaults for values an operator wrote is the same family as a node that publishes zero for a
// sensor it does not have.
//
// `rejected` non-empty means the caller must not start. The fields are still filled with their
// defaults so the struct is well-formed for the error path — never so the node can run on them.
struct ConfigRead {
  MowerLogicConfig config;
  std::vector<std::string> rejected;
};

// Read the whole config back out of the parameter store.
// "not supplied" -> default, warned. "supplied and parseable in the launch tree's string spelling"
// -> coerced, warned. "supplied and NOT parseable" -> recorded in `rejected`, and the caller stops.
inline ConfigRead readConfig(const rclcpp::Node::SharedPtr& node) {
  ConfigRead out;
  MowerLogicConfig& cfg = out.config;
  for (const auto& p : intParams()) {
    const auto v = node->get_parameter(p.name);
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      cfg.*(p.field) = static_cast<int>(v.as_int());
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET || isUnsetSpelling(v)) {
      RCLCPP_WARN(node->get_logger(), "[mower_logic] parameter '%s' not set, using default %d", p.name, p.def);
      cfg.*(p.field) = p.def;
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceInt(v, cfg.*(p.field))) {
      RCLCPP_WARN(node->get_logger(),
                  "[mower_logic] parameter '%s' arrived as the string \"%s\"; read as integer %d "
                  "(the launch tree substitutes environment values as strings).",
                  p.name, v.as_string().c_str(), cfg.*(p.field));
    } else {
      out.rejected.push_back(rejectedText(p.name, v, "integer"));
      RCLCPP_ERROR(node->get_logger(),
                   "[mower_logic] parameter %s — this node cannot parse it. NOT defaulting it to %d.", p.name, p.def);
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
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET || isUnsetSpelling(v)) {
      RCLCPP_WARN(node->get_logger(), "[mower_logic] parameter '%s' not set, using default %g", p.name, p.def);
      cfg.*(p.field) = p.def;
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceDouble(v, cfg.*(p.field))) {
      RCLCPP_WARN(node->get_logger(),
                  "[mower_logic] parameter '%s' arrived as the string \"%s\"; read as double %g.",
                  p.name, v.as_string().c_str(), cfg.*(p.field));
    } else {
      out.rejected.push_back(rejectedText(p.name, v, "double"));
      RCLCPP_ERROR(node->get_logger(),
                   "[mower_logic] parameter %s — this node cannot parse it. NOT defaulting it to %g.", p.name, p.def);
      cfg.*(p.field) = p.def;
    }
  }
  for (const auto& p : boolParams()) {
    const auto v = node->get_parameter(p.name);
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      cfg.*(p.field) = v.as_bool();
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET || isUnsetSpelling(v)) {
      RCLCPP_WARN(node->get_logger(), "[mower_logic] parameter '%s' not set, using default %s", p.name,
                  p.def ? "true" : "false");
      cfg.*(p.field) = p.def;
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceBool(v, cfg.*(p.field))) {
      RCLCPP_WARN(node->get_logger(),
                  "[mower_logic] parameter '%s' arrived as the string \"%s\"; read as boolean %s.",
                  p.name, v.as_string().c_str(), cfg.*(p.field) ? "true" : "false");
    } else {
      out.rejected.push_back(rejectedText(p.name, v, "boolean"));
      RCLCPP_ERROR(node->get_logger(),
                   "[mower_logic] parameter %s — this node cannot parse it. NOT defaulting it to %s.", p.name,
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
      out.rejected.push_back(rejectedText(p.name, v, "string"));
      RCLCPP_ERROR(node->get_logger(),
                   "[mower_logic] parameter %s — this node cannot parse it. NOT defaulting it to '%s'.", p.name, p.def);
      cfg.*(p.field) = p.def;
    }
  }
  return out;
}

// Is this one of the 61 parameters of cfg/MowerLogic.cfg? The set-parameters callback uses this to
// ignore the node's own endpoint declarations — see `onParametersSet` in mower_logic.cpp.
inline bool isConfigParameter(const std::string& name) {
  for (const auto& p : intParams()) {
    if (name == p.name) {
      return true;
    }
  }
  for (const auto& p : dblParams()) {
    if (name == p.name) {
      return true;
    }
  }
  for (const auto& p : boolParams()) {
    if (name == p.name) {
      return true;
    }
  }
  for (const auto& p : strParams()) {
    if (name == p.name) {
      return true;
    }
  }
  return false;
}

// Validate a PROPOSED change before the parameter store takes it. The set-parameters callback runs
// before the store is updated, so `readConfig()` cannot see the new values there — the incoming
// parameters are checked directly. A change this node cannot parse is refused, which keeps both the
// store and the running config on the last value that meant something.
// Returns the reasons to refuse; empty means every value parses.
inline std::vector<std::string> validateChange(const std::vector<rclcpp::Parameter>& changes) {
  std::vector<std::string> rejected;
  int dummy_int = 0;
  double dummy_double = 0.0;
  bool dummy_bool = false;
  for (const auto& v : changes) {
    if (!isConfigParameter(v.get_name())) {
      continue;
    }
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET || isUnsetSpelling(v)) {
      continue;  // "not supplied" — the declaration's default answers it
    }
    bool ok = false;
    const char* expected = "integer, double, boolean or string";
    for (const auto& p : intParams()) {
      if (v.get_name() != p.name) {
        continue;
      }
      expected = "integer";
      ok = v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ||
           (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceInt(v, dummy_int));
    }
    for (const auto& p : dblParams()) {
      if (v.get_name() != p.name) {
        continue;
      }
      expected = "double";
      ok = v.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ||
           v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ||
           (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceDouble(v, dummy_double));
    }
    for (const auto& p : boolParams()) {
      if (v.get_name() != p.name) {
        continue;
      }
      expected = "boolean";
      ok = v.get_type() == rclcpp::ParameterType::PARAMETER_BOOL ||
           (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING && coerceBool(v, dummy_bool));
    }
    for (const auto& p : strParams()) {
      if (v.get_name() != p.name) {
        continue;
      }
      expected = "string";
      ok = v.get_type() == rclcpp::ParameterType::PARAMETER_STRING;
    }
    if (!ok) {
      rejected.push_back(rejectedText(v.get_name().c_str(), v, expected));
    }
  }
  return rejected;
}

}  // namespace mower_logic

#endif  // MOWER_LOGIC_MOWERLOGICCONFIG_H
