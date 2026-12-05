#include "ManualBehavior.h"

extern void registerActions(std::string prefix, const std::vector<xbot_msgs::msg::ActionInfo> &actions);

extern void stop();

extern bool setGPS(bool enabled, std::string reason);

ManualBehavior ManualBehavior::INSTANCE;

std::string ManualBehavior::state_name() {
  return "MANUAL";
}

Behavior *ManualBehavior::execute() {
  setGPS(true, "manual mode");
  sub_state = 0;

  rclcpp::Rate inputDelay(1.0 / (0.1));  // 0.1 s period, as the ROS 1 line asked for
  while (nodeContext->is_valid() && !aborted) {
    if(next_desired_mode != nullptr) {
      return next_desired_mode;
    }
    inputDelay.sleep();
  }

  return &IdleBehavior::INSTANCE;
}

void ManualBehavior::enter() {
  mower_enabled_flag = mower_enabled_flag_before_pause = paused = aborted = false;
  next_desired_mode = nullptr;

  update_actions();

  RCLCPP_INFO_STREAM(lg(), "[ManualBehavior] Starting manual mode");
  RCLCPP_INFO_STREAM(lg(), "[ManualBehavior] Subscribing to /joy for user input");
  joy_sub = n->create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 100, std::bind(&ManualBehavior::joy_received, this, std::placeholders::_1));
}

void ManualBehavior::exit() {
  for (auto &a : actions) {
    a.enabled = false;
  }
  registerActions("mower_logic:manual_mode", actions);

  joy_sub.reset();
}

void ManualBehavior::reset() {
}

bool ManualBehavior::needs_gps() {
  return false;
}

void ManualBehavior::joy_received(const sensor_msgs::msg::Joy::SharedPtr joy_msg) {
  last_joy = *joy_msg;
}


void ManualBehavior::command_home() {
  abort();
}

bool ManualBehavior::redirect_joystick() {
  return true;
}

uint8_t ManualBehavior::get_state() {
  return mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_MANUAL;
}

std::string ManualBehavior::sub_state_name() {
  return "";
}

void ManualBehavior::handle_action(const std::string& action, const std::string& parameters) {
  RCLCPP_INFO_STREAM(lg(), "[ManualBehavior] Got action " << action);
  if (action == "mower_logic:manual_mode/start_manual_mowing") {
    setMowerEnabled(true);
  } else if (action == "mower_logic:manual_mode/stop_manual_mowing") {
    setMowerEnabled(false);
  } else if(action == "mower_logic:manual_mode/start_area_recording") {
    setMowerEnabled(false);
    next_desired_mode = &AreaRecordingBehavior::INSTANCE;
  } else if(action == "mower_logic:manual_mode/start_docking") {
    setMowerEnabled(false);
    next_desired_mode = &DockingBehavior::INSTANCE;
  } else if(action == "mower_logic:manual_mode/abort_manual") {
    this->abort();
  }
  update_actions();
}

ManualBehavior::ManualBehavior() {
  actions.clear();
  actions.push_back(createAction("start_manual_mowing", "Start manual mowing", 0x0320));
  actions.push_back(createAction("stop_manual_mowing", "Stop manual mowing", 0x0321));
  actions.push_back(createAction("start_area_recording", "Start area recoding", 0x0322));
  actions.push_back(createAction("start_docking", "Start docking", 0x0323));
  actions.push_back(createAction("abort_manual", "Stop manual mowing", 0x0324));
}

void ManualBehavior::update_actions() {
  disableAllActions();
  getAction("start_manual_mowing").enabled = !mower_enabled_flag;
  getAction("stop_manual_mowing").enabled = mower_enabled_flag;
  getAction("start_area_recording").enabled = true;
  getAction("start_docking").enabled = true;
  getAction("abort_manual").enabled = true;
  registerActions("mower_logic:manual_mode", actions);
}


