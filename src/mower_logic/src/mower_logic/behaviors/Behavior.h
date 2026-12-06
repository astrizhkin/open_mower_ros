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
#ifndef SRC_BEHAVIOR_H
#define SRC_BEHAVIOR_H

#include <atomic>
#include <memory>

#include "mower_logic/MowerLogicConfig.h"
#include "mower_msgs/msg/high_level_status.hpp"
#include "mower_logic/node_state.h"
#include "xbot_msgs/msg/action_info.hpp"

enum eAutoMode { MANUAL = 0, SEMIAUTO = 1, AUTO = 2 };

enum ePauseReason { PAUSE_FORCE = 0b100, PAUSE_MANUAL = 0b1, PAUSE_AUTO = 0b10 };

struct sSharedState {
  // True, if the semiautomatic task is still in progress
  bool active_semiautomatic_task;
  // True, if the user has manually paused the mowing. We should then wait for the user to continue
  bool semiautomatic_task_paused;
};

/**
 * Behavior definition
 */
class Behavior {
 private:
  rclcpp::Time startTime;

 protected:
  std::atomic<bool> aborted;
  std::atomic<bool> paused;

  std::atomic<bool> mower_enabled_flag;
  std::atomic<bool> mower_enabled_flag_before_pause;

  std::atomic<u_int8_t> requested_pause_flag;
  
  std::atomic<bool> isGPSGood;
  std::atomic<uint8_t> sub_state;

  std::vector<xbot_msgs::msg::ActionInfo> actions;

  double time_in_state() {
    return (nowT() - startTime).seconds();
  }

  xbot_msgs::msg::ActionInfo createAction(const std::string &id, const std::string &name, uint16_t key = 0) {
    xbot_msgs::msg::ActionInfo action;
    action.action_id = id;
    action.enabled = false;
    action.action_name = name;
    action.e3_key = key;
    return action;
  }

  void disableAllActions() {
    for (auto &a : actions) {
      a.enabled = false;
    }    
  }

  xbot_msgs::msg::ActionInfo& getAction(const std::string &id) {
    for (auto &a : actions) {
      if(a.action_id == id){
        return a;
      }
    }
    throw std::runtime_error("Action not found!");
  }

  mower_logic::MowerLogicConfig config;
  std::shared_ptr<sSharedState> shared_state;

  /**
   * Called ONCE on state enter.
   */
  virtual void enter() = 0;

 public:
  virtual std::string state_name() = 0;
  virtual std::string sub_state_name() {
    return "";
  }

  bool hasGoodGPS() {
    return isGPSGood;
  }

  void setGoodGPS(bool isGood) {
    isGPSGood = isGood;
  }

  void requestContinue(ePauseReason reason) {
    if (!paused || !requested_pause_flag) {
      return;
    }
    requested_pause_flag &= ~reason;
  }

  void requestPause(ePauseReason reason) {
    RCLCPP_WARN_STREAM(lg(), "[Behavior] Request pause with reason [" << reason << "]");
    requested_pause_flag |= reason;
  }

  void setPause() {
    paused = true;
    mower_enabled_flag_before_pause = mower_enabled_flag.load();
    mower_enabled_flag = false;
  }

  void setContinue() {
    paused = false;
    requested_pause_flag = 0;
    mower_enabled_flag = mower_enabled_flag_before_pause.load();
  }

  // return true, if the mower motor should currently be running.
  bool mower_enabled() {
    return mower_enabled_flag;
  }

  void setMowerEnabled(bool enabled) {
    mower_enabled_flag = enabled;
  }

  void start(mower_logic::MowerLogicConfig &c, std::shared_ptr<sSharedState> s) {
    RCLCPP_INFO_STREAM(lg(), "");
    RCLCPP_INFO_STREAM(lg(), "--------------------------------------");
    RCLCPP_INFO_STREAM(lg(), "- Entered state: " << state_name());
    RCLCPP_INFO_STREAM(lg(), "--------------------------------------");
    aborted = false;
    this->setContinue();
    this->config = c;
    this->shared_state = std::move(s);
    startTime = nowT();
    isGPSGood = false;
    sub_state = 0;
    enter();
  }

  /**
   * Execute the behavior. This call should block until the behavior is executed fully.
   * @returns the pointer to the next behavior (can return itself).
   */
  virtual Behavior *execute() = 0;

  /**
   * Called ONCE before state exits
   */
  virtual void exit() = 0;

  /**
   * Reset the internal state of the behavior.
   */
  virtual void reset() = 0;

  /**
   * If called, save state internally and return the execute() method asap.
   * Execution should resume on the next execute() call.
   */
  void abort() {
    if (!aborted) {
      RCLCPP_INFO_STREAM(lg(), "- Behaviour.h: abort() called");
    }
    aborted = true;
  }

  // Return true, if this state needs absolute positioning.
  // The state will be aborted if GPS is lost and resumed at some later point in time.
  virtual bool needs_gps() = 0;

  // return true to redirect joystick speeds to the controller
  virtual bool redirect_joystick() = 0;

  virtual void command_home() {};
  virtual void command_start() {};
  virtual void command_s1() {};
  virtual void command_s2() {};

  virtual uint8_t get_sub_state() {
    return sub_state;
  };
  virtual uint8_t get_state() = 0;

  virtual void handle_action(const std::string& action, const std::string& parameters = std::string()) = 0;
};

#endif  // SRC_BEHAVIOR_H
