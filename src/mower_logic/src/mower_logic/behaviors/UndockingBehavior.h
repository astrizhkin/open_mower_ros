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
#ifndef SRC_UNDOCKINGBEHAVIOR_H
#define SRC_UNDOCKINGBEHAVIOR_H

#include "mower_logic/nav_adapters.h"
#include <tf2/LinearMath/Transform.h>

#include "Behavior.h"
#include "DockingBehavior.h"
#include "IdleBehavior.h"
#include "MowingBehavior.h"
#include "mower_logic/node_state.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "xbot_msgs/msg/absolute_pose.hpp"

class UndockingBehavior : public Behavior {
 public:
  static UndockingBehavior INSTANCE;
  static UndockingBehavior RETRY_INSTANCE;

  UndockingBehavior(Behavior* nextBehavior);

 private:
  Behavior* nextBehavior;
  geometry_msgs::msg::PoseStamped docking_pose_stamped;
  bool gpsRequired;

  bool waitForGPS();

  void update_actions();

 public:
  std::string state_name() override;

  Behavior* execute() override;

  void enter() override;

  void exit() override;

  void reset() override;

  bool needs_gps() override;

  bool redirect_joystick() override;

  uint8_t get_state() override;

  void handle_action(const std::string& action, const std::string& parameters = std::string()) override;
};

#endif  // SRC_UNDOCKINGBEHAVIOR_H
