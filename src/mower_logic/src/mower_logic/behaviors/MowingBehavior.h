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
#ifndef SRC_MOWINGBEHAVIOR_H
#define SRC_MOWINGBEHAVIOR_H

#include "UndockingBehavior.h"
#include "ftc_local_planner/srv/planner_get_progress.hpp"
#include "slic3r_coverage_planner/msg/path.hpp"
#include "slic3r_coverage_planner/srv/plan_path.hpp"
#include "xbot_msgs/msg/action_info.hpp"

class MowingBehavior : public Behavior {

private:

  bool skip_area;
  bool skip_path;
  bool create_mowing_plan(const std::string &area_name);
  double evaluate_path(std::vector<slic3r_coverage_planner::msg::Path> &paths);

  bool execute_mowing_plan();
  void checkpoint();
  bool restore_checkpoint();
  void reset_checkpoint();
  void reset_paths();


  // Progress
  std::vector<slic3r_coverage_planner::msg::Path> currentMowingPaths;

  //Mowing areas for work on
  std::vector<std::string> mowingAreas;

  rclcpp::Time last_checkpoint;
  int currentMowingPath;
  int currentMowingArea;
  int currentMowingPoseIndex;
  std::string currentMowingPlanDigest;
  double currentMowingAngleIncrementSum;

 public:
  MowingBehavior();

  static MowingBehavior INSTANCE;
  static const std::string ALL_AREAS;

  std::string state_name() override;

  std::string sub_state_name() override;

  Behavior *execute() override;

  //set comma separated list of mowing area name for next cycle. Must reset to all areas after last mowing area
  void setMowingAreas(const std::string &mowAreas);

  void enter() override;

  void exit() override;

  void reset() override;

    bool needs_gps() override;

  void command_home() override;

  void command_start() override;

  void command_s1() override;

  void command_s2() override;

  bool redirect_joystick() override;

  uint8_t get_sub_state() override;

  uint8_t get_state() override;

  int16_t get_current_area();

  int16_t get_current_path();

  int16_t get_current_pose_index();

  void handle_action(const std::string& action, const std::string& parameters = std::string()) override;

  void update_actions(bool enable);
};

#endif  // SRC_MOWINGBEHAVIOR_H
