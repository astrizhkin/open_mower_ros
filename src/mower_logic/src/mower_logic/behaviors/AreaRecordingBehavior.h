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
#ifndef SRC_AREA_RECORDING_BEHAVIOR_H
#define SRC_AREA_RECORDING_BEHAVIOR_H

#include "mower_logic/nav_adapters.h"
#include "mower_map/srv/get_docking_point_srv.hpp"
#include <tf2/LinearMath/Transform.h>

#include "Behavior.h"
#include "DockingBehavior.h"
#include "IdleBehavior.h"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "mower_map/srv/add_mowing_area_srv.hpp"
#include "mower_map/msg/map_area.hpp"
#include "mower_map/srv/set_docking_point_srv.hpp"
#include "mower_msgs/srv/emergency_mode_srv.hpp"
#include "mower_msgs/msg/status.hpp"
#include "mower_logic/node_state.h"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "xbot_msgs/msg/absolute_pose.hpp"
#include "xbot_msgs/msg/map_overlay.hpp"

#define NEW_POINT_MIN_DISTANCE 0.1

class AreaRecordingBehavior : public Behavior {
 public:
  static AreaRecordingBehavior INSTANCE;

  AreaRecordingBehavior();

 private:
  bool has_odom = false;

  sensor_msgs::msg::Joy last_joy;
  xbot_msgs::msg::AbsolutePose last_pose;

  rclcpp::Publisher<xbot_msgs::msg::MapOverlay>::SharedPtr map_overlay_pub;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_pub;

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub;
  rclcpp::Subscription<xbot_msgs::msg::AbsolutePose>::SharedPtr pose_sub;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr dock_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr polygon_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mow_area_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr nav_area_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr auto_point_collecting_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collect_point_sub;

  rclcpp::Client<mower_map::srv::AddMowingAreaSrv>::SharedPtr add_mowing_area_client;
  rclcpp::Client<mower_map::srv::SetDockingPointSrv>::SharedPtr set_docking_point_client;

  bool has_first_docking_pos = false;
  geometry_msgs::msg::Pose first_docking_pos;

  // true, if we should be recording the current data into a polygon
  bool poly_recording_enabled = false;

  // true, if all polys were recorded and the complete area is finished
  bool finished_all = false;
  uint8_t area_type = 0;
  bool set_docking_position = false;

  // auto point collecting enabled to true points are collected automatically
  // if distance is greater than NEW_POINT_MIN_DISTANCE during recording
  // otherwise collect_point has to be set to true manually for each point to be recorded
  bool auto_point_collecting = true;
  bool collect_point = false;

  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker marker;

 private:
  bool recordNewPolygon(geometry_msgs::msg::Polygon &polygon, xbot_msgs::msg::MapOverlay &resultOverlay);
  bool getDockingPosition(geometry_msgs::msg::Pose &pos);
  void pose_received(const xbot_msgs::msg::AbsolutePose::SharedPtr msg);
  void joy_received(const sensor_msgs::msg::Joy::SharedPtr joy_msg);
  void record_dock_received(const std_msgs::msg::Bool::SharedPtr state_msg);
  void record_polygon_received(const std_msgs::msg::Bool::SharedPtr state_msg);
  void record_mowing_received(const std_msgs::msg::Bool::SharedPtr state_msg);
  void record_prohibited_received(const std_msgs::msg::Bool::SharedPtr state_msg);
  void record_navigation_received(const std_msgs::msg::Bool::SharedPtr state_msg);
  void record_auto_point_collecting(const std_msgs::msg::Bool::SharedPtr state_msg);
  void record_collect_point(const std_msgs::msg::Bool::SharedPtr state_msg);

  void finish_area(uint8_t areaType, std::string reason);
  void update_actions();

 public:
  std::string state_name() override;

  std::string sub_state_name() override;

  Behavior *execute() override;

  void enter() override;

  void exit() override;

  void reset() override;

  bool needs_gps() override;

  void command_home() override;

  bool redirect_joystick() override;

  uint8_t get_state() override;

  void handle_action(const std::string& action, const std::string& parameters = std::string()) override;
};

#endif  // SRC_AREA_RECORDING_BEHAVIOR_H
