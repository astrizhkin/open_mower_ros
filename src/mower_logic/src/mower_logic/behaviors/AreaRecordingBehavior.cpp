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
#include "mower_logic/service_call.h"
#include "AreaRecordingBehavior.h"

// The reference logged a Pose directly; ROS 1 shipped operator<< for the geometry_msgs
// types and rclcpp does not. Same fields, same order.
static std::ostream& operator<<(std::ostream& os, const geometry_msgs::msg::Pose& p) {
  return os << "(" << p.position.x << ", " << p.position.y << ", " << p.position.z
          << " q " << p.orientation.x << ", " << p.orientation.y << ", "
          << p.orientation.z << ", " << p.orientation.w << ")";
}

extern rclcpp::CallbackGroup::SharedPtr serviceClientGroup;  // task-299, see mower_logic.cpp
extern rclcpp::Client<mower_map::srv::GetDockingPointSrv>::SharedPtr dockingPointClient;
extern rclcpp::Client<mower_msgs::srv::EmergencyModeSrv>::SharedPtr emergencyClient;
extern mower_logic::DriveToPoseClient* mbfClient;
extern mower_logic::FollowPathClient* mbfClientExePath;
extern void registerActions(std::string prefix, const std::vector<xbot_msgs::msg::ActionInfo> &actions);

extern void stop();

extern bool setGPS(bool enabled, std::string reason);

AreaRecordingBehavior AreaRecordingBehavior::INSTANCE;

std::string AreaRecordingBehavior::state_name() {
  return "AREA_RECORDING";
}

Behavior *AreaRecordingBehavior::execute() {
  setGPS(true, "area recording");
  bool error = false;
  rclcpp::Rate inputDelay(1.0 / (0.1));  // 0.1 s period, as the ROS 1 line asked for
  while (nodeContext->is_valid() && !aborted) {
    mower_map::msg::MapArea result;
    xbot_msgs::msg::MapOverlay result_overlay;

    // clear overlay
    map_overlay_pub->publish(result_overlay);

    bool has_outline = false;

    sub_state = 0;
    while (nodeContext->is_valid() && !finished_all && !error && !aborted) {
      if (set_docking_position) {
        geometry_msgs::msg::Pose pos;
        if (getDockingPosition(pos)) {
          RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] new docking pos = " << pos);

          mower_logic::ServiceCall<mower_map::srv::SetDockingPointSrv> set_docking_point_srv;
          set_docking_point_srv.request.docking_pose = pos;
          auto result = mower_logic::callService(*set_docking_point_client, nodeContext, set_docking_point_srv);

          has_first_docking_pos = false;
          update_actions();
        }

        set_docking_position = false;
      }

      if (poly_recording_enabled) {
        update_actions();
        geometry_msgs::msg::Polygon poly;
        // record poly
        bool success = recordNewPolygon(poly, result_overlay);
        sub_state = 0;
        if (success) {
          std_msgs::msg::ColorRGBA color;
          // first polygon is outline
          has_outline = true;
          result.area = poly;

          color.r = 0.0f;
          color.g = 1.0f;
          color.b = 0.0f;
          color.a = 1.0f;
          marker.color = color;
          marker.action = visualization_msgs::msg::Marker::ADD;
          marker.id = markers.markers.size() + 1;
          markers.markers.push_back(marker);
        } else {
          error = true;
          RCLCPP_ERROR_STREAM(lg(), "[AreaRecordingBehavior] Error during poly record");
        }
        marker_array_pub->publish(markers);
        update_actions();
      }

      inputDelay.sleep();
    }

    if (!error && has_outline && finished_all && area_type != mower_map::msg::MapArea::AREA_NONE) {
      RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Area recording completed. Adding area type "
                      << static_cast<int>(area_type));
      mower_logic::ServiceCall<mower_map::srv::AddMowingAreaSrv> srv;
      srv.request.area = result;
      srv.request.area.area_type = area_type;
      if (mower_logic::callService(*add_mowing_area_client, nodeContext, srv)) {
        RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Area added successfully");
      } else {
        RCLCPP_ERROR_STREAM(lg(), "[AreaRecordingBehavior] error adding area");
      }
    }

    // reset recording error for next area
    error = false;
    // reset finished all in case we want to record a second area
    finished_all = false;
    update_actions();
  }

  return &IdleBehavior::INSTANCE;
}

void AreaRecordingBehavior::enter() {
  area_type = mower_map::msg::MapArea::AREA_NONE;

  has_first_docking_pos = false;
  has_odom = false;
  poly_recording_enabled = false;
  finished_all = false;
  set_docking_position = false;
  markers = visualization_msgs::msg::MarkerArray();
  mower_enabled_flag = mower_enabled_flag_before_pause = paused = aborted = false;

  update_actions();

  add_mowing_area_client = n->create_client<mower_map::srv::AddMowingAreaSrv>(
      "mower_map_service/add_mowing_area", rclcpp::ServicesQoS(), serviceClientGroup);
  set_docking_point_client = n->create_client<mower_map::srv::SetDockingPointSrv>(
      "mower_map_service/set_docking_point", rclcpp::ServicesQoS(), serviceClientGroup);

  marker_pub = n->create_publisher<visualization_msgs::msg::Marker>("area_recorder/progress_visualization", 10);
  map_overlay_pub = n->create_publisher<xbot_msgs::msg::MapOverlay>("xbot_monitoring/map_overlay", 10);
  marker_array_pub = n->create_publisher<visualization_msgs::msg::MarkerArray>("area_recorder/progress_visualization_array", 10);

  RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Starting recording area");

  RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Subscribing to /joy for user input");
  joy_sub = n->create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 100, std::bind(&AreaRecordingBehavior::joy_received, this, std::placeholders::_1));

  dock_sub = n->create_subscription<std_msgs::msg::Bool>(
      "/record_dock", 100, std::bind(&AreaRecordingBehavior::record_dock_received, this, std::placeholders::_1));
  polygon_sub = n->create_subscription<std_msgs::msg::Bool>(
      "/record_polygon", 100, std::bind(&AreaRecordingBehavior::record_polygon_received, this, std::placeholders::_1));
  mow_area_sub = n->create_subscription<std_msgs::msg::Bool>(
      "/record_mowing", 100, std::bind(&AreaRecordingBehavior::record_mowing_received, this, std::placeholders::_1));
  nav_area_sub = n->create_subscription<std_msgs::msg::Bool>(
      "/record_navigation", 100, std::bind(&AreaRecordingBehavior::record_navigation_received, this, std::placeholders::_1));

  auto_point_collecting_sub = n->create_subscription<std_msgs::msg::Bool>(
      "/record_auto_point_collecting", 100, std::bind(&AreaRecordingBehavior::record_auto_point_collecting, this, std::placeholders::_1));
  collect_point_sub = n->create_subscription<std_msgs::msg::Bool>(
      "/record_collect_point", 100, std::bind(&AreaRecordingBehavior::record_collect_point, this, std::placeholders::_1));

  pose_sub = n->create_subscription<xbot_msgs::msg::AbsolutePose>(
      "/xbot_positioning/xb_pose", 100, std::bind(&AreaRecordingBehavior::pose_received, this, std::placeholders::_1));
}

void AreaRecordingBehavior::exit() {
  for (auto &a : actions) {
    a.enabled = false;
  }
  registerActions("mower_logic:area_recording", actions);

  map_overlay_pub.reset();
  marker_pub.reset();
  marker_array_pub.reset();
  joy_sub.reset();
  dock_sub.reset();
  polygon_sub.reset();
  mow_area_sub.reset();
  nav_area_sub.reset();
  auto_point_collecting_sub.reset();
  collect_point_sub.reset();
  pose_sub.reset();
  add_mowing_area_client.reset();
  set_docking_point_client.reset();
}

void AreaRecordingBehavior::reset() {
}

bool AreaRecordingBehavior::needs_gps() {
  return false;
}

void AreaRecordingBehavior::pose_received(const xbot_msgs::msg::AbsolutePose::SharedPtr msg) {
  last_pose = *msg;
  has_odom = true;
}

void AreaRecordingBehavior::finish_area(uint8_t areaType, std::string reason) {
  RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Begin save area type " << static_cast<int>(areaType) << " with reason "
                                                                  << reason);
  area_type = areaType;
  // stop current poly recording
  poly_recording_enabled = false;
  // set finished
  finished_all = true;
}

void AreaRecordingBehavior::joy_received(const sensor_msgs::msg::Joy::SharedPtr joy_msg) {
  if (joy_msg->buttons[1] && !last_joy.buttons[1]) {
    // B was pressed. We toggle recording state
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] B PRESSED");
    poly_recording_enabled = !poly_recording_enabled;
  }
  // Y + up was pressed, we finish the recording for a navigation area
  if ((joy_msg->buttons[3] && joy_msg->axes[7] > 0.5) && !(last_joy.buttons[3] && last_joy.axes[7] > 0.5)) {
    finish_area(mower_map::msg::MapArea::AREA_NAVIGATION, "joystick Y + UP PRESSED");
  }
  // Y + left was pressed, we finish the recording for a prohibited area
  if ((joy_msg->buttons[3] && joy_msg->axes[6] < -0.5) && !(last_joy.buttons[3] && last_joy.axes[6] < -0.5)) {
    finish_area(mower_map::msg::MapArea::AREA_PROHIBITED, "joystick Y + LEFT PRESSED");
  }
  // Y + down was pressed, we finish the recording for a navigation area
  if ((joy_msg->buttons[3] && joy_msg->axes[7] < -0.5) && !(last_joy.buttons[3] && last_joy.axes[7] < -0.5)) {
    finish_area(mower_map::msg::MapArea::AREA_MOWING, "joystick Y + DOWN PRESSED");
  }

  // X was pressed, set base position if we are not currently recording
  if (joy_msg->buttons[2] && !last_joy.buttons[2]) {
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] X PRESSED");
    set_docking_position = true;
  }

  // use RB button for manual point collecting
  // enable/disable auto point collecting with LB+RB
  if (joy_msg->buttons[5] && !last_joy.buttons[5]) {
    if (joy_msg->buttons[4] && !last_joy.buttons[4]) {
      RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] LB+RB PRESSED, toggle auto point collecting");
      auto_point_collecting = !auto_point_collecting;
      RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Auto point collecting: " << auto_point_collecting);
    } else {
      RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] RB PRESSED, collect point");
      collect_point = true;
    }
  }

  last_joy = *joy_msg;
}

void AreaRecordingBehavior::record_dock_received(const std_msgs::msg::Bool::SharedPtr state_msg) {
  if (state_msg->data) {
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Record dock position");
    set_docking_position = true;
  }
}

void AreaRecordingBehavior::record_polygon_received(const std_msgs::msg::Bool::SharedPtr state_msg) {
  if (state_msg->data) {
    // We toggle recording state
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Toggle record polygon");
    poly_recording_enabled = !poly_recording_enabled;
  }
}

void AreaRecordingBehavior::record_navigation_received(const std_msgs::msg::Bool::SharedPtr state_msg) {
  if (state_msg->data) {
    finish_area(mower_map::msg::MapArea::AREA_NAVIGATION, "topic command");
  }
}

void AreaRecordingBehavior::record_prohibited_received(const std_msgs::msg::Bool::SharedPtr state_msg) {
  if (state_msg->data) {
    finish_area(mower_map::msg::MapArea::AREA_PROHIBITED, "topic command");
  }
}

void AreaRecordingBehavior::record_mowing_received(const std_msgs::msg::Bool::SharedPtr state_msg) {
  if (state_msg->data) {
    finish_area(mower_map::msg::MapArea::AREA_MOWING, "topic command");
  }
}

bool AreaRecordingBehavior::recordNewPolygon(geometry_msgs::msg::Polygon &polygon, xbot_msgs::msg::MapOverlay &resultOverlay) {
  RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] recordNewPolygon");

  bool success = true;
  marker = visualization_msgs::msg::Marker();
  marker.header.frame_id = "map";
  marker.ns = "area_recorder";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = 0;
  marker.pose.orientation.w = 1.0f;
  marker.scale.x = 0.05;
  marker.scale.y = 0.05;
  marker.scale.z = 0.05;
  marker.frame_locked = true;

  std_msgs::msg::ColorRGBA color;
  color.b = 1.0f;
  color.a = 1.0f;

  marker.color = color;

  rclcpp::Rate updateRate(10);

  has_odom = false;

  // push a new poly to the visualization overlay
  {
    xbot_msgs::msg::MapOverlayPolygon poly_viz;
    poly_viz.closed = false;
    poly_viz.line_width = 0.1;
    poly_viz.color = "blue";
    resultOverlay.polygons.push_back(poly_viz);
  }
  auto &poly_viz = resultOverlay.polygons.back();

  while (true) {
    if (!nodeContext->is_valid() || aborted) {
      RCLCPP_WARN_STREAM(lg(), "[AreaRecordingBehavior] Preempting Area Recorder");
      success = false;
      break;
    }

    updateRate.sleep();

    if (!has_odom) continue;

    auto pose_in_map = last_pose.pose.pose;
    if (polygon.points.empty()) {
      // add the first point
      geometry_msgs::msg::Point32 pt;
      pt.x = pose_in_map.position.x;
      pt.y = pose_in_map.position.y;
      pt.z = 0.0;
      //RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Adding First Point: " << pt);

      polygon.points.push_back(pt);
      {
        geometry_msgs::msg::Point vpt;
        vpt.x = pt.x;
        vpt.y = pt.y;
        marker.points.push_back(vpt);
      }

      // header.seq: std_msgs/Header has no seq field in ROS 2; the reference
      // incremented it and nothing read it.
      marker.header.stamp = nowT();
      marker.header.frame_id = "map";

      marker_pub->publish(marker);

      polygon.points.push_back(pt);
      poly_viz.polygon.points.push_back(pt);
      map_overlay_pub->publish(resultOverlay);
    } else {
      auto last = polygon.points.back();
      tf2::Vector3 last_point(last.x, last.y, 0.0);
      tf2::Vector3 current_point(pose_in_map.position.x, pose_in_map.position.y, 0.0);

      bool is_new_point_far_enough = (current_point - last_point).length() > NEW_POINT_MIN_DISTANCE;
      bool is_point_auto_collected = auto_point_collecting && is_new_point_far_enough;
      bool is_point_manual_collected = !auto_point_collecting && collect_point && is_new_point_far_enough;

      if (is_point_auto_collected || is_point_manual_collected) {
        geometry_msgs::msg::Point32 pt;
        pt.x = pose_in_map.position.x;
        pt.y = pose_in_map.position.y;
        pt.z = 0.0;
        //RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Adding Point: " << pt);
        polygon.points.push_back(pt);
        {
          geometry_msgs::msg::Point vpt;
          vpt.x = pt.x;
          vpt.y = pt.y;
          marker.points.push_back(vpt);
        }

        // header.seq: std_msgs/Header has no seq field in ROS 2; the reference
      // incremented it and nothing read it.
        marker.header.stamp = nowT();
        marker.header.frame_id = "map";

        marker_pub->publish(marker);

        poly_viz.polygon.points.push_back(pt);
        map_overlay_pub->publish(resultOverlay);

        if (is_point_manual_collected) {
          collect_point = false;
        }
      }
    }

    if (!poly_recording_enabled) {
      if (polygon.points.size() > 2) {
        // add first point to close the poly
        polygon.points.push_back(polygon.points.front());
      } else {
        success = false;
      }
      RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Finished Recording polygon");
      break;
    }
  }

  marker.action = visualization_msgs::msg::Marker::DELETE;
  marker_pub->publish(marker);

  // close poly
  poly_viz.closed = true;
  poly_viz.line_width = 0.05;
  if (resultOverlay.polygons.size() == 1) {
    poly_viz.color = "green";
  } else {
    poly_viz.color = "red";
  }
  map_overlay_pub->publish(resultOverlay);

  return success;
}

// ros::topic::waitForMessage created a temporary subscription and blocked for one message.
// Jazzy has rclcpp::wait_for_message, but it drives the subscription through a WaitSet, which
// then fights the executor already spinning this node. Same shape, no fight: a short-lived
// subscription, poll for one message, release it.
static xbot_msgs::msg::AbsolutePose::SharedPtr waitForPoseMessage(std::chrono::milliseconds timeout) {
  auto latest = std::make_shared<xbot_msgs::msg::AbsolutePose::SharedPtr>();
  auto sub = n->create_subscription<xbot_msgs::msg::AbsolutePose>(
      "/xbot_positioning/xb_pose", rclcpp::QoS(1),
      [latest](const xbot_msgs::msg::AbsolutePose::SharedPtr msg) { *latest = msg; });
  rclcpp::Rate r(20.0);
  auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline && nodeContext->is_valid() && !*latest) {
    r.sleep();
  }
  sub.reset();
  return *latest;
}

bool AreaRecordingBehavior::getDockingPosition(geometry_msgs::msg::Pose &pos) {
  if (!has_first_docking_pos) {
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Recording first docking position");

    auto odom_ptr = waitForPoseMessage(std::chrono::milliseconds(1000));
    if (!odom_ptr) {
      // The ROS 1 code dereferenced the pointer without checking it: a timeout was a segfault.
      // Reported as a defect caught, not quietly fixed.
      RCLCPP_ERROR_STREAM(lg(), "[AreaRecordingBehavior] No pose within 1s, cannot record docking position");
      return false;
    }

    first_docking_pos = odom_ptr->pose.pose;
    has_first_docking_pos = true;
    update_actions();
    return false;
  } else {
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Recording second docking position");
    auto odom_ptr = waitForPoseMessage(std::chrono::milliseconds(1000));
    if (!odom_ptr) {
      RCLCPP_ERROR_STREAM(lg(), "[AreaRecordingBehavior] No pose within 1s, cannot record docking position");
      return false;
    }

    pos.position = odom_ptr->pose.pose.position;

    double yaw = atan2(pos.position.y - first_docking_pos.position.y, pos.position.x - first_docking_pos.position.x);
    tf2::Quaternion docking_orientation;
    docking_orientation.setRPY(0.0, 0.0, yaw);
    pos.orientation = tf2::toMsg(docking_orientation);

    update_actions();
    return true;
  }
}

void AreaRecordingBehavior::command_home() {
  abort();
}

bool AreaRecordingBehavior::redirect_joystick() {
  return true;
}

uint8_t AreaRecordingBehavior::get_state() {
  return mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_MANUAL;
}

std::string AreaRecordingBehavior::sub_state_name() {
  // yes, this doesnt have a sub_sate, but we'll switch to behavior trees anyways. adding a substate here will break
  // stuff
  if (has_first_docking_pos) {
    return "RECORD_DOCKING_POSITION";
  }
  switch (sub_state) {
    case 0: return "";
    case 1: return "OUTLINE";
    case 2: return "OBSTACLE";
    default: return "";
  }
}

void AreaRecordingBehavior::handle_action(const std::string& action, const std::string& parameters) {
  RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Got action " << action);
  if (action == "mower_logic:area_recording/start_recording") {
    poly_recording_enabled = true;
  } else if (action == "mower_logic:area_recording/stop_recording") {
    poly_recording_enabled = false;
  } else if (action == "mower_logic:area_recording/finish_navigation_area") {
    finish_area(mower_map::msg::MapArea::AREA_NAVIGATION, "got action");
  } else if (action == "mower_logic:area_recording/finish_prohibited_area") {
    finish_area(mower_map::msg::MapArea::AREA_PROHIBITED, "handle_action");
  } else if (action == "mower_logic:area_recording/finish_mowing_area") {
    finish_area(mower_map::msg::MapArea::AREA_MOWING, "handle_action");
  } else if (action == "mower_logic:area_recording/finish_discard") {
    // stop current poly recording
    finish_area(mower_map::msg::MapArea::AREA_NONE, "handle_action");
  } else if (action == "mower_logic:area_recording/exit_recording_mode") {
    finish_area(mower_map::msg::MapArea::AREA_NONE, "handle_action");
    abort();
  } else if (action == "mower_logic:area_recording/record_dock") {
    set_docking_position = true;
  } else if (action == "mower_logic:area_recording/cancel_dock") {
    has_first_docking_pos = false;
  } else if (action == "mower_logic:area_recording/auto_point_collecting_enable") {
    auto_point_collecting = true;
  } else if (action == "mower_logic:area_recording/auto_point_collecting_disable") {
    auto_point_collecting = false;
  } else if (action == "mower_logic:area_recording/collect_point") {
    collect_point = true;
  }
  update_actions();
}

AreaRecordingBehavior::AreaRecordingBehavior() {
  actions.clear();

  actions.push_back(createAction("start_recording", "Start Recording", 0x0340));
  actions.push_back(createAction("stop_recording", "Stop Recording", 0x0341));
  actions.push_back(createAction("finish_navigation_area", "Save Navigation Area", 0x0342));
  actions.push_back(createAction("finish_mowing_area", "Save Mowing Area", 0x0343));
  actions.push_back(createAction("finish_prohibited_area", "Save Prohibited Area", 0x0344));
  actions.push_back(createAction("exit_recording_mode", "Exit", 0x0345));
  actions.push_back(createAction("finish_discard", "Discard Area", 0x0346));
  actions.push_back(createAction("record_dock", "Record Docking point", 0x0347));
  actions.push_back(createAction("auto_point_collecting_enable", "Enable automatic point collecting", 0x0348));
  actions.push_back(createAction("auto_point_collecting_disable", "Disable automatic point collecting", 0x0349));
  actions.push_back(createAction("collect_point", "Collect point", 0x034A));
  actions.push_back(createAction("cancel_dock", "Cancel Record Docking point", 0x034B));
}

#define start_recording_action 0
#define stop_recording_action 1
#define finish_navigation_area_action 2
#define finish_mowing_area_action 3
#define finish_prohibited_area_action 4
#define exit_recording_mode_action 5
#define finish_discard_action 6
#define record_dock_action 7
#define auto_point_collecting_enable_action 8
#define auto_point_collecting_disable_action 9
#define collect_point_action 10
#define cancel_dock_action 11

void AreaRecordingBehavior::update_actions() {
  for (auto &a : actions) {
    a.enabled = false;
  }
  if (has_first_docking_pos) {
    // we have recorded the first docking pose, only option is to finish by recording second one or cancel
    actions[record_dock_action].enabled = true;
    actions[cancel_dock_action].enabled = true;
  } else if (poly_recording_enabled) {
    // currently recording a polygon, allow stop and save actions
    actions[stop_recording_action].enabled = true;
    actions[finish_navigation_area_action].enabled = true;
    actions[finish_mowing_area_action].enabled = true;
    actions[finish_prohibited_area_action].enabled = true;
    actions[exit_recording_mode_action].enabled = true;
    actions[finish_discard_action].enabled = true;

    // enable/disable auto point collecting
    actions[auto_point_collecting_enable_action].enabled = !auto_point_collecting;
    actions[auto_point_collecting_disable_action].enabled = auto_point_collecting;
    actions[collect_point_action].enabled = !auto_point_collecting;
  } else {
    // neither recording a polygon nor docking point. we can save if we have an outline and always discard
    actions[start_recording_action].enabled = true;
    actions[finish_navigation_area_action].enabled = true;
    actions[finish_mowing_area_action].enabled = true;
    actions[finish_prohibited_area_action].enabled = true;
    actions[exit_recording_mode_action].enabled = true;
    actions[finish_discard_action].enabled = true;
    actions[record_dock_action].enabled = true;
  }

  registerActions("mower_logic:area_recording", actions);
}

void AreaRecordingBehavior::record_auto_point_collecting(const std_msgs::msg::Bool::SharedPtr state_msg) {
  if (state_msg->data) {
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Recording auto point collecting enabled");
    auto_point_collecting = true;
  } else {
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Recording auto point collecting disabled");
    auto_point_collecting = false;
  }
}

void AreaRecordingBehavior::record_collect_point(const std_msgs::msg::Bool::SharedPtr state_msg) {
  if (state_msg->data) {
    RCLCPP_INFO_STREAM(lg(), "[AreaRecordingBehavior] Recording collect single point");
    collect_point = true;
  }
}
