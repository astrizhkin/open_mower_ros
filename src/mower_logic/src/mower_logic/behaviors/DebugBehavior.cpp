// Created by Clemens Elflein on 2/21/22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// This work is licensed under a Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License.
//
// Feel free to use the design in your private/educational projects, but don't try to sell the design or products based on it without getting my consent first.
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
#include "DebugBehavior.h"

extern rclcpp::Client<mower_map::srv::GetDockingPointSrv>::SharedPtr dockingPointClient;
extern mower_logic::FollowPathClient* mbfClientExePath;
extern xbot_msgs::msg::AbsolutePose getPose();
extern mower_msgs::msg::Status getStatus();

extern void setRobotPose(geometry_msgs::msg::Pose &pose, std::string reason);
extern void stopMoving(std::string reason);
extern bool isGpsGood();
extern bool setGPS(bool enabled, std::string reason);

extern void registerActions(std::string prefix, const std::vector<xbot_msgs::msg::ActionInfo> &actions);

DebugBehavior DebugBehavior::INSTANCE;

std::string DebugBehavior::state_name() {
    return "DEBUG";
}

void DebugBehavior::ellipse(nav_msgs::msg::Path &path, double hRad, double vRad) {
    xbot_msgs::msg::AbsolutePose pose = getPose();

    int point_count = 12;

    for (int i = 0; i < point_count ; i++) {
        double angle = 2 * M_PI * i / point_count;
        while(angle > M_PI) {
            angle -= 2 * M_PI;
        }
        geometry_msgs::msg::PoseStamped docking_pose_stamped_front;
        docking_pose_stamped_front.pose = pose.pose.pose;
        docking_pose_stamped_front.header = pose.header;
        docking_pose_stamped_front.pose.position.x += cos(angle) * hRad;
        docking_pose_stamped_front.pose.position.y += sin(angle) * vRad;
        double tangentAngle = atan2(vRad * cos(angle), -hRad * sin(angle));
        tf2::Quaternion q;
        q.setRPY(0,0,tangentAngle);
        docking_pose_stamped_front.pose.orientation = tf2::toMsg(q);
        path.poses.push_back(docking_pose_stamped_front);
    }

}

void DebugBehavior::circle(nav_msgs::msg::Path &path, double radius) {
    ellipse(path, radius, radius);
}

void DebugBehavior::square(nav_msgs::msg::Path &path, double width) {
    rectangle(path, width, width);
}

void DebugBehavior::rectangle(nav_msgs::msg::Path &path, double width, double height) {
   xbot_msgs::msg::AbsolutePose pose = getPose();

    double wOffset = 0;
    double hOffset = 0;


    int point_count = 12;

    //bottom left corner, move right
    for (int i = 0; i < point_count ; i++) {
        double xPos = (width * i / point_count) + wOffset;
        double yPos = 0 + hOffset;
        double tangentAngle = 0 * 2 * M_PI / 360;
        while(tangentAngle >= M_PI) {
            tangentAngle -= 2 * M_PI;
        }
        geometry_msgs::msg::PoseStamped docking_pose_stamped_front;
        docking_pose_stamped_front.pose = pose.pose.pose;
        docking_pose_stamped_front.header = pose.header;
        docking_pose_stamped_front.pose.position.x += xPos;
        docking_pose_stamped_front.pose.position.y += yPos;
        tf2::Quaternion q;
        q.setRPY(0,0,tangentAngle);
        docking_pose_stamped_front.pose.orientation = tf2::toMsg(q);
        path.poses.push_back(docking_pose_stamped_front);
    }
    //bottom right corner, move up
    for (int i = 0; i < point_count ; i++) {
        double xPos = width + wOffset;
        double yPos = (height * i / point_count) + hOffset;
        double tangentAngle = 90 * 2 * M_PI / 360;
        while(tangentAngle >= M_PI) {
            tangentAngle -= 2 * M_PI;
        }
        geometry_msgs::msg::PoseStamped docking_pose_stamped_front;
        docking_pose_stamped_front.pose = pose.pose.pose;
        docking_pose_stamped_front.header = pose.header;
        docking_pose_stamped_front.pose.position.x += xPos;
        docking_pose_stamped_front.pose.position.y += yPos;
        tf2::Quaternion q;
        q.setRPY(0,0,tangentAngle);
        docking_pose_stamped_front.pose.orientation = tf2::toMsg(q);
        path.poses.push_back(docking_pose_stamped_front);
    }
    //top right corner, meve left
    for (int i = 0; i < point_count ; i++) {
        double xPos = width -(width * i / point_count) + wOffset;
        double yPos = height + hOffset;
        double tangentAngle = 180 * 2 * M_PI / 360;
        while(tangentAngle >= M_PI) {
            tangentAngle -= 2 * M_PI;
        }
        geometry_msgs::msg::PoseStamped docking_pose_stamped_front;
        docking_pose_stamped_front.pose = pose.pose.pose;
        docking_pose_stamped_front.header = pose.header;
        docking_pose_stamped_front.pose.position.x += xPos;
        docking_pose_stamped_front.pose.position.y += yPos;
        tf2::Quaternion q;
        q.setRPY(0,0,tangentAngle);
        docking_pose_stamped_front.pose.orientation = tf2::toMsg(q);
        path.poses.push_back(docking_pose_stamped_front);
    }
    //top left corner, move down
    for (int i = 0; i < point_count ; i++) {
        double xPos = wOffset;
        double yPos = height -(height * i / point_count) + hOffset;
        double tangentAngle = 270 * 2 * M_PI / 360;
        while(tangentAngle >= M_PI) {
            tangentAngle -= 2 * M_PI;
        }
        geometry_msgs::msg::PoseStamped docking_pose_stamped_front;
        docking_pose_stamped_front.pose = pose.pose.pose;
        docking_pose_stamped_front.header = pose.header;
        docking_pose_stamped_front.pose.position.x += xPos;
        docking_pose_stamped_front.pose.position.y += yPos;
        tf2::Quaternion q;
        q.setRPY(0,0,tangentAngle);
        docking_pose_stamped_front.pose.orientation = tf2::toMsg(q);
        path.poses.push_back(docking_pose_stamped_front);
    }
}

void DebugBehavior::eight(nav_msgs::msg::Path &path, double hRad, double vRad) {

}

void DebugBehavior::zigzag(nav_msgs::msg::Path &path, double length, double height) {

}


Behavior *DebugBehavior::execute() {
    nav2_msgs::action::FollowPath::Goal exePathGoal;
    nav_msgs::msg::Path path;

    //circle(path, 0.6);
    //ellipse(path, 0.6, 0.4);
    //circle(path, 0.5);
    //ellipse(path, 0.7, 0.3);
    //circle(path, 0.4);
    //ellipse(path, 0.75, 0.25);
    //circle(path, 0.3);
    //ellipse(path, 0.8, 0.2);
    //ellipse(path, 0.9, 0.15);
    ellipse(path, 1.0, 0.5);
    ellipse(path, 1.5, 0.3);
    //rectangle(path, 3,2);

    // ExePathGoal carried angle_tolerance / dist_tolerance / tolerance_from_action. nav2
    // FollowPath has none of those fields — the goal checker configured on the
    // controller host owns the tolerances — and the FTC plugin never read them on
    // the ROS 1 line (plan §11.1). Dropped, and recorded in PORT-NOTES.md.
    exePathGoal.path = path;
    exePathGoal.controller_id = "FTCPlanner";

    int cycle = 0;
    setMowerEnabled(false);
    while(!aborted && cycle<20) {
        auto result = mbfClientExePath->sendGoalAndWait(exePathGoal);
        bool success = result == mower_logic::NavState::SUCCEEDED;
        if (!success) {
            RCLCPP_ERROR_STREAM(lg(), "[DebugBehavior] Error executing debug path. MBF/FTCPlanner state is " << result.toString());
        }
        cycle++;
    }
    setMowerEnabled(false);

    // stop the bot for now
    stopMoving("debug safety stop");

    RCLCPP_INFO_STREAM(lg(), "[DebugBehavior] Debug finished.");
    //bool hasGps = waitForGPS();

    //if (!hasGps) {
    //    RCLCPP_ERROR_STREAM(lg(), "[DebugBehavior] Could not get GPS.");
    //}
    return &IdleBehavior::INSTANCE;
}

void DebugBehavior::enter() {
    reset();
    mower_enabled_flag_before_pause = mower_enabled_flag = paused = aborted = false;

    // Get the docking pose in map
    mower_map::srv::GetDockingPointSrv get_docking_point_srv;
    mower_logic::callService(*dockingPointClient, nodeContext, get_docking_point_srv, std::chrono::seconds(10));
    docking_pose_stamped.pose = get_docking_point_srv.response.docking_pose;
    docking_pose_stamped.header.frame_id = "map";
    docking_pose_stamped.header.stamp = nowT();

    // set the robot's position to the dock
    RCLCPP_INFO_STREAM(lg(), "[DebugBehavior] Always set pose to the docks pose.");
    setRobotPose(docking_pose_stamped.pose, "debug init");
    update_actions(true);
}

void DebugBehavior::exit() {
    update_actions(false);
}

void DebugBehavior::reset() {
    gpsRequired = false;
}

bool DebugBehavior::needs_gps() {
    return gpsRequired;
}

bool DebugBehavior::waitForGPS() {
    gpsRequired = false;
    setGPS(true,"undocking finished");
    rclcpp::Rate odom_rate(1.0);
    while (nodeContext->is_valid() && !aborted) {
        if (isGpsGood()) {
            RCLCPP_INFO(lg(), "[DebugBehavior] Got good gps, let's go");
            break;
        } else {
            RCLCPP_INFO_STREAM(lg(), "[DebugBehavior] waiting for gps. current accuracy: " << getPose().position_accuracy);
            odom_rate.sleep();
        }
    }
    if (!nodeContext->is_valid() || aborted) {
        return false;
    }

    // wait additional time for odometry filters to converge
    rclcpp::Rate r(rclcpp::Duration(std::chrono::seconds(config.gps_wait_time) + std::chrono::nanoseconds(0)));
    r.sleep();

    gpsRequired = true;

    return true;
}

DebugBehavior::DebugBehavior() {
    this->sub_state = 2;

    actions.clear();
    actions.push_back(createAction("abort", "Stop Debug", 0x03A0));
}

bool DebugBehavior::redirect_joystick() {
    return false;
}


uint8_t DebugBehavior::get_state() {
    return mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_AUTONOMOUS;
}

void DebugBehavior::update_actions(bool enable) {
    for(auto& a : actions) {
        a.enabled = enable;
    }

    // pause / resume switch. other actions are always available
    if(enable) {
        actions[0].enabled = !aborted;
    }

    registerActions("mower_logic:behavior", actions);
}

void DebugBehavior::handle_action(const std::string& action, const std::string& parameters) {
    if (action == "mower_logic:behavior/abort") {
        RCLCPP_INFO_STREAM(lg(), "[DebugBehavior] got abort command");
        this->abort();
    } 
    update_actions(true);
}


