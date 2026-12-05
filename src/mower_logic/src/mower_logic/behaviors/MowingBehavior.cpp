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
#include "MowingBehavior.h"

#include "nav_msgs/msg/path.hpp"

#include "mower_logic/checkpoint_store.h"
#include "mower_logic/plan_digest.h"
#include "mower_map/srv/clear_nav_point_srv.hpp"
#include "mower_map/srv/get_mowing_area_srv.hpp"
#include "mower_map/srv/get_mowing_areas_srv.hpp"
#include "mower_map/srv/set_nav_point_srv.hpp"

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "tf2/LinearMath/Quaternion.h"
//#include "tf2/convert.h"

extern rclcpp::Client<mower_map::srv::GetMowingAreaSrv>::SharedPtr getAreaClient;
extern rclcpp::Client<mower_map::srv::GetMowingAreasSrv>::SharedPtr getAreasClient;
extern rclcpp::Client<slic3r_coverage_planner::srv::PlanPath>::SharedPtr pathClient;
extern rclcpp::Client<ftc_local_planner::srv::PlannerGetProgress>::SharedPtr pathProgressClient;
extern rclcpp::Client<mower_map::srv::SetNavPointSrv>::SharedPtr setNavPointClient;
extern rclcpp::Client<mower_map::srv::ClearNavPointSrv>::SharedPtr clearNavPointClient;

extern mower_logic::DriveToPoseClient* mbfClient;
extern mower_logic::FollowPathClient* mbfClientExePath;
extern mower_logic::MowerLogicConfig getConfig();
extern void setConfig(mower_logic::MowerLogicConfig);

extern void registerActions(std::string prefix, const std::vector<xbot_msgs::msg::ActionInfo> &actions);

MowingBehavior MowingBehavior::INSTANCE;
const std::string MowingBehavior::ALL_AREAS = "*";

std::string MowingBehavior::state_name() {
  if (paused) {
    return "PAUSED";
  }
  return "MOWING";
}

std::string MowingBehavior::sub_state_name() {
  return currentMowingArea < mowingAreas.size() ? mowingAreas[currentMowingArea] : "-";
}

void MowingBehavior::setMowingAreas(const std::string &mowAreas) {
  mowingAreas.clear();
  if(mowAreas != ALL_AREAS) {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Set mowing areas for next cycle: "<<mowAreas);
    std::istringstream mowAreasStream(mowAreas);
    std::string mowArea;

    while (std::getline(mowAreasStream, mowArea, ',')) {
      mowingAreas.push_back(mowArea);
      RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Area " << mowArea);
    }
  } else {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Set ALL mowing areas for next cycle");
  }
}

Behavior *MowingBehavior::execute() {
  shared_state->active_semiautomatic_task = true;

  while (nodeContext->is_valid() && !aborted && currentMowingArea<mowingAreas.size()) {
    std::string &area_name = mowingAreas[currentMowingArea];
    if (currentMowingPaths.empty() && !create_mowing_plan(area_name)) {
      RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Could not create mowing plan, docking");
      // Start again from first area next time.
      reset();
      // We cannot create a plan, so we're probably done. Go to docking station
      return &DockingBehavior::INSTANCE;
    }

    // We have a plan, execute it
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Executing area "<<area_name<<" idx:"<<currentMowingArea<<" mowing plan");
    bool finished = execute_mowing_plan();
    if (finished) {
      // skip to next area if current
      RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Executing area "<<area_name<<" idx:"<<currentMowingArea<<" mowing plan - finished");
      currentMowingArea++;
      reset_paths();
      checkpoint();
    }
  }
  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] No more mowing areas or aborted");

  if (!nodeContext->is_valid()) {
    // something went wrong
    return nullptr;
  }
  // we got aborted, go to docking station
  return &DockingBehavior::INSTANCE;
}

void MowingBehavior::enter() {
  skip_area = false;
  skip_path = false;
  mower_enabled_flag = mower_enabled_flag_before_pause = paused = aborted = false;

  if(mowingAreas.empty()){
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] No active mowing areas configured. Assume we should mow ALL.");
    mower_map::srv::GetMowingAreasSrv getAreas;
    if (!mower_logic::callService(*getAreasClient, nodeContext, getAreas, std::chrono::seconds(10))) {
      RCLCPP_ERROR_STREAM(lg(), "[MowingBehavior] Error loading mowing area");
    }
    for(auto &area : getAreas.response.areas) {
      mowingAreas.push_back(area.name);
    }
  }

  if(!restore_checkpoint()){
    reset_checkpoint();
  }

  update_actions(true);
}

void MowingBehavior::exit() {
  update_actions(false);
}

void MowingBehavior::reset() {
  mowingAreas.clear();
  currentMowingArea = 0;
  reset_paths();
  // increase cumulative mowing angle offset increment
  currentMowingAngleIncrementSum = std::fmod(currentMowingAngleIncrementSum + getConfig().mow_angle_increment, 360);
  checkpoint();

  if (config.automatic_mode == eAutoMode::SEMIAUTO) {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Finished semiautomatic task");
    shared_state->active_semiautomatic_task = false;
  }
}

bool MowingBehavior::needs_gps() {
  return true;
}

bool MowingBehavior::create_mowing_plan(const std::string &area_name) {
  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Creating area "<<area_name<<" mowing plan");
  // Delete old plan and progress.
  currentMowingPaths.clear();

  // get the mowing area
  mower_map::srv::GetMowingAreaSrv getArea;
  getArea.request.name = area_name;
  if (!mower_logic::callService(*getAreaClient, nodeContext, getArea, std::chrono::seconds(10))) {
    RCLCPP_ERROR_STREAM(lg(), "[MowingBehavior] Error loading mowing area");
    return false;
  }

  // Area orientation is the same as the first point
  double angle = 0;
  auto points = getArea.response.area.area.points;
  if (points.size() >= 1) {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Mowing area num points: " << (int)points.size());
  } else {
    RCLCPP_ERROR_STREAM(lg(), "[MowingBehavior] Got empty area points");
  }

  if (points.size() >= 2) {
    tf2::Vector3 first(points[0].x, points[0].y, 0);
    for (auto point : points) {
      tf2::Vector3 second(point.x, point.y, 0);
      auto diff = second - first;
      if (diff.length() > 2.0) {
        // we have found a point that has a distance of > 1 m, calculate the angle
        angle = atan2(diff.y(), diff.x());
        RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Detected mow angle: " << angle);
        break;
      }
    }
  }

  // add mowing angle offset increment and return into the <-180, 180> range
  double mow_angle_offset = std::fmod(getConfig().mow_angle_offset + currentMowingAngleIncrementSum + 180, 360);
  if (mow_angle_offset < 0) mow_angle_offset += 360;
  mow_angle_offset -= 180;
  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] mowing angle offset (deg): " << mow_angle_offset);
  if (config.mow_angle_offset_is_absolute) {
    angle = mow_angle_offset * (M_PI / 180.0);
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Custom mowing angle: " << angle);
  } else {
    angle = angle + mow_angle_offset * (M_PI / 180.0);
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Auto-detected mowing angle + mowing angle offset: " << angle);
  }

  // calculate coverage
  slic3r_coverage_planner::srv::PlanPath pathSrv;
  //pathSrv.request.angle = angle;
  pathSrv.request.outline_count = config.outline_count;
  pathSrv.request.outline_overlap_count = config.outline_overlap_count;
  pathSrv.request.outline = getArea.response.area.area;
  pathSrv.request.holes = getArea.response.prohibited_areas;
  pathSrv.request.fill_type = slic3r_coverage_planner::PlanPathRequest::FILL_LINEAR;
  pathSrv.request.outer_offset = config.outline_offset;
  pathSrv.request.distance = config.tool_width;
  pathSrv.request.silent = true;
  pathSrv.request.perimeter_only = getConfig().perimeter_dry_run;

  double min_rotation = DBL_MAX;
  double min_rotation_angle = angle;
  //double min_outltines = config.outline_count;
  //for(int outlines = config.outline_count ; outlines<=config.outline_count+2;outlines++){
    //pathSrv.request.outline_count = outlines;
    for(double test_angle = 0; test_angle < M_PI*2; test_angle += 0.1 ) {
      pathSrv.request.angle = test_angle;
      if (mower_logic::callService(*pathClient, nodeContext, pathSrv, std::chrono::seconds(10))) {
        double summary_rotation = evaluate_path(pathSrv.response.paths);
        RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Rotation " << summary_rotation << " at angle "<<test_angle);
        if(summary_rotation<min_rotation){
          min_rotation = summary_rotation;
          min_rotation_angle = test_angle;
        }
      }
    }
//  }

  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Using min summary rotation " << min_rotation << " angle "<<min_rotation_angle);

  pathSrv.request.angle = min_rotation_angle;
  //pathSrv.request.outline_count = min_outltines;
  pathSrv.request.silent = false;

  if (!mower_logic::callService(*pathClient, nodeContext, pathSrv, std::chrono::seconds(10))) {
    RCLCPP_ERROR_STREAM(lg(), "[MowingBehavior] Error during coverage planning");
    return false;
  }

  currentMowingPaths = pathSrv.response.paths;

  // Calculate mowing plan digest from the poses
  // TODO: move to slic3r_coverage_planner
  CryptoPP::SHA256 hash;
  byte digest[CryptoPP::SHA256::DIGESTSIZE];
  for (const auto &path : currentMowingPaths) {
    for (const auto &pose_stamped : path.path.poses) {
      hash.Update(reinterpret_cast<const byte *>(&pose_stamped.pose), sizeof(geometry_msgs::msg::Pose));
    }
  }
  hash.Final((byte *)&digest[0]);
  CryptoPP::HexEncoder encoder;
  std::string mowingPlanDigest = "";
  encoder.Attach(new CryptoPP::StringSink(mowingPlanDigest));
  encoder.Put(digest, sizeof(digest));
  encoder.MessageEnd();

  // Proceed to checkpoint?
  if (mowingPlanDigest == currentMowingPlanDigest) {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Advancing to checkpoint, path: " << currentMowingPath
                                                                       << " pose: " << currentMowingPoseIndex);
  } else {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Ignoring checkpoint for plan ("
                    << currentMowingPlanDigest << ") current mowing plan is (" << mowingPlanDigest << ")");
    // Plan has changed so must restart the area
    currentMowingPlanDigest = mowingPlanDigest;
    currentMowingPath = 0;
    currentMowingPoseIndex = 0;
  }

  return true;
}

double MowingBehavior::evaluate_path(std::vector<slic3r_coverage_planner::msg::Path> &paths) {
  double summaryRotation = 0; 
  tf2::Quaternion quat;
  double roll, pitch, yaw;

  for (const auto &path : paths) {
    double prevYaw = 0;
    bool hasPrev = false;
    for (const auto &pose_stamped : path.path.poses) {
      tf2::fromMsg(pose_stamped.pose.orientation, quat);
      tf2::Matrix3x3 m(quat);
      m.getRPY(roll, pitch, yaw);
      if(hasPrev) {
        summaryRotation += abs(yaw - prevYaw);
      }else{
        hasPrev = true;
      }
      prevYaw = yaw;
    }
  }
  return summaryRotation;

  //for(slic3r_coverage_planner::msg::Path &path : paths) {
  //  path
 // }
}

int getCurrentMowPoseIndex() {
  ftc_local_planner::srv::PlannerGetProgress progressSrv;
  int currentIndex = -1;
  if (mower_logic::callService(*pathProgressClient, nodeContext, progressSrv, std::chrono::seconds(10))) {
    currentIndex = progressSrv.response.index;
  } else {
    RCLCPP_ERROR(lg(), "[MowingBehavior] getMowIndex() - Error getting progress from FTC planner");
  }
  return (currentIndex);
}

void printNavState(int state) {
  switch (state) {
    case mower_logic::NavState::PENDING: RCLCPP_INFO(lg(), "[MowingBehavior] State: Pending"); break;
    case mower_logic::NavState::ACTIVE: RCLCPP_INFO(lg(), "[MowingBehavior] State: Active"); break;
    case mower_logic::NavState::RECALLED: RCLCPP_INFO(lg(), "[MowingBehavior] State: Recalled"); break;
    case mower_logic::NavState::REJECTED: RCLCPP_INFO(lg(), "[MowingBehavior] State: Rejected"); break;
    case mower_logic::NavState::PREEMPTED: RCLCPP_INFO(lg(), "[MowingBehavior] State: Preempted"); break;
    case mower_logic::NavState::ABORTED: RCLCPP_INFO(lg(), "[MowingBehavior] State: Aborted"); break;
    case mower_logic::NavState::SUCCEEDED: RCLCPP_INFO(lg(), "[MowingBehavior] State: Succeeded"); break;
    case mower_logic::NavState::LOST: RCLCPP_INFO(lg(), "[MowingBehavior] State: Lost"); break;
    default: RCLCPP_INFO(lg(), "[MowingBehavior] State: Unknown Hu ?"); break;
  }
}

bool MowingBehavior::execute_mowing_plan() {
  int first_point_attempt_counter = 0;
  int first_point_trim_counter = 0;
  rclcpp::Time paused_time(0.0);

  // loop through all mowingPaths to execute the plan fully.
  while (currentMowingPath < currentMowingPaths.size() && nodeContext->is_valid() && !aborted) {
    ////////////////////////////////////////////////
    // PAUSE HANDLING
    ////////////////////////////////////////////////
    if (requested_pause_flag) {  // pause was requested
      this->setPause();          // set paused=true
      this->setMowerEnabled(false);
      u_int8_t last_requested_pause_flags = 0;
      while (requested_pause_flag)  // while emergency and/or manual pause not asked to continue, we wait
      {
        if (last_requested_pause_flags != requested_pause_flag) {
          update_actions(true);
        }
        last_requested_pause_flags = requested_pause_flag;

        std::string pause_reason = "";
        if (requested_pause_flag & ePauseReason::PAUSE_AUTO) {
          pause_reason += "on EMERGENCY";
          if (requested_pause_flag & ePauseReason::PAUSE_MANUAL) {
            pause_reason += " and ";
          }
        }
        if (requested_pause_flag & ePauseReason::PAUSE_MANUAL) {
          pause_reason += "waiting for CONTINUE";
        }
        RCLCPP_INFO_STREAM_THROTTLE(lg(), clk(), 30000, "[MowingBehavior] PAUSED (" << pause_reason << ")");
        rclcpp::Rate r(1.0);
        r.sleep();
      }
      // we will drop into paused, thus will also wait for GPS to be valid again
    }
    if (paused) {
      paused_time = nowT();
      while (!this->hasGoodGPS())  // while no good GPS we wait
      {
        RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] PAUSED (" << (nowT() - paused_time).seconds()
                                                    << "s) (waiting for GPS)");
        rclcpp::Rate r(1.0);
        r.sleep();
      }
      RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] CONTINUING");
      this->setContinue();
      update_actions(true);
    }

    auto &path = currentMowingPaths[currentMowingPath];
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Path segment length: " << path.path.poses.size() << " poses.");

    // Check if path is empty. If so, directly skip it
    if (currentMowingPoseIndex >= path.path.poses.size()) {
      RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Skipping empty path.");
      currentMowingPath++;
      currentMowingPoseIndex = 0;
      continue;
    }

    /////////////////////////////////////////////////////////////////////////////////////////////////////////
    // DRIVE TO THE FIRST POINT OF THE MOW PATH
    //
    // * we have n attempts, if we fail we go to pause() mode because most likely it was GPS problems that
    //   prevented us from reaching the inital pose
    // * after n attempts, we fail the mow area and skip to the next one
    /////////////////////////////////////////////////////////////////////////////////////////////////////////
    {
      RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (FIRST POINT)  Moving to path segment starting point");
      if (path.is_outline && getConfig().add_fake_obstacle) {
        mower_map::srv::SetNavPointSrv set_nav_point_srv;
        set_nav_point_srv.request.nav_pose = path.path.poses[currentMowingPoseIndex].pose;
        mower_logic::callService(*setNavPointClient, nodeContext, set_nav_point_srv, std::chrono::seconds(10));
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }

      mower_logic::DriveToPoseGoal moveBaseGoal;
      moveBaseGoal.target_pose = path.path.poses[currentMowingPoseIndex];
      moveBaseGoal.controller = "FTCPlanner";
      mbfClient->sendGoal(moveBaseGoal);
      std::this_thread::sleep_for(std::chrono::seconds(1));
      mower_logic::NavState current_status(mower_logic::NavState::PENDING);
      rclcpp::Rate r(10);

      // wait for path execution to finish
      while (nodeContext->is_valid()) {
        current_status = mbfClient->getState();
        if (current_status == mower_logic::NavState::ACTIVE ||
            current_status == mower_logic::NavState::PENDING) {
          // path is being executed, everything seems fine.
          // check if we should pause or abort mowing
          if (skip_area) {
            RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (FIRST POINT) SKIP AREA was requested.");
            // remove all paths in current area and return true
            this->setMowerEnabled(false);
            mbfClient->cancelAllGoals();
            reset_paths();
            skip_area = false;
            return true;
          }
          if (skip_path) {
            skip_path = false;
            currentMowingPath++;
            currentMowingPoseIndex = 0;
            return false;
          }
          if (aborted) {
            RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (FIRST POINT) ABORT was requested - stopping path execution.");
            mbfClient->cancelAllGoals();
            this->setMowerEnabled(false);
            currentMowingPaths.clear();
            return false;
          }
          if (requested_pause_flag) {
            RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (FIRST POINT) PAUSE was requested - stopping path execution.");
            mbfClient->cancelAllGoals();
            this->setMowerEnabled(false);
            return false;
          }
        } else {
          RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (FIRST POINT)  Got status "
                          << current_status.toString() << " from MBF/FTCPlanner -> Stopping path execution.");
          // we're done, break out of the loop
          break;
        }
        r.sleep();
      }

      first_point_attempt_counter++;
      if (current_status != mower_logic::NavState::SUCCEEDED) {
        // we cannot reach the start point
        RCLCPP_ERROR_STREAM(lg(), "[MowingBehavior] (FIRST POINT) - Could not reach goal (first point). Planner Status was: "
                         << current_status);
        // we have 3 attempts to get to the start pose of the mowing area
        if (first_point_attempt_counter < config.max_first_point_attempts) {
          RCLCPP_WARN_STREAM(lg(), "[MowingBehavior] (FIRST POINT) - Attempt " << first_point_attempt_counter << " / "
                                                                      << config.max_first_point_attempts
                                                                      << " Making a little pause ...");
          this->setPause();
          update_actions(true);
        } else {
          // We failed to reach the first point in the mow path by simply repeating the drive to process
          // So now we will trim the path by removing the first pose
          if (first_point_trim_counter < config.max_first_point_trim_attempts) {
            // We try now to remove the first point so the 2nd, 3rd etc point becomes our target
            // mow path points are offset by 10cm
            RCLCPP_WARN_STREAM(lg(), "[MowingBehavior] (FIRST POINT) - Attempt "
                            << first_point_trim_counter << " / " << config.max_first_point_trim_attempts
                            << " Trimming first point off the beginning of the mow path.");
            currentMowingPoseIndex++;
            first_point_trim_counter++;
            first_point_attempt_counter = 0;  // give it another <config.max_first_point_attempts> attempts
            this->setPause();
            update_actions(true);
          } else {
            // Unable to reach the start of the mow path (we tried multiple attempts for the same point, and we skipped
            // points which also didnt work, time to give up)
            RCLCPP_ERROR_STREAM(lg(), "[MowingBehavior] (FIRST POINT) Max retries reached, we are unable to reach any of the first points - "
                "aborting at index: "
                << currentMowingPoseIndex << " path: " << currentMowingPath << " area: " << currentMowingArea);
            this->abort();
          }
        }
        continue;
      }

      mower_map::srv::ClearNavPointSrv clear_nav_point_srv;
      mower_logic::callService(*clearNavPointClient, nodeContext, clear_nav_point_srv, std::chrono::seconds(10));

      // we have reached the start pose of the mow area, reset error handling values
      first_point_attempt_counter = 0;
      first_point_trim_counter = 0;
    }

    ////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // Execute the path segment and either drop it if we finished it successfully or trim it if we were aborted
    ////////////////////////////////////////////////////////////////////////////////////////////////////////////
    {
      // enable mower (only when we reach the start not on the way to mowing already)
      bool run_mower_blade = !getConfig().perimeter_dry_run;
      this->setMowerEnabled(run_mower_blade);

      nav2_msgs::action::FollowPath::Goal exePathGoal;
      nav_msgs::msg::Path exePath;
      exePath.header = path.path.header;
      exePath.poses = std::vector<geometry_msgs::msg::PoseStamped>(path.path.poses.begin() + currentMowingPoseIndex,
                                                              path.path.poses.end());
      int exePathStartIndex = currentMowingPoseIndex;
      // ExePathGoal carried angle_tolerance / dist_tolerance / tolerance_from_action. nav2
      // FollowPath has none of those fields — the goal checker configured on the
      // controller host owns the tolerances — and the FTC plugin never read them on
      // the ROS 1 line (plan §11.1). Dropped, and recorded in PORT-NOTES.md.
      exePathGoal.path = exePath;
      exePathGoal.controller_id = "FTCPlanner";

      RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (MOW) First point reached - Executing mow path with "
                      << path.path.poses.size() << " poses, from index " << exePathStartIndex);
      mbfClientExePath->sendGoal(exePathGoal);
      std::this_thread::sleep_for(std::chrono::seconds(1));
      mower_logic::NavState current_status(mower_logic::NavState::PENDING);
      rclcpp::Rate r(10);

      // wait for path execution to finish
      while (nodeContext->is_valid()) {
        current_status = mbfClientExePath->getState();
        if (current_status == mower_logic::NavState::ACTIVE ||
            current_status == mower_logic::NavState::PENDING) {
          // path is being executed, everything seems fine.
          // check if we should pause or abort mowing
          if (skip_area) {
            RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (MOW) SKIP AREA was requested.");
            // remove all paths in current area and return true
            this->setMowerEnabled(false);
            currentMowingPaths.clear();
            skip_area = false;
            return true;
          }
          if (skip_path) {
            skip_path = false;
            currentMowingPath++;
            currentMowingPoseIndex = 0;
            return false;
          }
          if (aborted) {
            RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (MOW) ABORT was requested - stopping path execution.");
            mbfClientExePath->cancelAllGoals();
            this->setMowerEnabled(false);
            reset_paths();
            break;  // Trim path
          }
          if (requested_pause_flag) {
            RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (MOW) PAUSE was requested - stopping path execution.");
            mbfClientExePath->cancelAllGoals();
            this->setMowerEnabled(false);
            break;  // Trim path
          }
          if (current_status == mower_logic::NavState::ACTIVE) {
            // show progress
            int currentIndex = getCurrentMowPoseIndex();
            if (currentIndex != -1) {
              currentMowingPoseIndex = exePathStartIndex + currentIndex;
            }
            RCLCPP_INFO_STREAM_THROTTLE(lg(), clk(), 5000, "[MowingBehavior] (MOW) Progress: " << currentMowingPoseIndex << "/" << path.path.poses.size());
            if (nowT() - last_checkpoint > rclcpp::Duration(std::chrono::duration<double>(30.0))) checkpoint();
          }
        } else {
          RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (MOW) Got status " << current_status
                                                               << " from MBF/FTCPlanner -> Stopping path execution.");
          // we're done, break out of the loop
          break;
        }
        r.sleep();
      }

      // Only skip/trim if goal execution began
      if (current_status != mower_logic::NavState::PENDING &&
          current_status != mower_logic::NavState::RECALLED && !aborted) {
        RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (MOW) PlannerGetProgress currentMowingPoseIndex = "
                        << currentMowingPoseIndex << " of " << path.path.poses.size());
        printNavState(current_status);
        // if we have fully processed the segment or we have encountered an error, drop the path segment
        /* TODO: we can not trust the SUCCEEDED state because the planner sometimes says suceeded with
            the currentIndex far from the size of the poses ! (BUG in planner ?)
            instead we trust only the currentIndex vs. poses.size() */
        if (currentMowingPoseIndex >= path.path.poses.size() ||
            (path.path.poses.size() - currentMowingPoseIndex) < 5)  // fully mowed the path ?
        {
          RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (MOW) Mow path finished, skipping to next mow path.");
          currentMowingPath++;
          currentMowingPoseIndex = 0;
          checkpoint();
          // continue with next segment
        } else {
          // we didnt drive all points in the mow path, so we go into pause mode
          // TODO: we should figure out the likely reason for our failure to complete the path
          // if GPS -> PAUSE
          // if something else -> Recovery Behaviour ?

          // currentMowingPathIndex might be 0 if we never consumed one of the points, we advance at least 1 point
          if (currentMowingPoseIndex == 0) currentMowingPoseIndex++;
          if (!requested_pause_flag) {
            RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] (MOW) PAUSED due to MBF Error at " << currentMowingPoseIndex);
            this->setPause();
            update_actions(true);
          }
        }
      }
    }
  }

  this->setMowerEnabled(false);

  // true, if we have executed all paths
  return currentMowingPath >= currentMowingPaths.size();
}

void MowingBehavior::command_home() {
  if (shared_state->active_semiautomatic_task) {
    // We are in semiautomatic task, mark it as manually paused.
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Manually pausing semiautomatic task");
    shared_state->semiautomatic_task_paused = true;
  }
  if (paused) {
    // Request continue to wait for odom
    this->requestContinue(ePauseReason::PAUSE_FORCE);
    // Then instantly abort i.e. go to dock.
  }
  this->abort();
}

void MowingBehavior::command_start() {
  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] MANUAL CONTINUE");
  if (shared_state->active_semiautomatic_task && shared_state->semiautomatic_task_paused) {
    // We are in semiautomatic task and paused, user wants to resume, so store that immediately.
    // This way, once we are docked the mower will continue as soon as all other conditions are g2g
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Resuming semiautomatic task");
    shared_state->semiautomatic_task_paused = true;
  }
  this->requestContinue(ePauseReason::PAUSE_MANUAL);
}

void MowingBehavior::command_s1() {
  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] MANUAL PAUSED");
  this->requestPause(ePauseReason::PAUSE_MANUAL);
}

void MowingBehavior::command_s2() {
  skip_area = true;
}

bool MowingBehavior::redirect_joystick() {
  return false;
}

uint8_t MowingBehavior::get_sub_state() {
  return currentMowingArea;
}

uint8_t MowingBehavior::get_state() {
  return mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_AUTONOMOUS;
}

int16_t MowingBehavior::get_current_area() {
  return currentMowingArea;
}

int16_t MowingBehavior::get_current_path() {
  return currentMowingPath;
}

int16_t MowingBehavior::get_current_pose_index() {
  return currentMowingPoseIndex;
}

MowingBehavior::MowingBehavior() {
  last_checkpoint = mower_logic::zeroTime();
  
  actions.clear();
  actions.push_back(createAction("pause", "Pause Mowing", 0x03C0));
  actions.push_back(createAction("continue", "Continue Mowing", 0x03C1));
  actions.push_back(createAction("abort_mowing", "Stop Mowing", 0x03C2));
  actions.push_back(createAction("skip_area", "Skip Area", 0x03C3));
  actions.push_back(createAction("skip_path", "Skip Path", 0x03C4));
}

void MowingBehavior::handle_action(const std::string& action, const std::string& parameters) {
  if (action == "mower_logic:mowing/pause") {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] got pause command");
    this->requestPause(ePauseReason::PAUSE_MANUAL);
  } else if (action == "mower_logic:mowing/continue") {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] got continue command");
    this->requestContinue(ePauseReason::PAUSE_MANUAL);
  } else if (action == "mower_logic:mowing/abort_mowing") {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] got abort mowing command");
    if (paused) {
      // Request continue to wait for odom
      this->requestContinue(ePauseReason::PAUSE_FORCE);
      // Then instantly abort i.e. go to dock.
    }
    this->abort();
  } else if (action == "mower_logic:mowing/skip_area") {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] got skip_area command");
    skip_area = true;
  } else if (action == "mower_logic:mowing/skip_path") {
    RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] got skip_path command");
    skip_path = true;
  }
  update_actions(true);
}

void MowingBehavior::update_actions(bool enable) {
  for (auto &a : actions) {
    a.enabled = enable;
  }

  if (enable) {
    // pause / resume switch. other actions are always available
    actions[0].enabled = !(requested_pause_flag & ePauseReason::PAUSE_MANUAL);
    actions[1].enabled = requested_pause_flag & ePauseReason::PAUSE_MANUAL;
  }

  registerActions("mower_logic:mowing", actions);
}

void MowingBehavior::checkpoint() {
  rosbag::Bag bag;
  mower_logic::msg::CheckPoint cp;
  cp.currentMowingPath = currentMowingPath;
  cp.currentMowingAreaName = currentMowingArea < mowingAreas.size() ? mowingAreas[currentMowingArea] : "-";
  cp.currentMowingPoseIndex = currentMowingPoseIndex;
  cp.currentMowingPlanDigest = currentMowingPlanDigest;
  cp.currentMowingAngleIncrementSum = currentMowingAngleIncrementSum;

  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Save checkpoint area "<<cp.currentMowingAreaName<<" path index "<<cp.currentMowingPath<<" pose index "<<cp.currentMowingPoseIndex);

  bag.open("checkpoint.bag", rosbag::bagmode::Write);
  bag.write("checkpoint", nowT(), cp);
  bag.close();
  last_checkpoint = nowT();
}

void MowingBehavior::reset_checkpoint() {
  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Reset checkpint");
  currentMowingArea = 0;
  currentMowingAngleIncrementSum = 0;
  reset_paths();
}

void MowingBehavior::reset_paths() {
  RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Reset path");
  currentMowingPath = 0;
  currentMowingPaths.clear();
  currentMowingPoseIndex = 0;
}

bool MowingBehavior::restore_checkpoint() {
  rosbag::Bag bag;
  bool found = false;
  try {
    bag.open("checkpoint.bag");
  } catch (rosbag::BagIOException &e) {
    // Checkpoint does not exist or is corrupt, start at the very beginning
    return false;
  }
  {
    rosbag::View view(bag, rosbag::TopicQuery("checkpoint"));
    for (rosbag::MessageInstance const m : view) {
      auto cp = m.instantiate<mower_logic::msg::CheckPoint>();
      if (cp) {
        int32_t cpAreaIndex = -1;
        for(int32_t i = 0;i<mowingAreas.size();i++) {
          if(mowingAreas[i] == cp->currentMowingAreaName) {
            cpAreaIndex = i;
            break;
          }
        }

        if(cpAreaIndex != -1) {        
          RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Restoring checkpoint for plan ("
                        << cp->currentMowingPlanDigest << ")"
                        << " area: " << cp->currentMowingAreaName << " path: " << cp->currentMowingPath
                        << " index: " << cp->currentMowingPoseIndex
                        << " angle increment sum: " << cp->currentMowingAngleIncrementSum);
          currentMowingPath = cp->currentMowingPath;
          currentMowingArea = cpAreaIndex;
          currentMowingPoseIndex = cp->currentMowingPoseIndex;
          currentMowingPlanDigest = cp->currentMowingPlanDigest;
          currentMowingAngleIncrementSum = cp->currentMowingAngleIncrementSum;
          found = true;
          break;
        } else {
          RCLCPP_INFO_STREAM(lg(), "[MowingBehavior] Restore checkpoint area missing "<<cp->currentMowingAreaName);
        }
      }
    }
    bag.close();
  }
  return found;
}
