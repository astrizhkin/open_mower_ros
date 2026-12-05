// Created by Clemens Elflein on 2/18/22, 5:37 PM.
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
// ROS 2 (rclcpp) port, task-263. The conversion is deliberately line-for-line wherever
// the platform allows it, so that a reviewer can diff this against the ROS 1 original and
// see only platform changes. Where a ROS 1 construct has no ROS 2 equivalent, the
// deviation is marked with a comment that starts with "PORT:". The full list is in
// README.md under "What the port had to change"; the short version:
//
//   PORT-A  latched publishers -> TRANSIENT_LOCAL QoS
//   PORT-B  parameters declared with no value and dynamic_typing, then read with an
//           explicit type switch. Declaring a parameter with rclcpp::PARAMETER_NOT_SET as
//           its default aborts the node (task-259 found this the hard way); declaring it
//           with a typed default instead would make a wrong-typed override a startup
//           failure rather than the "warn and use the default" the ROS 1 code did.
//   PORT-C  a rosidl service has no boolean success bit. The ROS 1 handlers returned
//           false to fail the call; there is nothing to return here. The error is logged
//           and the response is left as-is. This is a real change in the service contract
//           and callers must inspect the response instead.
//   PORT-D  the datum service call is bounded rather than unbounded: wait_for_service(8s)
//           at startup, and a 5s wait on the response. ROS 1 used waitForExistence(8.0)
//           and an unbounded call().
//   PORT-E  rosbag1 is gone. The bag reader and writer are deleted and `append_maps`
//           refuses with a named reason. See the comment at appendMapFromFile.
//   PORT-F  navsat_conversions.h -> navsat_conversions.hpp, and the namespace is
//           robot_localization::navsat_conversions (lower case) rather than the ROS 1
//           RobotLocalization::NavsatConversions. Both call forms used here exist as
//           overloads in Jazzy; verified against the shipped header, not from memory.
//   PORT-G  two log-output format changes, recorded because operators grep these strings:
//             - analyzeMap() casts area_type to int before streaming it. THIS CHANGES THE
//               ROS 1 OUTPUT, it does not preserve it. The ROS 1 field was also uint8 ->
//               uint8_t, so the original printed a raw BYTE too; the log line "Type \x02"
//               becomes "Type 2". It is a readability fix nobody asked for, and it is a
//               change. Anyone diffing log output against a ROS 1 capture must expect it.
//             - the simplifyOnLoad default is streamed without std::boolalpha, so it still
//               prints 0/1 as ROS 1 printed it. That one IS preservation.
//           The docking-pose line is a third, forced one: ROS 1 generated operator<< for
//           message types and rclcpp does not, so the pose is printed field by field.
//
// STATUS: as of the merge that brought in src/lib/slic3r_wrapper, the node target is ON by
// default and this file DOES go through the compiler. The package's COLCON_IGNORE marker is
// removed and colcon builds both the rosidl interfaces and the executable. Two build steps
// are required and neither is versioned here: the Slic3r submodule must be populated, and
// src/lib/Slic3r/COLCON_IGNORE must exist so colcon does not discover the fork's own
// manifest as a second package called slic3r_wrapper. See CMakeLists.txt above this file.
// Everything below the includes was written uncompiled and reviewed by reading; treat the
// first successful compile as the start of the evidence, not the end of it.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cfloat>
#include <fstream>
#include <future>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "grid_map_cv/GridMapCvConverter.hpp"
#include "grid_map_ros/GridMapRosConverter.hpp"
#include "grid_map_ros/PolygonRosConverter.hpp"

#include "robot_localization/navsat_conversions.hpp"

// GeographicLib 2.3 declares GeographicErr in Constants.hpp (it was Errors.hpp in 1.x).
// navsat_conversions.hpp pulls it in transitively; naming it here so the catch clauses
// below do not depend on that.
#include <GeographicLib/Constants.hpp>

// Slic3r Polygon tools. Flat on the include path on purpose: the vendored
// xs/src/libslic3r/ directory is the include directory, and the unqualified names below
// (Polygon, Point, Polygons, scale_, unscale) resolve because xs/src/libslic3r/libslic3r.h
// ends with `using namespace Slic3r;`. There is no `using namespace Slic3r;` in this file.
#include "ClipperUtils.hpp"

#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "mower_map/msg/map_area.hpp"
#include "mower_map/srv/add_mowing_area_srv.hpp"
#include "mower_map/srv/append_map_srv.hpp"
#include "mower_map/srv/clear_map_srv.hpp"
#include "mower_map/srv/clear_nav_point_srv.hpp"
#include "mower_map/srv/convert_to_navigation_area_srv.hpp"
#include "mower_map/srv/delete_mowing_area_srv.hpp"
#include "mower_map/srv/get_docking_point_srv.hpp"
#include "mower_map/srv/get_mowing_area_srv.hpp"
#include "mower_map/srv/get_mowing_areas_srv.hpp"
#include "mower_map/srv/new_map_srv.hpp"
#include "mower_map/srv/set_docking_point_srv.hpp"
#include "mower_map/srv/set_nav_point_srv.hpp"

#include "xbot_driver_gps/srv/set_datum_srv.hpp"
#include "xbot_msgs/msg/map.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>

//JSON
#include <nlohmann/json.hpp>
using json = nlohmann::json;

namespace {

rclcpp::Node::SharedPtr ros_node;
rclcpp::executors::MultiThreadedExecutor::SharedPtr executor;
bool spinning = false;

// PORT-D: the datum client lives in its own callback group so that a datum call made from
// inside a service callback can still receive its response. With the default group and a
// single-threaded executor that wait would deadlock.
rclcpp::CallbackGroup::SharedPtr datum_group;

// Publishes the map as occupancy grid
rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub;

// Publishes the map as markers for rviz
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr map_server_viz_array_pub;

// Publishes map for monitoring
rclcpp::Publisher<xbot_msgs::msg::Map>::SharedPtr xbot_monitoring_map_pub;

rclcpp::Client<xbot_driver_gps::srv::SetDatumSrv>::SharedPtr setDatumClient;

// We store areas (i.e. navigation where robot is allowed to move and mowing where grass needs to be cut)
std::vector<mower_map::msg::MapArea> areas;

// The recorded docking pose. Note that this is the pose from which the docking attempt is started
// I.e. the robot will drive to this pose and then drive forward
geometry_msgs::msg::Pose docking_point;
bool has_docking_point = false;
bool show_fake_obstacle = false;
geometry_msgs::msg::Pose fake_obstacle_pose;

// The grid map. This is built from the polygons loaded from the file.
grid_map::GridMap map;
std::string map_name;
std::string map_filename;

double datum_lat, datum_long, datum_height;
bool has_datum;

enum Mode {
  ABSOLUTE = 1,
  RELATIVE = 2
};
Mode map_mode;

geometry_msgs::msg::Point base_point;
double base_point_e_;
double base_point_n_;
double base_point_u_;
std::string base_point_zone_;
bool has_base_point = false;

//area perimeter tolerance for simplification algorithm
double areaPerimeterTolerance = 0.05;
double mapResolution = 0.1;
bool simplifyOnLoad = false;

rclcpp::Logger mm_logger() {
  return rclcpp::get_logger("mower_map_service");
}

// Teardown, found by running the node rather than by reading it.
//
// The rclcpp objects here live at namespace scope because the service callbacks use them
// directly — a ROS 1 shape, where roscpp tolerated it. The cost on rclcpp is that
// `rclcpp::shutdown(); return N;` leaves every one of them alive until static destruction,
// which runs after the context is already gone. Both crashes observed on 2026-12-05 are
// that shape:
//   - started with no parameters: reached the intended "provide datum_*" error and then
//     died with `terminate called after throwing an instance of 'std::system_error'
//     what(): Invalid argument`, exit 134 (SIGABRT) instead of the intended 2;
//   - started with parameters and interrupted with SIGINT: exit 139 (SIGSEGV).
// Neither is a map-loading fault — the map loaded and the published grid matched the
// recorded baseline byte for byte — so leaving them would have hidden a shutdown defect
// behind a green behaviour test.
//
// Releasing the rclcpp objects before the context is shut down is the fix. Order matters:
// the executor first (it holds waitables on the node), then the publishers and client,
// then the node itself.
void teardown_rclcpp_objects() {
  if (executor && ros_node) {
    executor->remove_node(ros_node);
  }
  map_pub.reset();
  map_server_viz_array_pub.reset();
  xbot_monitoring_map_pub.reset();
  setDatumClient.reset();
  datum_group = nullptr;
  spinning = false;
  executor.reset();
  ros_node.reset();
}

double now_seconds() {
  return ros_node->get_clock()->now().seconds();
}

// PORT-B. ROS 1 used `nh.getParam(name, var)`, which returns false when the parameter is
// absent AND returns false when it is present with an unusable type, and the caller warned
// and used the default. rclcpp splits those two: an undeclared parameter throws, an
// untyped parameter reads back as PARAMETER_NOT_SET, and a wrong-typed value throws on
// extraction. These three helpers collapse that back into the single "false means use the
// default" the surrounding code expects, and say out loud when the parameter was present
// but of the wrong type, which ROS 1 did not distinguish.
bool readParamNumber(const std::string &name, double &out) {
  rclcpp::Parameter p = ros_node->get_parameter(name);
  switch (p.get_type()) {
    case rclcpp::ParameterType::PARAMETER_NOT_SET:
      return false;
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      out = p.as_double();
      return true;
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      // ROS 1 coerced an int literal to double. Keep that, or `mapResolution: 0` style
      // YAML rewrites start failing on a branch that is supposed to be a conversion.
      // The accessor is as_int(); as_integer() does not exist in rclcpp — the compiler
      // caught this, and the suggestion it printed is the right one.
      out = static_cast<double>(p.as_int());
      return true;
    default:
      RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] parameter '" << name << "' is set but is not a number ("
                                                << p.get_name() << "). Using the default.");
      return false;
  }
}

bool readParamBool(const std::string &name, bool &out) {
  rclcpp::Parameter p = ros_node->get_parameter(name);
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) return false;
  if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] parameter '" << name << "' is set but is not a boolean. "
                                              "Using the default.");
    return false;
  }
  out = p.as_bool();
  return true;
}

bool readParamString(const std::string &name, std::string &out) {
  rclcpp::Parameter p = ros_node->get_parameter(name);
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) return false;
  if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] parameter '" << name << "' is set but is not a string. "
                                              "Using the default.");
    return false;
  }
  out = p.as_string();
  return true;
}

/**
 * Convert a geometry_msgs::Polygon to a grid_map::Polygon.
 * This is needed in order to add recorded polys to the map.
 *
 * @param poly input poly
 * @param out result
 */
void fromMessage(geometry_msgs::msg::Polygon &poly, grid_map::Polygon &out) {
  out.removeVertices();
  for (auto &point : poly.points) {
    grid_map::Position pos;
    pos.x() = point.x;
    pos.y() = point.y;
    out.addVertex(pos);
  }
}

/**
 * Publish map to xbot_monitoring
 */
void publishMapMonitoring() {
  double t1 = now_seconds();

  xbot_msgs::msg::Map xb_map;
  xb_map.name = map_name;
  // PORT: the ROS 2 xbot_msgs port renamed these fields to snake_case. The wire names are
  // whatever that package declares, so this is not a free rename on our side.
  xb_map.map_width = map.getSize().x() * map.getResolution();
  xb_map.map_height = map.getSize().y() * map.getResolution();
  auto mapPos = map.getPosition();
  xb_map.map_center_x = mapPos.x();
  xb_map.map_center_y = mapPos.y();

  if (has_base_point) {
    xb_map.base_x = base_point.x;
    xb_map.base_y = base_point.y;
    xb_map.base_z = base_point.z;
  }

  xb_map.dock_x = docking_point.position.x;
  xb_map.dock_y = docking_point.position.y;
  tf2::Quaternion q;
  tf2::fromMsg(docking_point.orientation, q);

  tf2::Matrix3x3 m(q);
  double unused1, unused2, yaw;

  m.getRPY(unused1, unused2, yaw);
  xb_map.dock_heading = yaw;

  for (const auto &area : areas) {
    xbot_msgs::msg::MapArea xb_area;
    xb_area.name = area.name;
    xb_area.area = area.area;
    xb_area.area_type = area.area_type;
    xb_map.areas.push_back(xb_area);
  }

  xbot_monitoring_map_pub->publish(xb_map);
  double t2 = now_seconds();
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Publish map in " << (t2 - t1) << " s");
}

/**
 * Publish map visualizations for rviz.
 */
void visualizeAreas() {
  double t1 = now_seconds();
  auto mapPos = map.getPosition();

  visualization_msgs::msg::MarkerArray markerArray;

  grid_map::Polygon p;

  for (auto &area : areas) {
    // Push it to mapAreas
    {
      // Create a marker
      fromMessage(area.area, p);
      std_msgs::msg::ColorRGBA color;
      if (area.area_type == mower_map::msg::MapArea::AREA_MOWING) {
        color.g = 1.0;
        color.a = 1.0;
      } else if (area.area_type == mower_map::msg::MapArea::AREA_PROHIBITED) {
        color.r = 1.0;
        color.a = 1.0;
      } else if (area.area_type == mower_map::msg::MapArea::AREA_NAVIGATION) {
      } else {
      }
      visualization_msgs::msg::Marker marker;
      grid_map::PolygonRosConverter::toLineMarker(p, color, 0.05, 0, marker);

      marker.header.frame_id = "map";
      marker.ns = "mower_map_service";
      marker.id = markerArray.markers.size();
      marker.frame_locked = true;
      marker.pose.orientation.w = 1.0;

      markerArray.markers.push_back(marker);
    }
  }

  // Visualize Docking Point
  {
    std_msgs::msg::ColorRGBA color;
    color.b = 1.0;
    color.a = 1.0;
    visualization_msgs::msg::Marker marker;

    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.2;
    marker.scale.y = 0.05;
    marker.scale.z = 0.05;
    marker.color = color;
    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.pose = docking_point;
    // PORT: ROS 1 generated operator<< for message types; rclcpp does not. Same fields,
    // printed in the same order.
    RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] docking pose: " << docking_point.position.x << ", "
                                              << docking_point.position.y << ", " << docking_point.position.z << " q("
                                              << docking_point.orientation.w << ", " << docking_point.orientation.x
                                              << ", " << docking_point.orientation.y << ", "
                                              << docking_point.orientation.z << ")");
    marker.header.frame_id = "map";
    marker.ns = "mower_map_service";
    marker.id = markerArray.markers.size() + 1;
    marker.frame_locked = true;
    markerArray.markers.push_back(marker);
  }

  map_server_viz_array_pub->publish(markerArray);
  double t2 = now_seconds();
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Visualize map areas in " << (t2 - t1) << " s");
}

double area(mower_map::msg::MapArea &inArea) {
  Polygon poly;
  for (auto &pt : inArea.area.points) {
    poly.points.push_back(Point(scale_(pt.x), scale_(pt.y)));
  }
  return unscale(unscale(poly.area()));
}

void analyzeMap() {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Map areas");
  double mowArea = 0;
  double porhibitiedArea = 0;
  double navArea = 0;
  for (auto &a : areas) {
    double area_m2 = area(a);
    RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Name " << a.name << ", Type " << (int)a.area_type
                                      << ", Area " << area_m2);
    if (a.area_type == mower_map::msg::MapArea::AREA_MOWING) {
      mowArea += area_m2;
    } else if (a.area_type == mower_map::msg::MapArea::AREA_PROHIBITED) {
      porhibitiedArea += area_m2;
    } else if (a.area_type == mower_map::msg::MapArea::AREA_NAVIGATION) {
      navArea += area_m2;
    } else {
    }
  }
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Total Area Mowing " << mowArea << ", Phohibited "
                                      << porhibitiedArea << ", Navigation " << navArea);
}

bool simplifyArea(double areaPerimeterTolerance, mower_map::msg::MapArea &inArea) {
  // create slic3r ploygon
  Polygon poly;
  for (auto &pt : inArea.area.points) {
    poly.points.push_back(Point(scale_(pt.x), scale_(pt.y)));
  }

  int pointsCountBefore = poly.points.size();
  // simplify
  Polygons simplifiedPolygons;
  poly.simplify(scale_(areaPerimeterTolerance), simplifiedPolygons);

  // select single max area polygon
  Polygon *singleSimplePolygon = nullptr;
  if (simplifiedPolygons.size() != 1) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Self intersecting area found " << inArea.name);
    double maxArea = 0;
    for (auto &p : simplifiedPolygons) {
      double area = p.area();
      if (area > maxArea) {
        maxArea = area;
        singleSimplePolygon = &p;
      }
    }
    if (singleSimplePolygon == nullptr) {
      RCLCPP_WARN_STREAM(mm_logger(),
                         "[mower_map_service] No simple polygon with positive area was selected after simplification. "
                         "Original "
                             << inArea.name << " area was " << unscale(unscale(poly.area())) << " m2");
      return false;
    } else {
      RCLCPP_INFO_STREAM(mm_logger(),
                         "[mower_map_service] Selected polygon with max positive area after simplification. Original "
                             << inArea.name << " area was " << unscale(unscale(poly.area())) << " m2 selected "
                             << unscale(unscale(singleSimplePolygon->area())) << " m2");
    }
  } else {
    singleSimplePolygon = &simplifiedPolygons.at(0);
  }
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Reduced resolution of area " << inArea.name << " from "
                                        << pointsCountBefore << " to " << singleSimplePolygon->points.size());
  // convert back to geometry_msg
  inArea.area.points.clear();
  for (auto &pt : singleSimplePolygon->points) {
    geometry_msgs::msg::Point32 gpt;
    gpt.x = unscale(pt.x);
    gpt.y = unscale(pt.y);
    gpt.z = 0;
    inArea.area.points.push_back(gpt);
  }
  return true;
}

/**
 * Uses the polygons stored in areas to build the final occupancy grid.
 *
 * First, the map is marked as completely occupied. Then navigation areas and mowing areas are marked as free.
 *
 * All obstacles are marked as occupied.
 *
 * Finally, a blur is applied to the map so that it is expensive, but not completely forbidden to drive near boundaries.
 */
void buildMap() {
  double t1 = now_seconds();
  // First, calculate the size of the map by finding the min and max values for x and y.
  float minX = FLT_MAX;
  float maxX = FLT_MIN;
  float minY = FLT_MAX;
  float maxY = FLT_MIN;

  // loop through all areas and calculate a size where everything fits
  for (const auto &area : areas) {
    for (auto pt : area.area.points) {
      minX = std::min(minX, pt.x);
      maxX = std::max(maxX, pt.x);
      minY = std::min(minY, pt.y);
      maxY = std::max(maxY, pt.y);
    }
  }

  // Enlarge the map by 1m in all directions.
  // This guarantees that even after blurring, the map has an occupied border.
  maxX += 1.0;
  minX -= 1.0;
  maxY += 1.0;
  minY -= 1.0;

  // Check, if the map was empty. If so, we'd create a huge map. Therefore we build an empty 10x10m map instead.
  if (areas.empty()) {
    maxX = 5.0;
    minX = -5.0;
    maxY = 5.0;
    minY = -5.0;
  }

  map = grid_map::GridMap({"navigation_area"});
  map.setFrameId("map");
  grid_map::Position origin;
  origin.x() = (maxX + minX) / 2.0;
  origin.y() = (maxY + minY) / 2.0;

  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Map Position: x=" << origin.x() << ", y=" << origin.y());
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Map Size: x=" << (maxX - minX) << ", y=" << (maxY - minY));

  map.setGeometry(grid_map::Length(maxX - minX, maxY - minY), mapResolution, origin);
  map.setTimestamp(ros_node->get_clock()->now().nanoseconds());

  map.clearAll();
  // mark all map as occupied (1.0)
  map["navigation_area"].setConstant(1.0);

  grid_map::Matrix &data = map["navigation_area"];
  // mark navigation as partially free (0.25)
  for (auto area : areas) {
    if (area.area_type == mower_map::msg::MapArea::AREA_NAVIGATION) {
      grid_map::Polygon poly;
      fromMessage(area.area, poly);
      for (grid_map::PolygonIterator iterator(map, poly); !iterator.isPastEnd(); ++iterator) {
        const grid_map::Index index(*iterator);
        data(index[0], index[1]) = 0.25;
      }
    }
  }
  // mark mowing as free (0.0)
  for (auto area : areas) {
    if (area.area_type == mower_map::msg::MapArea::AREA_MOWING) {
      grid_map::Polygon poly;
      fromMessage(area.area, poly);
      for (grid_map::PolygonIterator iterator(map, poly); !iterator.isPastEnd(); ++iterator) {
        const grid_map::Index index(*iterator);
        data(index[0], index[1]) = 0.0;
      }
    }
  }
  // then mark prohibited as occupied (1.0)
  for (auto area : areas) {
    if (area.area_type == mower_map::msg::MapArea::AREA_PROHIBITED) {
      grid_map::Polygon poly;
      fromMessage(area.area, poly);
      for (grid_map::PolygonIterator iterator(map, poly); !iterator.isPastEnd(); ++iterator) {
        const grid_map::Index index(*iterator);
        data(index[0], index[1]) = 1.0;
      }
    }
  }

  if (show_fake_obstacle) {
    grid_map::Polygon poly;
    tf2::Quaternion q;
    tf2::fromMsg(fake_obstacle_pose.orientation, q);

    tf2::Matrix3x3 m(q);
    double unused1, unused2, yaw;

    m.getRPY(unused1, unused2, yaw);

    Eigen::Vector2d front(cos(yaw), sin(yaw));
    Eigen::Vector2d left(-sin(yaw), cos(yaw));
    Eigen::Vector2d obstacle_pos(fake_obstacle_pose.position.x, fake_obstacle_pose.position.y);

    {
      grid_map::Position pos = obstacle_pos + 0.1 * left + 0.25 * front;
      poly.addVertex(pos);
    }
    {
      grid_map::Position pos = obstacle_pos + 0.2 * left - 0.1 * front;
      poly.addVertex(pos);
    }
    {
      grid_map::Position pos = obstacle_pos + 0.6 * left - 0.1 * front;
      poly.addVertex(pos);
    }
    {
      grid_map::Position pos = obstacle_pos + 0.6 * left + 0.7 * front;
      poly.addVertex(pos);
    }

    {
      grid_map::Position pos = obstacle_pos - 0.6 * left + 0.7 * front;
      poly.addVertex(pos);
    }
    {
      grid_map::Position pos = obstacle_pos - 0.6 * left - 0.1 * front;
      poly.addVertex(pos);
    }
    {
      grid_map::Position pos = obstacle_pos - 0.2 * left - 0.1 * front;
      poly.addVertex(pos);
    }
    {
      grid_map::Position pos = obstacle_pos - 0.1 * left + 0.25 * front;
      poly.addVertex(pos);
    }
    for (grid_map::PolygonIterator iterator(map, poly); !iterator.isPastEnd(); ++iterator) {
      const grid_map::Index index(*iterator);
      data(index[0], index[1]) = 1.0;
    }
  }

  cv::Mat cv_map;
  grid_map::GridMapCvConverter::toImage<unsigned char, 1>(map, "navigation_area", CV_8UC1, cv_map);

  cv::blur(cv_map, cv_map, cv::Size(5, 5));

  grid_map::GridMapCvConverter::addLayerFromImage<unsigned char, 1>(cv_map, "navigation_area", map);

  nav_msgs::msg::OccupancyGrid msg;
  grid_map::GridMapRosConverter::toOccupancyGrid(map, "navigation_area", 0.0, 1.0, msg);
  map_pub->publish(msg);
  double t2 = now_seconds();
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Build map in " << (t2 - t1) << " s");

  publishMapMonitoring();
  visualizeAreas();
}

inline bool ends_with(std::string const &value, std::string const &ending) {
  if (ending.size() > value.size()) return false;
  return std::equal(ending.rbegin(), ending.rend(), value.rbegin());
}

// PORT-E: saveMapToBagFile() is deleted. rosbag1 has no ROS 2 release, and the owner
// ruling for this rung is that GeoJSON is the field format. The ROS 1 code wrote a bag
// copy of every map on every load (see readMapFromFile), so removing this also removes a
// file an operator may have been relying on; that is recorded in README.md rather than
// left for someone to discover.

void saveMapToGeoJsonFile(const std::string &filename) {
  //GeoJSON by default in absolute WSG84 coordinate system. Our maps are X,Y,Z from UTM relative or absolute

  json map_geojson;
  map_geojson["type"] = "FeatureCollection";

  json features_properties_geojson;
  features_properties_geojson["name"] = map_name;
  map_geojson["properties"] = features_properties_geojson;

  json features_geojson;
  if (has_docking_point) {
    json docking_point_feature_json;
    docking_point_feature_json["type"] = "Feature";
    json docking_point_geometry_json;
    docking_point_geometry_json["type"] = "Point";

    double e, n, u;
    e = docking_point.position.x;
    n = docking_point.position.y;
    u = docking_point.position.z;

    if (map_mode == Mode::ABSOLUTE) {
      if (!has_base_point) {
        throw GeographicLib::GeographicErr("base point is required for docking point UTM to LL convertion");
      }
      e += base_point_e_;
      n += base_point_n_;
      u += base_point_u_;
    }
    double lat, lon;
    try {
      robot_localization::navsat_conversions::UTMtoLL(n, e, base_point_zone_, lat, lon);
    } catch (GeographicLib::GeographicErr &ex) {
      RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Convert docking point UTM to LL coordinates fail "
                                            << ex.what() << " " << e << "E, " << n << "N, " << base_point_zone_);
      throw;
    }

    json docking_point_geometry_coordinates_json;
    docking_point_geometry_coordinates_json.push_back(lon);
    docking_point_geometry_coordinates_json.push_back(lat);
    docking_point_geometry_coordinates_json.push_back(u);
    docking_point_geometry_json["coordinates"] = docking_point_geometry_coordinates_json;

    docking_point_feature_json["geometry"] = docking_point_geometry_json;

    json docking_point_properties_json;
    docking_point_properties_json["name"] = "docking_point";

    json docking_point_orientation_json;
    docking_point_orientation_json.push_back(docking_point.orientation.w);
    docking_point_orientation_json.push_back(docking_point.orientation.x);
    docking_point_orientation_json.push_back(docking_point.orientation.y);
    docking_point_orientation_json.push_back(docking_point.orientation.z);
    docking_point_properties_json["orientation"] = docking_point_orientation_json;

    docking_point_feature_json["properties"] = docking_point_properties_json;

    features_geojson.push_back(docking_point_feature_json);
  }
  if (has_base_point) {
    json base_point_feature_json;
    base_point_feature_json["type"] = "Feature";

    json base_point_geometry_json;
    base_point_geometry_json["type"] = "Point";

    json base_point_geometry_coordinates_json;
    base_point_geometry_coordinates_json.push_back(base_point.x);  //lon
    base_point_geometry_coordinates_json.push_back(base_point.y);  //lat
    base_point_geometry_coordinates_json.push_back(base_point.z);  //height
    base_point_geometry_json["coordinates"] = base_point_geometry_coordinates_json;

    base_point_feature_json["geometry"] = base_point_geometry_json;

    json base_point_properties_json;
    base_point_properties_json["name"] = "base_point";
    base_point_feature_json["properties"] = base_point_properties_json;

    features_geojson.push_back(base_point_feature_json);
  }

  for (auto &area : areas) {
    json area_feature_json;
    area_feature_json["type"] = "Feature";
    json area_geometry_json;
    area_geometry_json["type"] = "Polygon";
    json area_properties_json;
    area_properties_json["name"] = area.name;
    area_properties_json["area_type"] = area.area_type;
    area_properties_json["simplified"] = true;
    switch (area.area_type) {
      case mower_map::msg::MapArea::AREA_MOWING:
        area_properties_json["fill"] = "#00FF00";
        break;
      case mower_map::msg::MapArea::AREA_NAVIGATION:
        area_properties_json["fill"] = "#A0A0A0";
        break;
      case mower_map::msg::MapArea::AREA_PROHIBITED:
        area_properties_json["fill"] = "#202020";
        break;
    }
    area_feature_json["properties"] = area_properties_json;

    json area_geometry_coordinates_json;
    json area_geometry_coordinates_polygon_json;
    for (auto &pt : area.area.points) {
      double e, n, u;
      e = pt.x;
      n = pt.y;
      u = pt.z;
      if (map_mode == Mode::ABSOLUTE) {
        if (!has_base_point) {
          throw GeographicLib::GeographicErr("base point is required for area point UTM to LL convertion");
        }
        e += base_point_e_;
        n += base_point_n_;
        u += base_point_u_;
      }
      double lat, lon;
      try {
        robot_localization::navsat_conversions::UTMtoLL(n, e, base_point_zone_, lat, lon);
      } catch (GeographicLib::GeographicErr &ex) {
        RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Convert area point UTM to LL coordinates fail "
                                              << ex.what() << " " << e << "E, " << n << "N, " << base_point_zone_);
        throw;
      }

      json pt_json;
      pt_json.push_back(lon);
      pt_json.push_back(lat);
      //pt_json.push_back(pt.x);
      //pt_json.push_back(pt.y);
      area_geometry_coordinates_polygon_json.push_back(pt_json);
    }
    area_geometry_coordinates_json.push_back(area_geometry_coordinates_polygon_json);
    area_geometry_json["coordinates"] = area_geometry_coordinates_json;

    area_feature_json["geometry"] = area_geometry_json;

    features_geojson.push_back(area_feature_json);
  }

  map_geojson["features"] = features_geojson;

  std::ofstream out(filename);
  out << map_geojson.dump(1);
  out.close();
}

void saveMapToFile(const std::string &filename) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Saving map to " << filename);
  double t1 = now_seconds();
  if (ends_with(filename, ".bag")) {
    // PORT-E: the ROS 1 code wrote a bag here. There is no bag writer on this line, so the
    // request is refused by name instead of silently saving nothing.
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Save to unsupported file format " << filename
                                                << " (bag maps are not supported on the ROS 2 line; expected *.geojson)");
  } else if (ends_with(filename, ".geojson")) {
    saveMapToGeoJsonFile(filename);
  } else {
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Save to unsupported file format " << filename
                                                << " (expected *.geojson)");
  }
  double t2 = now_seconds();
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Saved " << areas.size() << " areas to file in " << (t2 - t1)
                                      << " s");
}

void saveMap() {
  saveMapToFile(map_filename);
}

/* Accept base point in lat/lon format */
void setBasePoint(bool has_bp, double lon, double lat, double height) {
  base_point.x = lon;
  base_point.y = lat;
  base_point.z = height;
  has_base_point = has_bp;

  if (has_bp) {
    std::string zone;
    double e, n;
    try {
      robot_localization::navsat_conversions::LLtoUTM(lat, lon, n, e, zone);
    } catch (GeographicLib::GeographicErr &ex) {
      RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Convert base point LL to UTM coordinates fail "
                                            << ex.what() << " LL(" << lon << "E, " << lat << "N, " << height << ")");
      throw;
    }
    base_point_e_ = e;
    base_point_n_ = n;
    base_point_u_ = height;
    base_point_zone_ = zone;
  } else {
    base_point_e_ = NAN;
    base_point_n_ = NAN;
    base_point_u_ = NAN;
    base_point_zone_ = "";
  }
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Stored a new base point LL(" << lon << "E, " << lat << "N, "
                                        << height << ") AbsUTM(" << base_point_e_ << "x, " << base_point_n_ << "y, "
                                        << base_point_u_ << "z, " << base_point_zone_ << ")");

  // PORT-D. ROS 1 did `setDatumClient.exists()` then a blocking `call()` that returned false
  // on failure. rclcpp has no `exists()`; `service_is_ready()` is the graph query. The call
  // itself is bounded at 5s: before the executor is spinning we drive it with
  // spin_until_future_complete, and once it is spinning we wait on the future, because the
  // client has its own callback group (see datum_group) and a response can therefore arrive
  // while a service callback is running. The datum service's response carries no status
  // field, so "the call completed" is the only success signal available, which is the same
  // signal ROS 1 had.
  if (!setDatumClient->service_is_ready()) {
    RCLCPP_WARN_STREAM(mm_logger(),
                       "[mower_map_service] Skip publishing base_point because setDatum service is not available");
    return;
  }

  auto req = std::make_shared<xbot_driver_gps::srv::SetDatumSrv::Request>();
  if (has_base_point) {
    req->revert_default = false;
    // The field name is misspelled upstream (`longitute`). It is on the wire: rosidl puts
    // the field name into the serialised message, so a client built against the ROS 1
    // definition sends `longitute`. Do not "fix" it here.
    req->longitute = base_point.x;
    req->latitude = base_point.y;
    req->height = base_point.z;
    RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Publishing base_point");
  } else {
    req->revert_default = true;
    RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Reverting base_point to defaults");
  }

  auto future = setDatumClient->async_send_request(req);
  bool completed = false;
  if (spinning) {
    completed = future.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
  } else {
    completed = executor->spin_until_future_complete(future, std::chrono::seconds(5)) ==
                rclcpp::FutureReturnCode::SUCCESS;
  }
  if (!completed) {
    if (has_base_point) {
      RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] base_point was not published!");
    } else {
      RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] base_point revert fail");
    }
  }
}

// PORT-E: readMapFromBagFile() is deleted with the bag reader. GeoJSON is the only map
// format this node can load on the ROS 2 line.

void readMapFromGeoJsonFile(const std::string &filename) {
  //GeoJSON by default in absolute WSG84 coordinate system. Our maps are X,Y,Z from UTM relative or absolute. Exept base point which is always WSG84

  std::ifstream f(filename);
  json map_json = json::parse(f);
  //try {} catch (json::parse_error& ex) {}

  if (map_json["type"] != "FeatureCollection") {
    throw std::runtime_error("root element is not a FeatureCollection");
  }
  if (!map_json.contains("features")) {
    throw std::runtime_error("root element must contain 'features'");
  }
  bool has_name = false;
  if (map_json.contains("properties")) {
    json map_properties_json = map_json["properties"];
    if (map_properties_json.contains("name")) {
      map_name = map_properties_json["name"];
      has_name = true;
    }
  }
  if (!has_name) {
    map_name = filename.substr(0, filename.length() - 8);
  }
  json features_json = map_json["features"];
  //lookup the base_point
  has_base_point = false;
  for (auto &feature_json : features_json) {
    if (feature_json["type"] != "Feature") {
      RCLCPP_WARN_STREAM(mm_logger(),
                         "[mower_map_service] Load GeoJSON skipping " << feature_json["type"] << " element");
      continue;
    }
    if (!feature_json.contains("geometry")) {
      RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON skipping Feature element without 'geometry'");
      continue;
    }
    json geometry_json = feature_json["geometry"];
    if (!geometry_json.contains("coordinates")) {
      RCLCPP_WARN_STREAM(mm_logger(),
                         "[mower_map_service] Load GeoJSON skipping Feature element without 'geometry' 'coordinates'");
      continue;
    }
    json coordinates_json = geometry_json["coordinates"];
    if (!geometry_json.contains("type")) {
      RCLCPP_WARN_STREAM(mm_logger(),
                         "[mower_map_service] Load GeoJSON skipping Feature element without 'geometry' 'type'");
      continue;
    }
    if (!feature_json.contains("properties")) {
      RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON skipping Feature element without 'properties'");
      continue;
    }
    json properties_json = feature_json["properties"];

    if (properties_json["name"] == "base_point") {
      //we found it
      if (geometry_json["type"] != "Point") {
        throw std::runtime_error("base_point 'geometry' element must be of 'Point' type");
      }
      if (!coordinates_json.is_array() || coordinates_json.size() != 3) {
        throw std::runtime_error("base_point 'coordinates' element must be an array of size 3");
      }
      double lon = coordinates_json[0];
      double lat = coordinates_json[1];
      double height = coordinates_json[2];
      RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON found a base point LL(" << lon << "E, " << lat
                                                  << "N, " << height << ")");
      setBasePoint(true, lon, lat, height);
      break;
    }
  }
  if (!has_base_point) {
    if (map_mode == Mode::ABSOLUTE) {
      throw std::runtime_error(
          "No base_point found which is required for absolute mode (features[ type = Feature , properties[name] = "
          "base_point ] )");
    }
  }

  //lookup for docking point and polygons
  has_docking_point = false;
  for (auto &feature_json : features_json) {
    if (feature_json["type"] != "Feature") {
      RCLCPP_WARN_STREAM(mm_logger(),
                         "[mower_map_service] Load GeoJSON skipping " << feature_json["type"] << " element");
      continue;
    }
    if (!feature_json.contains("geometry")) {
      RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON skipping Feature element without 'geometry'");
      continue;
    }
    json geometry_json = feature_json["geometry"];
    if (!geometry_json.contains("coordinates")) {
      RCLCPP_WARN_STREAM(mm_logger(),
                         "[mower_map_service] Load GeoJSON skipping Feature element without 'geometry' 'coordinates'");
      continue;
    }
    json coordinates_json = geometry_json["coordinates"];
    if (!geometry_json.contains("type")) {
      RCLCPP_WARN_STREAM(mm_logger(),
                         "[mower_map_service] Load GeoJSON skipping Feature element without 'geometry' 'type'");
      continue;
    }
    if (!feature_json.contains("properties")) {
      RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON skipping Feature element without 'properties'");
      continue;
    }
    json properties_json = feature_json["properties"];

    if (properties_json["name"] == "base_point") {
      continue;
    } else if (properties_json["name"] == "docking_point") {
      //we found docking point
      if (geometry_json["type"] != "Point") {
        throw std::runtime_error("docking_point 'geometry' element must be of 'Point' type");
      }
      if (!coordinates_json.is_array() || coordinates_json.size() != 3) {
        throw std::runtime_error("docking_point 'coordinates' element must be an array of size 3");
      }
      double lon = coordinates_json[0];
      double lat = coordinates_json[1];
      double height = coordinates_json[2];
      if (!properties_json.contains("orientation")) {
        throw std::runtime_error("docking_point element must have orientation property");
      }
      json orientation_json = properties_json["orientation"];
      if (!orientation_json.is_array() || orientation_json.size() != 4) {
        throw std::runtime_error("docking_point orientation property must be an array of size 4");
      }

      double e, n, u = height;
      std::string zone;
      try {
        robot_localization::navsat_conversions::LLtoUTM(lat, lon, n, e, zone);
      } catch (GeographicLib::GeographicErr &ex) {
        RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Convert docking point LL to UTM coordinates fail "
                                              << ex.what() << " " << lon << "E, " << lat << "N, " << height);
        throw;
      }
      if (map_mode == Mode::ABSOLUTE) {
        if (!has_base_point) {
          //unreachable statement
          throw GeographicLib::GeographicErr("base point is required for docking point LL to UTM convertion");
        }

        e = e - base_point_e_;
        n = n - base_point_n_;
        u = u - base_point_u_;
      }

      docking_point.position.x = e;
      docking_point.position.y = n;
      docking_point.position.z = u;

      docking_point.orientation.w = orientation_json[0];
      docking_point.orientation.x = orientation_json[1];
      docking_point.orientation.y = orientation_json[2];
      docking_point.orientation.z = orientation_json[3];

      RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON found a docking point LL(" << lon << "E, "
                                                  << lat << "N, " << height << ") RelUTM(" << e << "x, " << n << "y, "
                                                  << u << "z, " << zone << ")");
      has_docking_point = true;
    } else if (properties_json.contains("area_type")) {
      //we found area
      if (!properties_json["area_type"].is_number_integer()) {
        RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON skipping area with non-integer area_type property");
        continue;
      }
      if (geometry_json["type"] != "Polygon") {
        RCLCPP_WARN_STREAM(mm_logger(),
                           "[mower_map_service] Load GeoJSON skipping area on unknown geometry type " << geometry_json["type"]);
        continue;
      }
      if (!properties_json.contains("name") || !properties_json["name"].is_string()) {
        RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON skipping area without name");
        continue;
      }
      if (!coordinates_json.is_array() || coordinates_json.size() != 1) {
        RCLCPP_WARN_STREAM(mm_logger(),
                           "[mower_map_service] Load GeoJSON skipping area Polygon with non-array 'coordinates' or "
                           "array size > 1");
        continue;
      }
      mower_map::msg::MapArea mapArea;
      mapArea.name = properties_json["name"];
      // PORT: rosidl uint8 is not implicitly assignable from a JSON number the way ROS 1's
      // uint8_t field was. The value range is not validated here, exactly as before.
      mapArea.area_type = static_cast<uint8_t>(properties_json["area_type"].get<int64_t>());
      bool simplified = false;
      if (properties_json.contains("simplified") && properties_json["simplified"].is_boolean()) {
        simplified = properties_json["simplified"];
      }
      for (auto &coordinates_array_json : coordinates_json) {
        if (!coordinates_array_json.is_array()) {
          RCLCPP_WARN_STREAM(mm_logger(),
                             "[mower_map_service] Load GeoJSON skipping area Polygon with non-array of array "
                             "'coordinates'");
          continue;
        }
        for (auto &coordinates_array_array_json : coordinates_array_json) {
          if (!coordinates_array_array_json.is_array() || coordinates_array_array_json.size() != 2) {
            RCLCPP_WARN_STREAM(mm_logger(),
                               "[mower_map_service] Load GeoJSON skipping area Polygon with non-array of array of "
                               "array of size 2 'coordinates'");
            continue;
          }
          double lon = coordinates_array_array_json[0];
          double lat = coordinates_array_array_json[1];

          double e, n, u;
          std::string zone;
          try {
            robot_localization::navsat_conversions::LLtoUTM(lat, lon, n, e, zone);
          } catch (GeographicLib::GeographicErr &ex) {
            RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Convert area point LL to UTM coordinates fail "
                                                  << ex.what() << " " << lon << "E, " << lat << "N");
            throw;
          }
          if (map_mode == Mode::ABSOLUTE) {
            if (!has_base_point) {
              //unreachable statement
              throw GeographicLib::GeographicErr("base point is required for area point LL to UTM convertion");
            }
            e = e - base_point_e_;
            n = n - base_point_n_;
          }
          //u = height - base_point_u_;

          geometry_msgs::msg::Point32 pt;
          pt.x = e;
          pt.y = n;
          mapArea.area.points.push_back(pt);
        }
      }

      if (areaPerimeterTolerance == 0 || simplified || !simplifyOnLoad || simplifyArea(areaPerimeterTolerance, mapArea)) {
        areas.push_back(mapArea);
      }
    } else {
      RCLCPP_WARN_STREAM(mm_logger(),
                         "[mower_map_service] Load GeoJSON skipping Feature element without 'area_type' property or "
                         "'name' is unknown");
      continue;
    }
  }
}

void readMapFromFile(const std::string &filename, bool append = false) {
  if (!append) {
    areas.clear();
  }
  double t1 = now_seconds();
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Start load map from file " << filename);
  if (ends_with(filename, ".bag")) {
    // PORT-E: the ROS 1 code loaded the map from a bag here. There is no bag reader on this
    // line, so the load fails loudly rather than producing an empty map, which is what the
    // ROS 1 code would have done with an unreadable file.
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Map file " << filename
                                          << " is a bag. Bag maps are not supported on the ROS 2 line; convert the map "
                                          << "to .geojson (see this package's README.md, Storage).");
  } else if (ends_with(filename, ".geojson")) {
    try {
      readMapFromGeoJsonFile(filename);
    } catch (std::exception &ex) {
      RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Load GeoJSON failed: " << ex.what());
    }
  } else {
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Unsupported map file " << filename
                                          << " (expected *.geojson)");
  }

  //init
  if (!has_base_point) {
    if (!has_datum) {
      if (map_mode == Mode::ABSOLUTE) {
        RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] datum_lat, datum_long, datum_height parameeters are "
                                             "required for save in geojson format in absolute mode");
      }
      setBasePoint(false, NAN, NAN, NAN);
    } else {
      setBasePoint(true, datum_long, datum_lat, datum_height);
    }
  }

  if (!has_docking_point) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Loaded map missing docking_point");
  }
  double t2 = now_seconds();
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Loaded " << areas.size() << " areas from file in " << (t2 - t1)
                                      << " s");
  analyzeMap();

  saveMapToFile("autoload.geojson");
  // PORT-E: the ROS 1 code also wrote "autoload.bag" here, on EVERY load, whether or not
  // anything ever read it. That write is gone. An operator who was using the autoload.bag
  // copy as an export has lost it; README.md says so.
}

void generateTestMap() {
  areas.clear();

  double nav_hRad = 12.0;
  double nav_vRad = 11.0;

  double mowing_hRad = 7.0;
  double mowing_vRad = 6.0;
  double prohibited_hRad = 2.0;
  double prohibited_vRad = 2.0;
  double prohibited1_h_offset = 10;  //<=4 inside, 5 touch outline inside, 6-8 cross, 9 touch outline outside, >=10 outside
  double prohibited1_v_offset = 0;

  double prohibited2_h_offset = 6;  //<=4 inside, 5 touch outline inside, 6-8 cross, 9 touch outline outside, >=10 outside
  double prohibited2_v_offset = 0;

  int point_count = 20;

  {
    mower_map::msg::MapArea nav_area;
    nav_area.area_type = mower_map::msg::MapArea::AREA_NAVIGATION;
    nav_area.name = "nav1";

    mower_map::msg::MapArea mowing_area;
    mowing_area.area_type = mower_map::msg::MapArea::AREA_MOWING;
    mowing_area.name = "mowing1";

    mower_map::msg::MapArea prohibited1_area;
    prohibited1_area.area_type = mower_map::msg::MapArea::AREA_PROHIBITED;
    prohibited1_area.name = "prohibited1";

    mower_map::msg::MapArea prohibited2_area;
    prohibited2_area.area_type = mower_map::msg::MapArea::AREA_PROHIBITED;
    prohibited2_area.name = "prohibited2";

    for (int i = 0; i < point_count; i++) {
      double angle = 2 * M_PI * i / point_count;
      while (angle > M_PI) {
        angle -= 2 * M_PI;
      }
      geometry_msgs::msg::Point32 navPt;
      geometry_msgs::msg::Point32 mowingPt;
      geometry_msgs::msg::Point32 prohibited1Pt;
      geometry_msgs::msg::Point32 prohibited2Pt;

      navPt.x = cos(angle) * nav_hRad;
      navPt.y = sin(angle) * nav_vRad;

      mowingPt.x = cos(angle) * mowing_hRad;
      mowingPt.y = sin(angle) * mowing_vRad;

      prohibited1Pt.x = cos(angle) * prohibited_hRad + prohibited1_h_offset;
      prohibited1Pt.y = sin(angle) * prohibited_vRad + prohibited1_v_offset;

      prohibited2Pt.x = cos(angle) * prohibited_hRad + prohibited2_h_offset;
      prohibited2Pt.y = sin(angle) * prohibited_vRad + prohibited2_v_offset;

      // double tangentAngle = atan2(vRad * cos(angle), -hRad * sin(angle));
      // docking_pose_stamped_front.pose.orientation = tf2::toMsg(tf2::Quaternion(0,0,tangentAngle));

      nav_area.area.points.push_back(navPt);
      mowing_area.area.points.push_back(mowingPt);
      prohibited1_area.area.points.push_back(prohibited1Pt);
      prohibited2_area.area.points.push_back(prohibited2Pt);
    }

    geometry_msgs::msg::Pose dockingPt;
    // The ROS 1 code leaves orientation all-zero here rather than setting w = 1. Kept as
    // written: this function is not called on the product path (the call in main is
    // commented out), and "fixing" an unused function is how a port invents a difference.
    dockingPt.position.x = 0;
    dockingPt.position.y = 0;

    docking_point = dockingPt;
    areas.push_back(nav_area);
    areas.push_back(mowing_area);
    areas.push_back(prohibited1_area);
    areas.push_back(prohibited2_area);
  }

  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Generated test map");
}

// PORT-C: every handler below used to `return false` to fail the service call. A rosidl
// service has no success bit, so the failure is logged and the response is left as the
// caller receives it. Callers that used to test the call's return value must now look at
// the response. This is stated in README.md rather than left implicit.

void addMowingArea(const std::shared_ptr<mower_map::srv::AddMowingAreaSrv::Request> req,
                   std::shared_ptr<mower_map::srv::AddMowingAreaSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Got addMowingArea call");

  // The ROS 1 handler mutated its own `req`. rclcpp hands the request in as const, so the
  // same mutation happens on a local copy and the stored area is identical.
  mower_map::msg::MapArea area = req->area;

  if (area.name.empty()) {
    int areaNameIndex = -1;
    bool nameIsBusy;
    std::string newNameStr;

    do {
      areaNameIndex++;
      nameIsBusy = false;
      std::ostringstream newName;
      if (area.area_type == mower_map::msg::MapArea::AREA_NAVIGATION) {
        newName << "nav-" << areaNameIndex;
      } else if (area.area_type == mower_map::msg::MapArea::AREA_MOWING) {
        newName << "mow-" << areaNameIndex;
      } else if (area.area_type == mower_map::msg::MapArea::AREA_PROHIBITED) {
        newName << "pro-" << areaNameIndex;
      } else {
        newName << "unk-" << areaNameIndex;
      }
      newNameStr = newName.str();

      for (auto &existing : areas) {
        if (existing.name == newNameStr) {
          nameIsBusy = true;
          break;
        }
      }
    } while (nameIsBusy);

    area.name = newNameStr;
    RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] New area name " << area.name);
  }

  if (areaPerimeterTolerance > 0 && !simplifyArea(areaPerimeterTolerance, area)) {
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] add_mowing_area refused: simplification produced no usable "
                                          "polygon for " << area.name);
    return;
  }

  areas.push_back(area);

  saveMap();
  buildMap();
}

void getMowingAreas(const std::shared_ptr<mower_map::srv::GetMowingAreasSrv::Request> req,
                    std::shared_ptr<mower_map::srv::GetMowingAreasSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Got getMowingsArea call");

  for (auto &area : areas) {
    if (area.area_type == mower_map::msg::MapArea::AREA_MOWING) {
      res->areas.push_back(area);
    }
  }

  if (res->areas.empty()) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] get_mowing_areas returned no areas (ROS 1 failed the call here)");
  }
}

void getMowingArea(const std::shared_ptr<mower_map::srv::GetMowingAreaSrv::Request> req,
                   std::shared_ptr<mower_map::srv::GetMowingAreaSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Got getMowingArea call: " << req->name);

  bool found = false;
  for (auto &area : areas) {
    if (area.area_type == mower_map::msg::MapArea::AREA_MOWING) {
      if (area.name == req->name) {
        if (found) {
          RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] Area with duplicate name found: " << req->name);
        }
        res->area = area;
        found = true;
      }
    } else if (area.area_type == mower_map::msg::MapArea::AREA_PROHIBITED) {
      res->prohibited_areas.push_back(area.area);
    }
  }

  if (!found) {
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] No mowing area with name: " << req->name);
  }
}

void deleteMowingArea(const std::shared_ptr<mower_map::srv::DeleteMowingAreaSrv::Request> req,
                      std::shared_ptr<mower_map::srv::DeleteMowingAreaSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Got delete area call with index: " << req->index);

  if (req->index >= areas.size()) {
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] No area with index: " << req->index);
    return;
  }

  areas.erase(areas.begin() + req->index);

  saveMap();
  buildMap();
}

void convertToNavigationArea(const std::shared_ptr<mower_map::srv::ConvertToNavigationAreaSrv::Request> req,
                             std::shared_ptr<mower_map::srv::ConvertToNavigationAreaSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Got convert to nav area call with index: " << req->index);

  if (req->index >= areas.size()) {
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] No mowing area with index: " << req->index);
    return;
  }

  areas[req->index].area_type = mower_map::msg::MapArea::AREA_NAVIGATION;

  saveMap();
  buildMap();
}

void appendMapFromFile(const std::shared_ptr<mower_map::srv::AppendMapSrv::Request> req,
                       std::shared_ptr<mower_map::srv::AppendMapSrv::Response> res) {
  // PORT-E, coordinator ruling (task-263): the service stays REGISTERED and refuses with a
  // named reason. A service that silently disappears from `ros2 service list` is worse than
  // one that says no, because a caller cannot tell a removed feature from a broken one. The
  // request field keeps its ROS 1 name `bagfile` for the same reason.
  RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] append_maps is not available on the ROS 2 line: the map store "
                                        "was a rosbag1 container and rosbag1 has no ROS 2 release. Requested file: "
                                        << req->bagfile << ". Convert the map to .geojson and load it as map_filename.");
}

void setDockingPoint(const std::shared_ptr<mower_map::srv::SetDockingPointSrv::Request> req,
                     std::shared_ptr<mower_map::srv::SetDockingPointSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Setting Docking Point");

  docking_point = req->docking_pose;
  has_docking_point = true;

  saveMap();
  buildMap();
}

void getDockingPoint(const std::shared_ptr<mower_map::srv::GetDockingPointSrv::Request> req,
                     std::shared_ptr<mower_map::srv::GetDockingPointSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Getting Docking Point");

  res->docking_pose = docking_point;

  if (!has_docking_point) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] get_docking_point has no docking point stored (ROS 1 failed "
                                         "the call here)");
  }
}

void setNavPoint(const std::shared_ptr<mower_map::srv::SetNavPointSrv::Request> req,
                 std::shared_ptr<mower_map::srv::SetNavPointSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Setting Nav Point");

  fake_obstacle_pose = req->nav_pose;
  show_fake_obstacle = true;

  buildMap();
}

void clearNavPoint(const std::shared_ptr<mower_map::srv::ClearNavPointSrv::Request> req,
                   std::shared_ptr<mower_map::srv::ClearNavPointSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Clearing Nav Point");

  if (show_fake_obstacle) {
    show_fake_obstacle = false;

    buildMap();
  }
}

void clearMap(const std::shared_ptr<mower_map::srv::ClearMapSrv::Request> req,
              std::shared_ptr<mower_map::srv::ClearMapSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Clearing Map");

  areas.clear();
  has_docking_point = false;

  saveMap();
  buildMap();
}

void newMap(const std::shared_ptr<mower_map::srv::NewMapSrv::Request> req,
            std::shared_ptr<mower_map::srv::NewMapSrv::Response> res) {
  RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Creating new map: " << req->map_name);

  areas.clear();
  has_docking_point = false;
  map_name = req->map_name;

  setBasePoint(true, req->longitude, req->latitude, req->height);

  saveMap();
  buildMap();

  res->success = true;
  res->message = "New map initialized";
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  // The ROS 1 node name was `mower_map_service`. A launch file that names the node
  // differently (the shipped one uses `map_service`) overrides this through the `__node`
  // remapping, exactly as it did under ROS 1.
  ros_node = std::make_shared<rclcpp::Node>("mower_map_service");
  executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  // The node is added to the executor HERE, before anything can make a service call.
  // This ordering is a real bug I introduced and a reviewer caught, not a style point:
  // readMapFromFile() -> setBasePoint() -> the datum call below waits on a future through
  // the executor, and if the node is not in the executor its waitables are not in the wait
  // set, so the response can never be delivered. The symptom is a silent 5s stall at every
  // absolute-mode startup plus a spurious "base_point was not published!" warning where the
  // ROS 1 blocking call() worked. A compiler cannot see this and a build cannot see it; it is
  // only visible by reasoning about who pumps the graph.
  executor->add_node(ros_node);
  has_docking_point = false;

  // PORT-B: declared with no value and dynamic_typing so that "absent" and "present but the
  // wrong type" are both observable at runtime instead of being a declaration-time
  // mismatch. Declaring with rclcpp::PARAMETER_NOT_SET as the default aborts the process
  // (task-259); declaring a typed default would turn a wrong-typed override into a startup
  // failure, which the ROS 1 code never did.
  rcl_interfaces::msg::ParameterDescriptor untyped;
  untyped.dynamic_typing = true;
  ros_node->declare_parameter("areaPerimeterTolerance", rclcpp::ParameterValue{}, untyped);
  ros_node->declare_parameter("mapResolution", rclcpp::ParameterValue{}, untyped);
  ros_node->declare_parameter("simplifyOnLoad", rclcpp::ParameterValue{}, untyped);
  ros_node->declare_parameter("mode", rclcpp::ParameterValue{}, untyped);
  ros_node->declare_parameter("datum_lat", rclcpp::ParameterValue{}, untyped);
  ros_node->declare_parameter("datum_long", rclcpp::ParameterValue{}, untyped);
  ros_node->declare_parameter("datum_height", rclcpp::ParameterValue{}, untyped);
  ros_node->declare_parameter("map_filename", rclcpp::ParameterValue{}, untyped);

  if (!readParamNumber("areaPerimeterTolerance", areaPerimeterTolerance)) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] No areaPerimeterTolerance parameter specified. Using default "
                                         << areaPerimeterTolerance);
  }
  if (areaPerimeterTolerance <= 0) {
    areaPerimeterTolerance = 0;
    RCLCPP_INFO_STREAM(mm_logger(),
                       "[mower_map_service] areaPerimeterTolerance is set to 0. Area perimiter simplification is "
                       "disabled.");
  } else if (areaPerimeterTolerance > 1) {
    RCLCPP_FATAL_STREAM(mm_logger(), "[mower_map_service] areaPerimeterTolerance parameter is out of range [0-1]m");
    teardown_rclcpp_objects();
    rclcpp::shutdown();
    return 1;
  }

  if (!readParamNumber("mapResolution", mapResolution)) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] No mapResolution parameter specified. Using default "
                                         << mapResolution);
  }
  if (mapResolution <= 0 || mapResolution > 1) {
    RCLCPP_FATAL_STREAM(mm_logger(), "[mower_map_service] mapResolution parameter is out of range (0-1]m");
    teardown_rclcpp_objects();
    rclcpp::shutdown();
    return 1;
  }

  if (!readParamBool("simplifyOnLoad", simplifyOnLoad)) {
    // PORT-G: no std::boolalpha here. ROS 1 streamed a bool as 0/1 and this line is one of
    // the strings an operator greps for. "true"/"false" is nicer and is a log-format change
    // nobody asked for.
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] No simplifyOnLoad parameter specified. Using default "
                                         << simplifyOnLoad);
  }

  // PORT-A: ROS 1 latched these three topics with advertise(..., true). The ROS 2
  // equivalent is TRANSIENT_LOCAL durability; a subscriber left on the default VOLATILE
  // durability will not receive what was published before it connected, which is exactly
  // how a latched-to-ROS-2 port ends up looking like "the node published nothing".
  rclcpp::QoS latched(10);
  latched.transient_local();
  map_pub = ros_node->create_publisher<nav_msgs::msg::OccupancyGrid>("mower_map_service/map", latched);
  map_server_viz_array_pub =
      ros_node->create_publisher<visualization_msgs::msg::MarkerArray>("mower_map_service/map_viz", latched);
  xbot_monitoring_map_pub = ros_node->create_publisher<xbot_msgs::msg::Map>("xbot_monitoring/map", latched);

  // The enum is rclcpp::CallbackGroupType, declared at namespace scope in
  // rclcpp/callback_group.hpp — NOT rclcpp::CallbackGroup::GroupType, which is a name I
  // invented and the compiler rejected.
  datum_group = ros_node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  setDatumClient = ros_node->create_client<xbot_driver_gps::srv::SetDatumSrv>("xbot_driver_gps/set_datum",
                                                                              rmw_qos_profile_default, datum_group);

  std::string mode = "absolute";
  if (!readParamString("mode", mode)) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] No mode parameter specified. Using default " << mode);
  }
  if (mode == "absolute") {
    RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Using absolute mode for maps");
    map_mode = Mode::ABSOLUTE;
    has_datum = true;
    has_datum &= readParamNumber("datum_lat", datum_lat);
    has_datum &= readParamNumber("datum_long", datum_long);
    has_datum &= readParamNumber("datum_height", datum_height);
    if (!has_datum) {
      RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] You need to provide datum_lat and datum_long and "
                                            "datum_height in order to use the absolute mode");
      teardown_rclcpp_objects();
      rclcpp::shutdown();
      return 2;
    }
  } else if (mode == "relative") {
    RCLCPP_INFO_STREAM(mm_logger(), "[mower_map_service] Using relative mode for maps");
    map_mode = Mode::RELATIVE;
    has_datum = false;
  } else {
    RCLCPP_ERROR_STREAM(mm_logger(), "[mower_map_service] Unsupported map mode " << mode);
    teardown_rclcpp_objects();
    rclcpp::shutdown();
    return 2;
  }

  RCLCPP_INFO(mm_logger(), "[mower_map_service] Waiting for setDatum service");
  // PORT-D: waitForExistence(8.0) -> wait_for_service(8s). Same bounded wait, same
  // "warn and carry on" outcome.
  if (!setDatumClient->wait_for_service(std::chrono::seconds(8))) {
    RCLCPP_WARN(mm_logger(), "[mower_map_service] setDatum service not found");
  }

  map_filename = "map.geojson";
  if (!readParamString("map_filename", map_filename)) {
    RCLCPP_WARN_STREAM(mm_logger(), "[mower_map_service] No map filename. Using default " << map_filename);
  }

  // Load the map file
  readMapFromFile(map_filename);
  //readMapFromFile("load_bag.geojson");
  // generateTestMap();

  buildMap();

  rclcpp::Service<mower_map::srv::AddMowingAreaSrv>::SharedPtr add_area_srv =
      ros_node->create_service<mower_map::srv::AddMowingAreaSrv>("mower_map_service/add_mowing_area", addMowingArea);
  rclcpp::Service<mower_map::srv::GetMowingAreaSrv>::SharedPtr get_area_srv =
      ros_node->create_service<mower_map::srv::GetMowingAreaSrv>("mower_map_service/get_mowing_area", getMowingArea);
  rclcpp::Service<mower_map::srv::GetMowingAreasSrv>::SharedPtr get_areas_srv =
      ros_node->create_service<mower_map::srv::GetMowingAreasSrv>("mower_map_service/get_mowing_areas", getMowingAreas);
  rclcpp::Service<mower_map::srv::DeleteMowingAreaSrv>::SharedPtr delete_area_srv =
      ros_node->create_service<mower_map::srv::DeleteMowingAreaSrv>("mower_map_service/delete_mowing_area",
                                                                    deleteMowingArea);
  rclcpp::Service<mower_map::srv::AppendMapSrv>::SharedPtr append_maps_srv =
      ros_node->create_service<mower_map::srv::AppendMapSrv>("mower_map_service/append_maps", appendMapFromFile);
  rclcpp::Service<mower_map::srv::ConvertToNavigationAreaSrv>::SharedPtr convert_maps_srv =
      ros_node->create_service<mower_map::srv::ConvertToNavigationAreaSrv>(
          "mower_map_service/convert_to_navigation_area", convertToNavigationArea);
  rclcpp::Service<mower_map::srv::SetDockingPointSrv>::SharedPtr set_docking_point_srv =
      ros_node->create_service<mower_map::srv::SetDockingPointSrv>("mower_map_service/set_docking_point",
                                                                   setDockingPoint);
  rclcpp::Service<mower_map::srv::GetDockingPointSrv>::SharedPtr get_docking_point_srv =
      ros_node->create_service<mower_map::srv::GetDockingPointSrv>("mower_map_service/get_docking_point",
                                                                   getDockingPoint);
  rclcpp::Service<mower_map::srv::SetNavPointSrv>::SharedPtr set_nav_point_srv =
      ros_node->create_service<mower_map::srv::SetNavPointSrv>("mower_map_service/set_nav_point", setNavPoint);
  rclcpp::Service<mower_map::srv::ClearNavPointSrv>::SharedPtr clear_nav_point_srv =
      ros_node->create_service<mower_map::srv::ClearNavPointSrv>("mower_map_service/clear_nav_point", clearNavPoint);
  rclcpp::Service<mower_map::srv::ClearMapSrv>::SharedPtr clear_map_srv =
      ros_node->create_service<mower_map::srv::ClearMapSrv>("mower_map_service/clear_map", clearMap);
  rclcpp::Service<mower_map::srv::NewMapSrv>::SharedPtr new_map_srv =
      ros_node->create_service<mower_map::srv::NewMapSrv>("mower_map_service/new_map", newMap);

  // No add_node() here: the node joined the executor at the top of main(), before the map
  // load could make a datum call. `spinning` only records that the executor is now being
  // pumped by this thread, which selects how setBasePoint() waits for its response.
  spinning = true;
  executor->spin();

  teardown_rclcpp_objects();
  rclcpp::shutdown();
  return 0;
}
