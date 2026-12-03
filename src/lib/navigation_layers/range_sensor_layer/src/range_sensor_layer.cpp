// Copyright 2018 David V. Lu!!
//
// ROS 2 / nav2 1.3.14 port of the fork's range sensor layer (task-193, plan §12.6
// proposal f). The sensor model and every field-incident fix in it are carried over
// unchanged from the ROS 1 source; what changed is the host it plugs into:
//
//   costmap_2d::CostmapLayer            -> nav2_costmap_2d::CostmapLayer
//   dynamic_reconfigure server + .cfg   -> declareParameter + node->get_parameter (§4b)
//   ros::NodeHandle / ros::Time         -> the Layer base's node_ / clock_ / logger_
//   sensor_msgs/Range                   -> sensor_msgs::msg::Range
//   PLUGINLIB base costmap_2d::Layer    -> nav2_costmap_2d::Layer
//
// The last line is the one that made this package unloadable before the port: the
// in-tree costmap_plugins.xml declared base_class_type="costmap_2d::Layer", so nav2's
// class loader never saw the class even if the package built (plan §11.4's correction,
// measured at task/181 @ 6af20c3 as `the class … with base class type
// nav2_costmap_2d::Layer does not exist`). There is no compatibility shim and no
// preprocessor conditional here: this branch is ROS 2 only (TEAM.md §7.1.1).

#include <range_sensor_layer/range_sensor_layer.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <list>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <angles/angles.h>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(range_sensor_layer::RangeSensorLayer, nav2_costmap_2d::Layer)

using nav2_costmap_2d::NO_INFORMATION;

namespace range_sensor_layer
{

RangeSensorLayer::RangeSensorLayer() = default;

RangeSensorLayer::~RangeSensorLayer() = default;

bool RangeSensorLayer::isClearable()
{
  return true;
}

void RangeSensorLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  current_ = true;
  was_reset_ = false;
  buffered_readings_ = 0;
  last_reading_time_ = clock_->now();
  default_value_ = to_cost(0.5);

  matchSize();
  resetRange();

  // Every parameter below is the successor of a ROS 1 parameter with the SAME NAME: the
  // 14 from cfg/RangeSensorLayer.cfg (which stays in the tree as the record of the
  // parameter set — dynamic_reconfigure has no Jazzy release, plan §4b) plus the five
  // the layer used to read with a bare nh.param(). The tuned values recorded in the
  // .cfg comments travel here as DECLARED DEFAULTS, not as yaml overrides (plan §11.4),
  // so the 2026-09-05/06 sweep tuning survives the move.
  declarePlain(node, "enabled", true, "Whether to apply this plugin or not");
  node->get_parameter(name_ + "." + "enabled", enabled_);

  declareBounded(node, "phi", 1.2, 0.0, 10.0, "Phi value (sensor 50% trust zone), m");
  node->get_parameter(name_ + "." + "phi", phi_v_);

  declareBounded(
    node, "gamma_exp", 2.0, 0.1, 10.0,
    "Gamma exponent for MARKING (obstacle band + ramp): weight = 1-(theta/max_angle)^exp. "
    "2=stock, center-peaked (trust boresight, less on angles)");
  node->get_parameter(name_ + "." + "gamma_exp", gamma_exp_);

  declareBounded(
    node, "gamma_exp_clear", 2.5, 0.1, 10.0,
    "Gamma exponent for CLEARING (free space ahead of reading): lower = flatter, so "
    "blind/between-sensors cells at the cone edge are actually cleared instead of "
    "lingering until pixel_decay. 2.5 = tuned default (2026-09-06 sweep on real US geometry)");
  node->get_parameter(name_ + "." + "gamma_exp_clear", gamma_exp_clear_);

  declareBounded(
    node, "delta_slope", 2.0, 0.1, 50.0,
    "Delta tanh slope: near/far transition sharpness around phi (stock=2)");
  node->get_parameter(name_ + "." + "delta_slope", delta_slope_);

  declareBounded(
    node, "inflate_cone", 1.0, 0.0, 1.0,
    "Inflate the triangular area covered by the sensor (percentage)");
  node->get_parameter(name_ + "." + "inflate_cone", inflate_cone_);

  // No range descriptor: the .cfg declared a half-open range [0, -) and a single
  // FloatingPointRange cannot express an open upper bound without inventing one.
  declarePlain(
    node, "no_readings_timeout", 0.0,
    "Warn and stop treating the layer as current after this many seconds with no readings "
    "(0 = never). .cfg range: [0, -)");
  node->get_parameter(name_ + "." + "no_readings_timeout", no_readings_timeout_);

  declareBounded(
    node, "clear_threshold", 0.2, 0.0, 1.0,
    "Probability below which cells are marked as free");
  node->get_parameter(name_ + "." + "clear_threshold", clear_threshold_);

  declareBounded(
    node, "mark_threshold", 0.8, 0.0, 1.0,
    "Probability above which cells are marked as occupied");
  node->get_parameter(name_ + "." + "mark_threshold", mark_threshold_);

  declareBounded(
    node, "min_obstacle_thickness", 0.1, 0.0, 1.0,
    "Minimum obstacle thickness, m");
  double min_obstacle_thickness = 0.1;
  node->get_parameter(name_ + "." + "min_obstacle_thickness", min_obstacle_thickness);
  // The ROS 1 reconfigureCB floored the thickness at the costmap resolution; the floor
  // is applied here because there is no reconfigure callback any more.
  min_obstacle_thickness_ = std::max(min_obstacle_thickness, resolution_);

  declareBounded(
    node, "obstacle_center_offset", 0.0, -0.5, 0.5,
    "Obstacle band center offset, as a fraction of the full thickness");
  node->get_parameter(name_ + "." + "obstacle_center_offset", obstacle_center_offset_);

  declarePlain(
    node, "clear_on_max_reading", false,
    "Clear the sensor cone when the reading is at or beyond max_range");
  node->get_parameter(name_ + "." + "clear_on_max_reading", clear_on_max_reading_);

  declarePlain(
    node, "use_decay", false,
    "Free marked cells pixel_decay seconds after the reading recedes");
  node->get_parameter(name_ + "." + "use_decay", use_decay_);

  declareBounded(node, "pixel_decay", 10.0, 0.0, 256.0, "Pixel decay, sec");
  node->get_parameter(name_ + "." + "pixel_decay", pixel_decay_);

  // --- the five that were bare nh.param() reads in the ROS 1 layer -----------------
  // `ns` is GONE, and that is a deliberate removal, not an oversight: it was a ROS 1
  // topic-namespace prefix hack. ROS 2 composes and remaps names at the node, and the
  // live configs (params/uss_costmap_params.yaml, params/costmap_common_params.yaml)
  // already give absolute topic names, so nothing in this tree used `ns`.

  declarePlain(
    node, "debug_publisher", false,
    "Publish this layer's own grid on <layer>/costmap for diagnostics");
  node->get_parameter(name_ + "." + "debug_publisher", debug_publisher_);

  declarePlain(
    node, "allow_clearing", false,
    "Let this layer lower master cells (authoritative merge). Required when it is the "
    "sole layer of its costmap (uss_costmap); keep false in a shared costmap so US clear "
    "cones cannot erase static/contact obstacles.");
  node->get_parameter(name_ + "." + "allow_clearing", allow_clearing_);

  // `transform_tolerance_` (with the trailing underscore, under the layer namespace) was
  // the ROS 1 name. nav2's own layers read the COSTMAP-level `transform_tolerance`,
  // which Costmap2DROS declares itself; reading the same name is what keeps one knob
  // one knob. Nothing in this tree set the old name, so nothing breaks. Declared here
  // only as a fallback for a host that does not declare it.
  double transform_tolerance_seconds = 0.3;
  nav2_util::declare_parameter_if_not_declared(
    node, "transform_tolerance", rclcpp::ParameterValue(0.3));
  node->get_parameter("transform_tolerance", transform_tolerance_seconds);
  transform_tolerance_ = tf2::durationFromSec(transform_tolerance_seconds);

  // Default topic name list: one topic, /sonar — the ROS 1 default, kept.
  std::vector<std::string> topic_names{"/sonar"};
  declarePlain(
    node, "topics", topic_names,
    "sensor_msgs/msg/Range topics to subscribe to");
  node->get_parameter(name_ + "." + "topics", topic_names);

  InputSensorType input_sensor_type = InputSensorType::ALL;
  std::string sensor_type_name;
  declarePlain(
    node, "input_sensor_type", std::string("ALL"),
    "Which range-sensor form the incoming messages take: VARIABLE, FIXED or ALL");
  node->get_parameter(name_ + "." + "input_sensor_type", sensor_type_name);

  std::transform(sensor_type_name.begin(), sensor_type_name.end(), sensor_type_name.begin(), ::toupper);
  RCLCPP_INFO(logger_, "%s: %s as input_sensor_type given", name_.c_str(), sensor_type_name.c_str());

  if (sensor_type_name == "VARIABLE") {
    input_sensor_type = InputSensorType::VARIABLE;
  } else if (sensor_type_name == "FIXED") {
    input_sensor_type = InputSensorType::FIXED;
  } else if (sensor_type_name == "ALL") {
    input_sensor_type = InputSensorType::ALL;
  } else {
    RCLCPP_ERROR(
      logger_, "%s: Invalid input sensor type: %s", name_.c_str(), sensor_type_name.c_str());
  }

  if (topic_names.empty()) {
    // Kept as a warning rather than fatal, as in the ROS 1 layer: an empty list is a
    // legal way to park the layer.
    RCLCPP_WARN(
      logger_, "Empty topic names list: range sensor layer will have no effect on costmap");
  }

  // Traverse the topic names list subscribing to all of them with the same callback method
  for (auto & topic_name : topic_names) {
    if (input_sensor_type == InputSensorType::VARIABLE) {
      processRangeMessageFunc_ = std::bind(
        &RangeSensorLayer::processVariableRangeMsg, this, std::placeholders::_1);
    } else if (input_sensor_type == InputSensorType::FIXED) {
      processRangeMessageFunc_ = std::bind(
        &RangeSensorLayer::processFixedRangeMsg, this, std::placeholders::_1);
    } else if (input_sensor_type == InputSensorType::ALL) {
      processRangeMessageFunc_ = std::bind(
        &RangeSensorLayer::processRangeMsg, this, std::placeholders::_1);
    } else {
      RCLCPP_ERROR(
        logger_,
        "%s: Invalid input sensor type: %s. Did you make a new type and forgot to choose "
        "the subscriber for it?",
        name_.c_str(), sensor_type_name.c_str());
    }

    range_subs_.push_back(
      node->create_subscription<sensor_msgs::msg::Range>(
        topic_name, rclcpp::SensorDataQoS(),
        std::bind(
          &RangeSensorLayer::bufferIncomingRangeMsg, this, std::placeholders::_1)));

    RCLCPP_INFO(logger_, "subscribed to topic %s", range_subs_.back()->get_topic_name());
  }

  global_frame_ = layered_costmap_->getGlobalFrameID();

  if (debug_publisher_) {
    // Same topic the ROS 1 layer used: its NodeHandle was `~/<name_>` and the topic was
    // "costmap", i.e. <node>/<name_>/costmap. ROS 2 has no per-layer NodeHandle, so the
    // layer name is spelled into the topic explicitly to keep the name identical.
    debug_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
      name_ + "/costmap", rclcpp::SystemDefaultsQoS());
  }
}


void RangeSensorLayer::publishDebugCostmap()
{
  if (!debug_pub_) {
    return;
  }

  nav_msgs::msg::OccupancyGrid msg;
  msg.header.frame_id = global_frame_;
  msg.header.stamp = clock_->now();
  msg.info.resolution = resolution_;
  msg.info.width = size_x_;
  msg.info.height = size_y_;
  msg.info.origin.position.x = origin_x_;
  msg.info.origin.position.y = origin_y_;
  msg.info.origin.orientation.w = 1.0;

  msg.data.resize(static_cast<size_t>(size_x_) * static_cast<size_t>(size_y_));
  for (unsigned int i = 0; i < size_x_ * size_y_; i++) {
    const unsigned char cost = costmap_[i];
    if (cost == nav2_costmap_2d::NO_INFORMATION) {
      msg.data[i] = -1;
    } else if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
      msg.data[i] = 100;
    } else {
      msg.data[i] = static_cast<int8_t>(cost);
    }
  }

  debug_pub_->publish(msg);
}


double RangeSensorLayer::gamma(double theta, double exp)
{
  if (fabs(theta) > max_angle_) {
    return 0.0;
  } else {
    // exp=2 (stock) is zero at the cone edge; a lower exponent keeps the
    // weight meaningful near the edge. fabs matters: theta is signed here,
    // and pow(negative, non-integer) is NaN (odd integer exponents return
    // a negative base -> gamma > 1 -> lambda_clear > 1 -> NEGATIVE "clear"
    // sensor values -> the to_cost unsigned-char cast wraps to ~250 and
    // "clears" the cell to LETHAL — the 2026-09-07 clear-gamma-3.0 phantom
    // wall).
    return 1 - pow(fabs(theta) / max_angle_, exp);
  }
}

double RangeSensorLayer::delta(double phi)
{
  return 1 - (1 + tanh(delta_slope_ * (phi - phi_v_))) / 2;
}

void RangeSensorLayer::get_deltas(double angle, double * dx, double * dy)
{
  double ta = tan(angle);
  if (ta == 0) {
    *dx = 0;
  } else {
    *dx = resolution_ / ta;
  }

  *dx = copysign(*dx, cos(angle));
  *dy = copysign(resolution_, sin(angle));
}

double RangeSensorLayer::sensor_model(double r, double phi, double theta)
{
  // Two trust profiles: the MARK (obstacle band + ramp) uses gamma_exp
  // (center-peaked — trust the boresight, less on the angles), the CLEAR
  // (free space ahead of the reading) uses gamma_exp_clear (flat by
  // default, so blind/edge cells that the mark profile cannot see through
  // are still cleared instead of lingering until pixel_decay).
  double dphi = delta(phi);
  double lbda_mark = dphi * gamma(theta, gamma_exp_);
  double lbda_clear = dphi * gamma(theta, gamma_exp_clear_);

  // Obstacle band thickness: scales with the reading, floored at
  // min_obstacle_thickness (m) — the absolute minimum thickness.
  double full_thickness = 2.0 * resolution_ * r;
  full_thickness = std::max(full_thickness, min_obstacle_thickness_);
  double half_thickness = 0.5 * full_thickness;

  // Band center. obstacle_center_offset is a fraction of the full thickness:
  // 0 = at the reading (model unchanged), -0.5 = shift half the thickness
  // toward the sensor, +0.5 = shift half the thickness away from the sensor.
  double center = r + obstacle_center_offset_ * full_thickness;

  if (phi >= 0.0 && phi < center - 2 * half_thickness) {
    // Free space ahead of the reading: clearing only, clear profile.
    return (1 - lbda_clear) * (0.5);
  } else if (phi < center - half_thickness) {
    // Ramp from the free-space value up to the band edge (0.5). Still ahead
    // of the reading, so it uses the clear profile (continuous at both ends).
    return lbda_clear * 0.5 *
           pow((phi - (center - 2 * half_thickness)) / half_thickness, 2) +
           (1 - lbda_clear) * .5;
  } else if (phi < center + half_thickness) {
    // Obstacle band: marking only, mark profile.
    double J = (center - phi) / half_thickness;
    return lbda_mark * ((1 - (0.5) * pow(J, 2)) - 0.5) + 0.5;
  } else {
    return 0.5;
  }
}


void RangeSensorLayer::bufferIncomingRangeMsg(const sensor_msgs::msg::Range::SharedPtr range_message)
{
  std::lock_guard<std::mutex> guard(range_message_mutex_);
  range_msgs_buffer_.push_back(*range_message);
}

void RangeSensorLayer::updateCostmap()
{
  std::list<sensor_msgs::msg::Range> range_msgs_buffer_copy;

  {
    std::lock_guard<std::mutex> guard(range_message_mutex_);
    range_msgs_buffer_copy = std::list<sensor_msgs::msg::Range>(range_msgs_buffer_);
    range_msgs_buffer_.clear();
  }

  for (auto & range_msgs_it : range_msgs_buffer_copy) {
    processRangeMessageFunc_(range_msgs_it);
  }
}

void RangeSensorLayer::processRangeMsg(sensor_msgs::msg::Range & range_message)
{
  if (range_message.min_range == range_message.max_range) {
    processFixedRangeMsg(range_message);
  } else {
    processVariableRangeMsg(range_message);
  }
}

void RangeSensorLayer::processFixedRangeMsg(sensor_msgs::msg::Range & range_message)
{
  if (!std::isinf(range_message.range)) {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 1000,
      "Fixed distance ranger (min_range == max_range) in frame %s sent invalid value. "
      "Only -Inf (== object detected) and Inf (== no object detected) are valid.",
      range_message.header.frame_id.c_str());
    return;
  }

  bool clear_sensor_cone = false;

  if (range_message.range > 0) {  // +inf
    if (!clear_on_max_reading_) {
      return;  // no clearing at all
    }
    clear_sensor_cone = true;
  }

  range_message.range = range_message.min_range;

  updateCostmap(range_message, clear_sensor_cone);
}

void RangeSensorLayer::processVariableRangeMsg(sensor_msgs::msg::Range & range_message)
{
  if (range_message.range < range_message.min_range || range_message.range >
    range_message.max_range)
  {
    return;
  }

  bool clear_sensor_cone = false;

  if (range_message.range >= range_message.max_range && clear_on_max_reading_) {
    clear_sensor_cone = true;
  }

  updateCostmap(range_message, clear_sensor_cone);
}

void RangeSensorLayer::updateCostmap(sensor_msgs::msg::Range & range_message, bool clear_sensor_cone)
{
  max_angle_ = range_message.field_of_view / 2;

  geometry_msgs::msg::PointStamped in, out;
  in.header.stamp = range_message.header.stamp;
  in.header.frame_id = range_message.header.frame_id;

  if (!tf_->canTransform(
      in.header.frame_id, global_frame_,
      tf2_ros::fromMsg(in.header.stamp),
      transform_tolerance_))
  {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 1000,
      "can't transform from %s to %s at %f. Age is %fs",
      global_frame_.c_str(), in.header.frame_id.c_str(),
      rclcpp::Time(in.header.stamp).seconds(),
      (clock_->now() - rclcpp::Time(in.header.stamp)).seconds());
    return;
  }

  tf_->transform(in, out, global_frame_, transform_tolerance_);

  double ox = out.point.x, oy = out.point.y;

  in.point.x = range_message.range;

  tf_->transform(in, out, global_frame_, transform_tolerance_);

  double tx = out.point.x, ty = out.point.y;

  // calculate target props
  double dx = tx - ox, dy = ty - oy, theta = atan2(dy, dx), d = sqrt(dx * dx + dy * dy);

  // Integer Bounds of Update
  int bx0, by0, bx1, by1;

  // Triangle that will be really updated; the other cells within bounds are ignored
  // This triangle is formed by the origin and left and right sides of sonar cone
  int Ox, Oy, Ax, Ay, Bx, By;

  // Bounds includes the origin
  worldToMapNoBounds(ox, oy, Ox, Oy);
  bx1 = bx0 = Ox;
  by1 = by0 = Oy;
  touch(ox, oy, &min_x_, &min_y_, &max_x_, &max_y_);

  double mx, my;

  // Cone side points must reach the FAR EDGE of the obstacle band, which the
  // sensor model places at r + (obstacle_center_offset + 0.5) * full_thickness.
  // Sizing from the raw reading (1.2*d, as nav2's shipped layer still does) only reaches
  // 1.2*d*cos(max_angle) = 1.04*d along the boresight, so whenever the band
  // is pushed out by the min_obstacle_thickness floor / offset the outer
  // part of the band fell outside the update box and was never updated
  // (d = 1 m, ft = 0.15: box ended at 1.04 m, band ends at 1.12 m). Keep the
  // original 20 % margin, applied to the band far edge instead of d.
  double full_t = std::max(2.0 * resolution_ * d, min_obstacle_thickness_);
  const double cone_depth = 1.2 * (d + (obstacle_center_offset_ + 0.5) * full_t);

  // Update left side of sonar cone
  mx = ox + cos(theta - max_angle_) * cone_depth;
  my = oy + sin(theta - max_angle_) * cone_depth;
  worldToMapNoBounds(mx, my, Ax, Ay);
  bx0 = std::min(bx0, Ax);
  bx1 = std::max(bx1, Ax);
  by0 = std::min(by0, Ay);
  by1 = std::max(by1, Ay);
  touch(mx, my, &min_x_, &min_y_, &max_x_, &max_y_);

  // Update right side of sonar cone
  mx = ox + cos(theta + max_angle_) * cone_depth;
  my = oy + sin(theta + max_angle_) * cone_depth;

  worldToMapNoBounds(mx, my, Bx, By);
  bx0 = std::min(bx0, Bx);
  bx1 = std::max(bx1, Bx);
  by0 = std::min(by0, By);
  by1 = std::max(by1, By);
  touch(mx, my, &min_x_, &min_y_, &max_x_, &max_y_);

  // Limit Bounds to Grid
  bx0 = std::max(0, bx0);
  by0 = std::max(0, by0);
  bx1 = std::max(0, std::min(static_cast<int>(size_x_), bx1));
  by1 = std::max(0, std::min(static_cast<int>(size_y_), by1));

  for (int x = bx0; x <= bx1; x++) {
    for (int y = by0; y <= by1; y++) {
      bool update_xy_cell = true;

      // Unless inflate_cone_ is set to 100 %, we update cells only within the
      // (partially inflated) sensor cone, projected on the costmap as a triangle.
      // 0 % corresponds to just the triangle, but if your sensor fov is very
      // narrow, the covered area can become zero due to cell discretization.
      // See wiki description for more details
      if (inflate_cone_ < 1.0) {
        // Determine barycentric coordinates
        int w0 = orient2d(Ax, Ay, Bx, By, x, y);
        int w1 = orient2d(Bx, By, Ox, Oy, x, y);
        int w2 = orient2d(Ox, Oy, Ax, Ay, x, y);

        // Barycentric coordinates inside area threshold; this is not mathematically
        // sound at all, but it works!
        float bcciath = -static_cast<float>(inflate_cone_) * area(Ax, Ay, Bx, By, Ox, Oy);
        update_xy_cell = w0 >= bcciath && w1 >= bcciath && w2 >= bcciath;
      }

      if (update_xy_cell) {
        double wx, wy;
        mapToWorld(x, y, wx, wy);
        update_cell(ox, oy, theta, range_message.range, wx, wy, clear_sensor_cone);
      }
    }
  }

  buffered_readings_++;
  last_reading_time_ = clock_->now();
  if (use_decay_) {
    removeOutdatedReadings();
  }
}

void RangeSensorLayer::removeOutdatedReadings()
{
  std::map<std::pair<int, int>, double>::iterator it_map;
  double removal_time = last_reading_time_.seconds() - pixel_decay_;
  const int kx = static_cast<int>(std::llround(origin_x_ / resolution_));
  const int ky = static_cast<int>(std::llround(origin_y_ / resolution_));
  for (it_map = marked_point_history_.begin(); it_map != marked_point_history_.end(); ) {
    if (it_map->second < removal_time) {
      // Key is the cell's fixed world-lattice index; subtract the current
      // origin's lattice offset to get the current cell index. If the cell
      // scrolled out of the rolling window it is already gone from the map,
      // so just drop the bookkeeping entry.
      const int x = it_map->first.first - kx;
      const int y = it_map->first.second - ky;
      if (x >= 0 && y >= 0 && x < static_cast<int>(size_x_) && y < static_cast<int>(size_y_)) {
        double wx, wy;
        mapToWorld(static_cast<unsigned int>(x), static_cast<unsigned int>(y), wx, wy);
        touch(wx, wy, &min_x_, &min_y_, &max_x_, &max_y_);
        setCost(static_cast<unsigned int>(x), static_cast<unsigned int>(y), nav2_costmap_2d::FREE_SPACE);
      }
      it_map = marked_point_history_.erase(it_map);
    } else {
      it_map++;
    }
  }
}

void RangeSensorLayer::update_cell(
  double ox, double oy, double ot, double r,
  double nx, double ny, bool clear)
{
  unsigned int x, y;
  if (worldToMap(nx, ny, x, y)) {
    double dx = nx - ox, dy = ny - oy;
    double theta = atan2(dy, dx) - ot;
    theta = angles::normalize_angle(theta);
    double phi = sqrt(dx * dx + dy * dy);
    double sensor = 0.0;
    if (!clear) {
      sensor = sensor_model(r, phi, theta);
    }
    unsigned char old_cost = getCost(x, y);
    // Unknown / NO_INFORMATION (255) is not a probability: to_prob(255) =
    // 255/LETHAL_OBSTACLE > 1, a prior that makes a clear *raise* p and a mark
    // stick at p = 1 (the creeping phantom wall). Treat it as the neutral 0.5.
    // nav2's shipped layer has no such guard — it does `prior = to_prob(getCost(x,y))`
    // unconditionally — which is one of the two reasons plan §12.6 rules for porting
    // this file instead of adopting the shipped class, on a costmap whose live config
    // sets track_unknown_space: true.
    double prior = (old_cost == NO_INFORMATION) ? 0.5 : to_prob(old_cost);
    if (prior < 0.1) {
      prior = 0.1;
    }
    double prob_occ = sensor * prior;
    double prob_not = (1 - sensor) * (1 - prior);
    if ((prob_occ + prob_not) == 0) {
      RCLCPP_ERROR(logger_, "Divide by zero???");
    }
    double new_prob = prob_occ / (prob_occ + prob_not);

    RCLCPP_DEBUG(logger_, "%f %f | %f %f = %f", dx, dy, theta, phi, sensor);
    RCLCPP_DEBUG(logger_, "%f | %f %f | %f", prior, prob_occ, prob_not, new_prob);
    unsigned char c = to_cost(new_prob);

    setCost(x, y, c);
    if (use_decay_) {
      // Key by the cell's fixed world-lattice index so the history survives
      // the renumbering that a rolling-window origin update performs.
      std::pair<int, int> coordinate_pair = worldCellKey(x, y);
      // If the point has a score high enough to be marked in the costmap, we add it's time to the marked_point_history
      if (c > to_cost(mark_threshold_)) {
        marked_point_history_[coordinate_pair] = last_reading_time_.seconds();
      }
      // If the point score is not high enough, we try to find it in the mark history point.
      // In the case we find it in the marked_point_history we clear it from the map so we won't checked already cleared point
      else if (c < to_cost(clear_threshold_)) {
        std::map<std::pair<int, int>, double>::iterator it_clear;
        it_clear = marked_point_history_.find(coordinate_pair);
        if (it_clear != marked_point_history_.end()) {
          marked_point_history_.erase(it_clear);
        }
      }
    }
  }
}

void RangeSensorLayer::resetRange()
{
  min_x_ = min_y_ = std::numeric_limits<double>::max();
  max_x_ = max_y_ = -std::numeric_limits<double>::max();
}

void RangeSensorLayer::updateBounds(
  double robot_x, double robot_y,
  double robot_yaw, double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  robot_yaw = 0 + robot_yaw;  // Avoid error if variable not in use
  if (layered_costmap_->isRolling()) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }

  updateCostmap();

  *min_x = std::min(*min_x, min_x_);
  *min_y = std::min(*min_y, min_y_);
  *max_x = std::max(*max_x, max_x_);
  *max_y = std::max(*max_y, max_y_);

  resetRange();

  if (!enabled_) {
    current_ = true;
    return;
  }

  if (buffered_readings_ == 0) {
    if (no_readings_timeout_ > 0.0 &&
      (clock_->now() - last_reading_time_).seconds() > no_readings_timeout_)
    {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "No readings received for %.2f seconds, while expected at least every %.2f seconds.",
        (clock_->now() - last_reading_time_).seconds(), no_readings_timeout_);
      current_ = false;
    }
  } else {
    current_ = true;
  }
}

void RangeSensorLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }

  unsigned char * master_array = master_grid.getCharMap();
  unsigned int span = master_grid.getSizeInCellsX();
  unsigned char clear = to_cost(clear_threshold_), mark = to_cost(mark_threshold_);

  // Merge direction depends on allow_clearing_:
  //  false (default, legacy): one-way — only fill NO_INFORMATION cells and
  //        raise costs. Never lowers a master cell, so when this layer shares
  //        its costmap with other layers (static map, contact) its clear cones
  //        cannot erase their obstacles. Stale US cells are still cleared in
  //        multi-layer costmaps because the static layer rewrites the master
  //        region every cycle.
  //  true: authoritative — a strong "occupied" signal raises the cell to
  //        LETHAL and a strong "clear" signal lowers it to FREE. The lowering
  //        is REQUIRED when this layer is the sole layer of its costmap
  //        (uss_costmap): nothing else ever rewrites the master grid, so a
  //        raise-only merge would keep every marked cell lethal forever and
  //        decay could not clear the published map.
  for (int j = min_j; j < max_j; j++) {
    unsigned int it = j * span + min_i;
    for (int i = min_i; i < max_i; i++) {
      unsigned char prob = costmap_[it];
      unsigned char old_cost = master_array[it];
      if (prob == nav2_costmap_2d::NO_INFORMATION) {
        // layer has no info here: leave the master untouched
      } else if (prob > mark) {
        if (allow_clearing_ || old_cost == nav2_costmap_2d::NO_INFORMATION ||
          old_cost < nav2_costmap_2d::LETHAL_OBSTACLE)
        {
          master_array[it] = nav2_costmap_2d::LETHAL_OBSTACLE;
        }
      } else if (prob < clear) {
        if (allow_clearing_ || old_cost == nav2_costmap_2d::NO_INFORMATION) {
          master_array[it] = nav2_costmap_2d::FREE_SPACE;
        }
      }
      // band [clear, mark]: no strong signal, leave the master untouched
      it++;
    }
  }

  buffered_readings_ = 0;

  // if not current due to reset, set current now after clearing
  if (!current_ && was_reset_) {
    was_reset_ = false;
    current_ = true;
  }
  if (debug_publisher_) {
    publishDebugCostmap();
  }
}

void RangeSensorLayer::reset()
{
  RCLCPP_DEBUG(logger_, "reseting...");
  deactivate();
  resetMaps();
  marked_point_history_.clear();
  was_reset_ = true;
  activate();
}

void RangeSensorLayer::deactivate()
{
  range_msgs_buffer_.clear();
}

void RangeSensorLayer::activate()
{
  range_msgs_buffer_.clear();
}

}  // namespace range_sensor_layer
