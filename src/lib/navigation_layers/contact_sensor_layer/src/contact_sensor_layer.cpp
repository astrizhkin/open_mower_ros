// Copyright 2025 Andrey Styrizhkin
//
// ROS 2 / nav2 1.3.14 port (task-193). The plugin was excluded from the build on this
// branch while the package built its interfaces only; the host it needs is now
// nav2_costmap_2d::CostmapLayer. No dual-compat conditional (TEAM.md §7.1.1).

#include <contact_sensor_layer/contact_sensor_layer.h>

#include <angles/angles.h>
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <list>
#include <stdexcept>
#include <string>
#include <vector>

PLUGINLIB_EXPORT_CLASS(contact_sensor_layer::ContactSensorLayer, nav2_costmap_2d::Layer)

using nav2_costmap_2d::NO_INFORMATION;

namespace contact_sensor_layer
{

ContactSensorLayer::ContactSensorLayer() = default;

ContactSensorLayer::~ContactSensorLayer() = default;

bool ContactSensorLayer::isClearable()
{
  return false;
}

void ContactSensorLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  current_ = true;
  was_reset_ = false;
  buffered_readings_ = 0;
  last_reading_time_ = clock_->now();
  default_value_ = nav2_costmap_2d::FREE_SPACE;

  matchSize();
  resetRange();

  // The three parameters cfg/ContactSensorLayer.cfg declared, with the same names and
  // the same defaults, and WITHOUT bounds — the .cfg declared none, and plan §11.4 says
  // adding bounds is a decision this port does not make.
  declarePlain(node, "enabled", true, "Whether to apply this plugin or not");
  node->get_parameter(name_ + "." + "enabled", enabled_);

  declarePlain(node, "obstacle_radius", 0.5, "Obstacle circle radius, m");
  node->get_parameter(name_ + "." + "obstacle_radius", obstacle_radius_);

  declarePlain(node, "obstacle_forward_offset", 0.2, "Obstacle center offset, m");
  node->get_parameter(name_ + "." + "obstacle_forward_offset", obstacle_forward_offset_);

  // --- the reads that were bare nh.param() calls in the ROS 1 layer -----------------
  // `ns` is GONE deliberately: a ROS 1 topic-namespace prefix hack. ROS 2 composes and
  // remaps names at the node, and the live config (params/costmap_common_params.yaml)
  // already gives the absolute topic name, so nothing in this tree used `ns`.

  declarePlain(
    node, "debug_publisher", false,
    "Publish this layer's own grid on <layer>/costmap for diagnostics");
  node->get_parameter(name_ + "." + "debug_publisher", debug_publisher_);

  // `transform_tolerance_` (trailing underscore, under the layer namespace) was the ROS
  // 1 name. nav2's layers read the COSTMAP-level `transform_tolerance`, which
  // Costmap2DROS declares; reading the same name keeps one knob one knob. Nothing in
  // this tree set the old name. Declared here only as a fallback for a host that does
  // not declare it.
  double transform_tolerance_seconds = 0.3;
  nav2_util::declare_parameter_if_not_declared(
    node, "transform_tolerance", rclcpp::ParameterValue(0.3));
  node->get_parameter("transform_tolerance", transform_tolerance_seconds);
  transform_tolerance_ = tf2::durationFromSec(transform_tolerance_seconds);

  // Default topic name list: one topic, /bumper — the ROS 1 default, kept.
  std::vector<std::string> topic_names{"/bumper"};
  declarePlain(
    node, "topics", topic_names,
    "contact_sensor_layer/msg/Contact topics to subscribe to");
  node->get_parameter(name_ + "." + "topics", topic_names);

  if (topic_names.empty()) {
    RCLCPP_WARN(
      logger_, "Empty topic names list: contact sensor layer will have no effect on costmap");
  }

  processContactMessageFunc_ = std::bind(
    &ContactSensorLayer::processContactMsg, this, std::placeholders::_1);

  for (auto & topic_name : topic_names) {
    contact_subs_.push_back(
      node->create_subscription<contact_sensor_layer::msg::Contact>(
        topic_name, rclcpp::SensorDataQoS(),
        std::bind(
          &ContactSensorLayer::bufferIncomingContactMsg, this, std::placeholders::_1)));

    RCLCPP_INFO(logger_, "subscribed to topic %s", contact_subs_.back()->get_topic_name());
  }

  // The ROS 1 layer set this in reconfigureCB, hard-coded, with no parameter behind it.
  // There is no reconfigure callback any more, so it is set here, still hard-coded, and
  // still not a parameter — turning it into one would be a decision this port does not
  // make.
  no_readings_timeout_ = 1.0;

  global_frame_ = layered_costmap_->getGlobalFrameID();

  if (debug_publisher_) {
    debug_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
      name_ + "/costmap", rclcpp::SystemDefaultsQoS());
  }
}

void ContactSensorLayer::publishDebugCostmap()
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

double ContactSensorLayer::sensor_model(double r, double phi, double theta)
{
  (void)theta;
  if (phi <= r) {
    return 1.0;
  } else {
    return 0.0;
  }
}

void ContactSensorLayer::bufferIncomingContactMsg(
  const contact_sensor_layer::msg::Contact::SharedPtr contact_message)
{
  std::lock_guard<std::mutex> guard(contact_message_mutex_);
  contact_msgs_buffer_.push_back(*contact_message);
}

void ContactSensorLayer::updateCostmap()
{
  std::list<contact_sensor_layer::msg::Contact> contact_msgs_buffer_copy;

  {
    std::lock_guard<std::mutex> guard(contact_message_mutex_);
    contact_msgs_buffer_copy = std::list<contact_sensor_layer::msg::Contact>(contact_msgs_buffer_);
    contact_msgs_buffer_.clear();
  }

  for (auto & contact_msgs_it : contact_msgs_buffer_copy) {
    processContactMessageFunc_(contact_msgs_it);
  }
}

void ContactSensorLayer::processContactMsg(contact_sensor_layer::msg::Contact & contact_message)
{
  if (contact_message.is_active) {
    updateCostmap(contact_message);
  } else {
    buffered_readings_++;
    last_reading_time_ = clock_->now();
  }
}

void ContactSensorLayer::updateCostmap(contact_sensor_layer::msg::Contact & contact_message)
{
  geometry_msgs::msg::PointStamped in, out;
  in.header.stamp = contact_message.header.stamp;
  in.header.frame_id = contact_message.header.frame_id;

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

  in.point.x = obstacle_forward_offset_;

  tf_->transform(in, out, global_frame_, transform_tolerance_);

  double tx = out.point.x, ty = out.point.y;

  // calculate target props
  double dx = tx - ox, dy = ty - oy, theta = atan2(dy, dx)/*, d = sqrt(dx * dx + dy * dy)*/;

  // Integer Bounds of Update
  int bx0, by0, bx1, by1;

  // Bounds includes the origin
  worldToMapNoBounds(tx - obstacle_radius_, ty - obstacle_radius_, bx0, by0);
  touch(tx - obstacle_radius_, ty - obstacle_radius_, &min_x_, &min_y_, &max_x_, &max_y_);

  worldToMapNoBounds(tx + obstacle_radius_, ty + obstacle_radius_, bx1, by1);
  touch(tx + obstacle_radius_, ty + obstacle_radius_, &min_x_, &min_y_, &max_x_, &max_y_);

  // Limit Bounds to Grid
  bx0 = std::max(0, bx0);
  by0 = std::max(0, by0);
  bx1 = std::max(0, std::min(static_cast<int>(size_x_), bx1));
  by1 = std::max(0, std::min(static_cast<int>(size_y_), by1));

  for (unsigned int x = bx0; x <= static_cast<unsigned int>(bx1); x++) {
    for (unsigned int y = by0; y <= static_cast<unsigned int>(by1); y++) {
      double wx, wy;
      mapToWorld(x, y, wx, wy);
      update_cell(tx, ty, theta, obstacle_radius_, wx, wy, false);
    }
  }

  buffered_readings_++;
  last_reading_time_ = clock_->now();
}

void ContactSensorLayer::update_cell(
  double tx, double ty, double ot, double r,
  double nx, double ny, bool clear)
{
  (void)clear;
  unsigned int x, y;
  if (worldToMap(nx, ny, x, y)) {
    double dx = nx - tx, dy = ny - ty;
    double theta = atan2(dy, dx) - ot;
    theta = angles::normalize_angle(theta);
    double phi = sqrt(dx * dx + dy * dy);
    double sensor = sensor_model(r, phi, theta);

    unsigned char c = sensor > 0.5 ? nav2_costmap_2d::LETHAL_OBSTACLE : getCost(x, y);
    setCost(x, y, c);
  }
}

void ContactSensorLayer::resetRange()
{
  min_x_ = min_y_ = std::numeric_limits<double>::max();
  max_x_ = max_y_ = -std::numeric_limits<double>::max();
}

void ContactSensorLayer::updateBounds(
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
      //TODO: we should check for all expected frames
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

void ContactSensorLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }

  unsigned char * master_array = master_grid.getCharMap();
  unsigned int span = master_grid.getSizeInCellsX();
  unsigned char clear = nav2_costmap_2d::FREE_SPACE, mark = nav2_costmap_2d::LETHAL_OBSTACLE;

  for (int j = min_j; j < max_j; j++) {
    unsigned int it = j * span + min_i;
    for (int i = min_i; i < max_i; i++) {
      unsigned char prob = costmap_[it];
      unsigned char current;
      if (prob == nav2_costmap_2d::NO_INFORMATION) {
        it++;
        continue;
      } else if (prob >= mark) {
        current = nav2_costmap_2d::LETHAL_OBSTACLE;
      } else if (prob <= clear) {
        current = nav2_costmap_2d::FREE_SPACE;
      } else {
        it++;
        continue;
      }

      unsigned char old_cost = master_array[it];

      if (old_cost == NO_INFORMATION || old_cost < current) {
        master_array[it] = current;
      }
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

void ContactSensorLayer::reset()
{
  RCLCPP_DEBUG(logger_, "reseting...");
  deactivate();
  resetMaps();
  was_reset_ = true;
  activate();
}

void ContactSensorLayer::deactivate()
{
  contact_msgs_buffer_.clear();
}

void ContactSensorLayer::activate()
{
  contact_msgs_buffer_.clear();
}

}  // namespace contact_sensor_layer
