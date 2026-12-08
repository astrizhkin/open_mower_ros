#include "hwcomm_proxy/serial_tap.h"

#include <stdexcept>
#include <utility>

namespace hwcomm_proxy {

void SerialTap::init(rclcpp::Node *node, const std::string &port, bool enable, const std::string &topic) {
  // Reset first: init() may be called on an object that was armed before (a re-open path),
  // and a half-armed tap is exactly the silent-failure shape this object must not be able
  // to produce.
  enabled_ = false;
  node_ = nullptr;
  pub_.reset();
  port_.clear();

  if (!enable) {
    // OFF is the shipped default and the measured-cheap path (qa E4). Not creating the
    // publisher means an untouched deployment has no `/hwcomm/serial_traffic` endpoint at
    // all — the topic exists only where record mode was asked for.
    return;
  }
  if (node == nullptr) {
    throw std::invalid_argument("SerialTap::init: record mode requested with no node — "
                                "the tap would look armed and record nothing");
  }

  node_ = node;
  port_ = port;
  pub_ = node_->create_publisher<hwcomm_msgs::msg::SerialTraffic>(topic, rclcpp::SensorDataQoS());
  enabled_ = true;
}

void SerialTap::publish(const std::vector<uint8_t> &bytes, uint8_t direction) {
  if (!enabled_) {
    return;
  }
  if (bytes.empty()) {
    // A timed-out read returned nothing; that is not traffic. Publishing empty records would
    // turn a silent bus into a burst of zero-length messages and change the drop statistics a
    // bag is supposed to be evidence about.
    return;
  }

  hwcomm_msgs::msg::SerialTraffic msg;
  msg.stamp.stamp = node_->get_clock()->now();
  // `stamp.frame_id` is deliberately left empty: the port field is the identity this message
  // class defines (design §1), and inventing a frame semantics for Header.frame_id is not
  // this step's call.
  msg.stamp.frame_id.clear();
  msg.port = port_;
  msg.direction = direction;
  msg.data.assign(bytes.begin(), bytes.end());
  pub_->publish(msg);
}

void SerialTap::publishFromDevice(const std::vector<uint8_t> &bytes) {
  publish(bytes, hwcomm_msgs::msg::SerialTraffic::DIRECTION_FROM_DEVICE);
}

void SerialTap::publishToDevice(const std::vector<uint8_t> &bytes) {
  publish(bytes, hwcomm_msgs::msg::SerialTraffic::DIRECTION_TO_DEVICE);
}

}  // namespace hwcomm_proxy
