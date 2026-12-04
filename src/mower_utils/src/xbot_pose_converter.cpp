//
// Created by Clemens Elflein on 22.02.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// ROS 2 (rclcpp) port. The ROS 1 original included mower_map/GetMowingAreaSrv.h and
// slic3r_coverage_planner/PlanPath.h without using either; those includes are gone, and
// with them the package's undeclared compile-time dependency on two packages that are
// not built on this branch (the package README records the original gap).
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "xbot_msgs/msg/absolute_pose.hpp"

class XbotPoseConverter : public rclcpp::Node {
public:
  XbotPoseConverter() : Node("xbot_pose_converter") {
    // topic: required, as in the ROS 1 original (which logged and exited 1 without it).
    // The error string is kept verbatim, typo included, so the package README's note
    // about it stays true.
    //
    // Review finding (task-259, 2026-12-04): declare_parameter(name, PARAMETER_NOT_SET)
    // throws std::invalid_argument at construction under rclcpp 28.1.23 — an unset
    // default requires an explicitly dynamic-typed declaration. The form below is the
    // reviewer's: an empty ParameterValue with dynamic_typing = true. The node-start
    // runs recorded under the task-259 artifacts carry the measured behaviour, with
    // and without a topic override.
    rcl_interfaces::msg::ParameterDescriptor dynamic_param;
    dynamic_param.dynamic_typing = true;
    declare_parameter("topic", rclcpp::ParameterValue{}, dynamic_param);
    declare_parameter("frame", std::string("frame"));

    const auto topic_param = get_parameter("topic");
    if (topic_param.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
      RCLCPP_ERROR(get_logger(), "You need to prive a topic to convert");
      throw std::runtime_error("missing required parameter 'topic'");
    }
    const std::string topic = topic_param.as_string();
    frame_ = get_parameter("frame").as_string();

    const std::string target_topic = topic + "/converted";
    RCLCPP_INFO(get_logger(), "Converting %s to %s", topic.c_str(), target_topic.c_str());

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(target_topic, 10);
    pose_sub_ = create_subscription<xbot_msgs::msg::AbsolutePose>(
      topic, 10, std::bind(&XbotPoseConverter::pose_received, this, std::placeholders::_1));
  }

private:
  void pose_received(const xbot_msgs::msg::AbsolutePose::SharedPtr msg) {
    geometry_msgs::msg::PoseWithCovarianceStamped out;
    out.header = msg->header;
    out.pose = msg->pose;
    out.pose.pose.position.z = 0;
    out.header.frame_id = frame_;
    pose_pub_->publish(out);
  }

  std::string frame_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Subscription<xbot_msgs::msg::AbsolutePose>::SharedPtr pose_sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<XbotPoseConverter>());
  } catch (const std::exception & e) {
    // The ROS 1 original returned 1 from main when 'topic' was missing. The catch is
    // std::exception, not std::runtime_error: the review round showed rclcpp can throw
    // outside the runtime_error family at construction (std::invalid_argument), and an
    // uncaught throw aborts with rc 134 instead of exiting 1.
    RCLCPP_ERROR(rclcpp::get_logger("xbot_pose_converter"), "startup failed: %s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
