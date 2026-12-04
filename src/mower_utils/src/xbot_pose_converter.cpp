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
#include "rclcpp/rclcpp.hpp"
#include "xbot_msgs/msg/absolute_pose.hpp"

class XbotPoseConverter : public rclcpp::Node {
public:
  XbotPoseConverter() : Node("xbot_pose_converter") {
    // topic: required, as in the ROS 1 original (which logged and exited 1 without it).
    // The error string is kept verbatim, typo included, so the package README's note
    // about it stays true.
    // The single-argument declare_parameter("topic") does not exist in rclcpp — the
    // template cannot deduce a type from the name alone (measured: g++ error, Jazzy).
    // Declaring with an explicit NOT_SET type is the dynamic-typing form: any override
    // type is accepted, and get_parameter reports NOT_SET when none was given.
    declare_parameter("topic", rclcpp::PARAMETER_NOT_SET);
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
  } catch (const std::runtime_error &) {
    // The ROS 1 original returned 1 from main when 'topic' was missing; the node
    // constructor throws and main exits 1, with the error already logged.
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
