#pragma once
// ROS 2 (rclcpp) translation of the wheel-drive interface (H5, h5-brief §3.4).
// The interface surface is unchanged; `ros::NodeHandle&` becomes the node the
// implementation subscribes on, and `ros::Time`/`mower_msgs::ESCStatus` take their
// Jazzy spellings.
#include <map>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <mower_msgs/msg/esc_status.hpp>
#include <geometry_msgs/msg/twist.hpp>

enum class WheelId {
    FRONT_LEFT,
    FRONT_RIGHT,
    REAR_LEFT,
    REAR_RIGHT
};

class DriveInterface {
public:
    virtual ~DriveInterface() = default;

    virtual bool init(rclcpp::Node::SharedPtr node) = 0;

    // Fill all ESCStatus fields including status code
    virtual void getESCStatus(WheelId wheel, bool esc_power,
                              const rclcpp::Time& esc_enabled_time,
                              mower_msgs::msg::ESCStatus& status) = 0;

    // Wheel position in radians for odometry delta
    virtual double getWheelPosition(WheelId wheel) = 0;

    virtual uint8_t getAxleStatusAge(WheelId left, WheelId right) = 0;

    // Reset velocity PID integrators on all wheels (no-op for drives that don't need it)
    virtual void resetVelocityIntegrators() {}

    // Release this drive's endpoints before rclcpp::shutdown() (H4 rc-134 discipline).
    // No-op base default; implementations reset their handles.
    virtual void release() {}

    // Shared wheel helpers available to all implementations and callers
    static bool isLeft(WheelId wheel) {
        return wheel == WheelId::FRONT_LEFT || wheel == WheelId::REAR_LEFT;
    }

    static bool isFront(WheelId wheel) {
        return wheel == WheelId::FRONT_LEFT || wheel == WheelId::FRONT_RIGHT;
    }

    static const std::string& wheelName(WheelId wheel) {
        static const std::map<WheelId, std::string> names = {
            {WheelId::FRONT_LEFT,  "front_left_wheel"},
            {WheelId::FRONT_RIGHT, "front_right_wheel"},
            {WheelId::REAR_LEFT,   "rear_left_wheel"},
            {WheelId::REAR_RIGHT,  "rear_right_wheel"},
        };
        return names.at(wheel);
    }
};
