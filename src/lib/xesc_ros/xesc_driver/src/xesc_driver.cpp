#include "xesc_driver/xesc_driver.h"

#include <cstdio>

xesc_driver::XescDriver::XescDriver(rclcpp::Node::SharedPtr node) : node_(node) {
    RCLCPP_INFO(node_->get_logger(), "Starting xesc driver");

    // Check the xesc_type field and create the appropriate driver for it.
    // ROS 1 read this on the private handle (`~xesc_type`, i.e. `/mower_xesc/xesc_type` for
    // the deployed node); in ROS 2 it is a node parameter, and the deployed spelling of the
    // leaf name is unchanged (src/open_mower/params/hardware_specific/STRIGA/comms_params.yaml:32).
    // Declare-if-unset, not declare: a launch tree that sets this parameter has usually
    // declared it, and rclcpp throws on a double declaration ("parameter 'xesc_type' has
    // already been declared" — measured, from the first run of the façade's own suite).
    if (!node_->has_parameter("xesc_type")) {
        node_->declare_parameter("xesc_type", rclcpp::ParameterType::PARAMETER_STRING);
    }
    std::string xesc_type;
    if(!node_->get_parameter("xesc_type", xesc_type)) {
        RCLCPP_ERROR(node_->get_logger(), "Error: xesc_type not set.");
        // No ros::shutdown() here, unlike the ROS 1 original. A library that shuts down the
        // whole context takes the process's other nodes with it and leaves the caller no way
        // to report anything; h2-brief §3.2 assigns that decision to the caller, and the
        // bench node's nonzero exit is where it is exercised.
        xesc_driver = nullptr;
        return;
    }

    if(xesc_type == "xesc_mini") {
        xesc_driver = new vesc_driver::VescDriver(node_);
    } else {
        // One message for both cases — an unported *known* type and a typo — because the
        // answer is the same and the value is what the operator needs to see. The two variants
        // this used to dispatch to (xesc_2040_driver, xesc_yfr4_driver) were catkin packages
        // outside the build and were deleted from the tree on 2026-12-15 by owner ruling
        // (board task-136). The refusal survives the deletion deliberately: `xesc_type` is set
        // from a deployed parameter file, and that file can still name a driver that no longer
        // exists here — the operator needs a named answer, not a silent null driver.
        RCLCPP_ERROR(node_->get_logger(), kUnportedTypeMessage, xesc_type.c_str());
        xesc_driver = nullptr;
        return;
    }
}

void xesc_driver::XescDriver::getStatus(xesc_msgs::msg::XescStateStamped &state_msg) {
    if (!xesc_driver)
        return;
    xesc_driver->getStatus(state_msg);
}

void xesc_driver::XescDriver::getStatusBlocking(xesc_msgs::msg::XescStateStamped &state_msg) {
    if (!xesc_driver)
        return;
    xesc_driver->getStatusBlocking(state_msg);
}

void xesc_driver::XescDriver::stop() {
    if (!xesc_driver)
        return;
    xesc_driver->stop();
}

void xesc_driver::XescDriver::setDutyCycle(float duty_cycle) {
    if (!xesc_driver)
        return;
    xesc_driver->setDutyCycle(duty_cycle);
}

xesc_driver::XescDriver::~XescDriver() {
    if (xesc_driver) {
        // Through the `xesc_interface::XescInterface*` member. With a non-virtual base
        // destructor this was undefined behaviour and the VESC driver's threads were never
        // joined; the base gained `virtual ~XescInterface() = default;` in H2 commit 1 and
        // vesc_driver's own suite now pins the behavior (deleting through the base stops the
        // request cadence within 150 ms).
        delete xesc_driver;
        xesc_driver = nullptr;
    }
}
