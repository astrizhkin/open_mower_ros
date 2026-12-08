#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include <xesc_msgs/msg/xesc_state_stamped.hpp>

#include "xesc_driver/xesc_driver.h"

/**
 * The bench node for the xesc family — h2-brief §3.2: it exists so the ported stack is
 * buildable, linkable and runnable end-to-end, and it is NOT the product node. The product
 * form of "who commands the ESC" is mower_comms, which is not ported on this branch; there
 * is no launch line anywhere in this tree that starts this node (measured: no .launch file
 * references the xesc family at all).
 *
 * It also refuses loudly: if the driver construction failed, it exits nonzero. A bench node
 * that idles with a null driver is how a broken port looks like a working one.
 *
 * Wire names, re-derived rather than copied (src/open_mower_ros/AGENTS.md "Wire names"):
 *   state telemetry   ROS 1 published on the GLOBAL handle
 *                     (`nh.advertise("sensors/core")`) so the wire name was already
 *                     `/sensors/core`; a relative name on a namespace-less ROS 2 node
 *                     resolves to the same `/sensors/core`. Literal copied unchanged.
 *   duty command      ROS 1 subscribed on the PRIVATE handle, so its wire name was
 *                     `/xesc_2040_driver_node/duty_cycle` — a prefix that was never written
 *                     down anywhere, it came from the node's *name*. A bare `"duty_cycle"`
 *                     literal in ROS 2 resolves to `/duty_cycle` instead: same spelling,
 *                     different wire name, and no build gate notices. The prefix's owner
 *                     (mower_comms, ROS 1) is not in this build, so there is no consumer to
 *                     match; the name is therefore declared as a parameter and defaulted to
 *                     the ROS 2 spelling, which is what a launch file would set if this node
 *                     ever became product-form.
 *   node name         was `xesc_2040_driver_node`, a leftover from the 2040 lineage. It is
 *                     now `xesc_driver_node`: the package's supported type is xesc_mini, and
 *                     in ROS 2 the node name no longer contributes a topic prefix, so
 *                     keeping the misleading one would buy nothing and cost a reader.
 *
 * Two ROS 1 details with no ROS 2 counterpart, noted rather than faked:
 *   `ros::TransportHints().tcpNoDelay(true)` — rclcpp exposes no per-subscriber transport
 *   tuning over DDS; there is nothing to translate it onto.
 *   the subscribe queue depth `0` — in ROS 1 that meant "unlimited"; rclcpp wants a real
 *   depth, so a command QoS depth of 10 is used.
 */
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("xesc_driver_node");

    // Declare-if-unset, so a launch tree that already declared these can set them without
    // this node throwing on a double declaration.
    if (!node->has_parameter("duty_cycle_topic")) {
        node->declare_parameter("duty_cycle_topic", std::string("duty_cycle"));
    }
    if (!node->has_parameter("state_topic")) {
        node->declare_parameter("state_topic", std::string("sensors/core"));
    }
    std::string duty_cycle_topic = "duty_cycle";
    std::string state_topic = "sensors/core";
    node->get_parameter("duty_cycle_topic", duty_cycle_topic);
    node->get_parameter("state_topic", state_topic);

    xesc_driver::XescDriver driver(node);
    if (!driver.valid()) {
        // The refusal was already logged by the façade, with the offending value.
        RCLCPP_ERROR(node->get_logger(), "xesc driver unavailable; exiting nonzero rather than idling");
        rclcpp::shutdown();
        return 1;
    }

    auto state_pub = node->create_publisher<xesc_msgs::msg::XescStateStamped>(state_topic, 10);

    auto duty_sub = node->create_subscription<std_msgs::msg::Float32>(
        duty_cycle_topic, rclcpp::QoS(10),
        [&driver](const std_msgs::msg::Float32 &msg) { driver.setDutyCycle(msg.data); });

    RCLCPP_INFO(node->get_logger(), "bench node up: duty_cycle on '%s', state on '%s'",
                duty_cycle_topic.c_str(), state_topic.c_str());

    xesc_msgs::msg::XescStateStamped state_msg;
    while (rclcpp::ok()) {
        // Blocks until the driver reports a new status, exactly as the ROS 1 loop did
        // (`wait_for_status` on the condition variable).
        driver.getStatusBlocking(state_msg);
        state_pub->publish(state_msg);
    }

    RCLCPP_INFO(node->get_logger(), "stopping XESC driver node");
    driver.stop();
    rclcpp::shutdown();
    return 0;
}
