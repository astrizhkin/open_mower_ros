// Façade tests for the xesc family entry point — h2-brief §3.2 (the named refusal) and the
// N3 delete path at the exact call site that motivated it.
//
// Honest case count: this file contains 5 TEST cases.
//
// No device, no fixture here: what this file is about is the dispatch decision, and the
// byte-level behavior behind it is pinned in vesc_driver's own suite.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include <xesc_interface/xesc_interface.h>

#include "xesc_driver/xesc_driver.h"

namespace {

rclcpp::Node::SharedPtr nodeWith(const std::string &xesc_type, bool set_type) {
  auto node = std::make_shared<rclcpp::Node>("xesc_facade_probe");
  node->declare_parameter("serial_port", "/dev/absent-probe-for-test");
  node->declare_parameter("motor_pole_pairs", 4);
  if (set_type) {
    node->declare_parameter("xesc_type", xesc_type);
  } else {
    node->declare_parameter("xesc_type", rclcpp::ParameterType::PARAMETER_STRING);
  }
  return node;
}

}  // namespace

TEST(XescFacade, RefusesTheUnportedTwentyFortyVariant) {
  auto node = nodeWith("xesc_2040", true);
  xesc_driver::XescDriver driver(node);
  EXPECT_FALSE(driver.valid()) << "the façade accepted a driver this build does not contain";

  // The caller-facing contract is the *text*: a bench script or an operator reading the log
  // has to be able to tell an unported type from a typo, and the value must be visible.
  EXPECT_STREQ("xesc_type '%s' is not ported; this build supports xesc_mini only",
               xesc_driver::XescDriver::kUnportedTypeMessage);

  // Every façade method is safe with no driver behind it — the ROS 1 null checks stay.
  xesc_msgs::msg::XescStateStamped state;
  driver.getStatus(state);
  driver.setDutyCycle(0.1f);
  driver.stop();
}

TEST(XescFacade, RefusesTheUnportedYfr4Variant) {
  auto node = nodeWith("xesc_yfr4", true);
  xesc_driver::XescDriver driver(node);
  EXPECT_FALSE(driver.valid());
}

TEST(XescFacade, RefusesAMissingType) {
  auto node = nodeWith("", false);
  xesc_driver::XescDriver driver(node);
  EXPECT_FALSE(driver.valid()) << "an unset xesc_type must not select a driver by accident";
}

TEST(XescFacade, AcceptsMiniAndStaysUpOnAnAbsentPort) {
  auto node = nodeWith("xesc_mini", true);
  xesc_driver::XescDriver driver(node);
  ASSERT_TRUE(driver.valid());

  // The absent port is the driver's problem, not the façade's: it retries at 1 s and reports
  // DISCONNECTED, and nothing here may throw across the façade.
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  xesc_msgs::msg::XescStateStamped state;
  driver.getStatus(state);
  EXPECT_EQ(xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_DISCONNECTED, state.state.connection_state);
  driver.stop();
}

TEST(XescFacade, DeleteThroughTheBasePointerIsWellFormed) {
  // The base destructor on N3 is pinned behaviourally in vesc_driver's suite, where the
  // threads are observable. This case pins the call site itself — `new` as the base, `delete`
  // as the base, which is what the façade does — so a future edit that removes the virtual
  // destructor shows up in two packages rather than one.
  auto node = nodeWith("xesc_mini", true);
  xesc_interface::XescInterface *base = new xesc_driver::XescDriver(node);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  delete base;
  SUCCEED();
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
