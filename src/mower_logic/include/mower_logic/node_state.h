// Node-wide handles shared by mower_logic.cpp and the behaviour classes.
//
// The ROS 1 file kept file-scope globals (ros::NodeHandle *n, ...) and each behaviour re-declared
// the ones it used through `extern`. That shape is kept — plan §12.5 rules the port a thin
// adapter over the existing C++ behaviour state machine, and moving the state machine's plumbing
// into objects is a rewrite. What changes is the TYPE of the handles: rclcpp instead of roscpp.
//
// This header exists so the three handles and the three accessors are declared once instead of
// nine times.

#ifndef MOWER_LOGIC_NODE_STATE_H
#define MOWER_LOGIC_NODE_STATE_H

#include <rclcpp/rclcpp.hpp>

#include <chrono>

#include "mower_logic/MowerLogicConfig.h"

extern rclcpp::Node::SharedPtr n;
extern rclcpp::Clock::SharedPtr nodeClock;
extern rclcpp::Context::SharedPtr nodeContext;
// The callback group that carries the REPLY side of every service call this package makes, so a
// callback that blocks waiting for a reply cannot hold the group that has to deliver it. Created
// in mower_logic.cpp as soon as the node exists, before the first client; the reason for it, with
// the release behaviour it works around, is written there (task-299).
extern rclcpp::CallbackGroup::SharedPtr serviceClientGroup;

// Valid only after the node exists. Every call site in this package is reached from main() after
// rclcpp::init and the node construction, or from a callback the executor runs.
inline rclcpp::Logger lg() {
  return n->get_logger();
}

inline rclcpp::Clock& clk() {
  return *nodeClock;
}

// The node clock, so every timestamp in the package has the same clock type. ROS 1's
// nowT() was wall/sim time; RCL_ROS_TIME is the rclcpp equivalent (system time unless a
// /clock source is republished).
inline rclcpp::Time nowT() {
  return nodeClock->now();
}

namespace mower_logic {

// A zero timestamp with the same clock type the node uses, so comparisons never throw.
// It lives here rather than in service_call.h because the executables that call no service
// (monitoring, mag_calibration) still compare timestamps.
inline rclcpp::Time zeroTime() {
  return rclcpp::Time(0, 0, RCL_ROS_TIME);
}

// rclcpp::Time has no to_msg() on Jazzy (measured: no such member in rclcpp/time.hpp), and the
// generated messages carry a builtin_interfaces::msg::Time. nanoseconds() is the accessor that
// exists, so the conversion is one field assignment.
inline builtin_interfaces::msg::Time nowMsg() {
  builtin_interfaces::msg::Time out;
  // The message field is nanosec (uint32) plus sec; rclcpp::Time exposes the whole value through
  // nanoseconds(). Measured against the generated header, which is what the compiler said.
  const int64_t ns = nowT().nanoseconds();
  out.sec = static_cast<int32_t>(ns / 1000000000LL);
  out.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return out;
}

// ros::Duration(x).sleep() has no rclcpp equivalent — rclcpp::Duration has no sleep(). Sleeping in
// slices and re-checking the context is what makes a shutdown interrupt a wait instead of waiting
// out the whole period.
template <class Rep, class Period>
inline void sleepFor(std::chrono::duration<Rep, Period> period) {
  constexpr auto kSlice = std::chrono::milliseconds(50);
  auto remaining = std::chrono::duration_cast<std::chrono::nanoseconds>(period);
  while (remaining > std::chrono::nanoseconds::zero()) {
    if (!nodeContext || !nodeContext->is_valid()) {
      return;
    }
    const auto step = remaining < kSlice ? remaining : kSlice;
    std::this_thread::sleep_for(step);
    remaining -= step;
  }
}

// Same for a duration: rclcpp::Duration has no to_msg() on Jazzy either.
inline builtin_interfaces::msg::Duration durationMsg(double seconds) {
  const int64_t ns = static_cast<int64_t>(seconds * 1e9);
  builtin_interfaces::msg::Duration out;
  out.sec = static_cast<int32_t>(ns / 1000000000LL);
  out.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return out;
}

}  // namespace mower_logic

#endif  // MOWER_LOGIC_NODE_STATE_H
