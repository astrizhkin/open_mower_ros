// mower_logic service-call plumbing — ROS 2 (ament) port, task-278.
//
// WHY THIS HELPER EXISTS
//   The ROS 1 code calls `client.call(srv)` — a blocking call with no timeout — inside retry loops
//   of "10 attempts, 1 s apart". rclcpp has no blocking call: `async_send_request` returns a
//   future, and waiting on that future from a callback thread with a single-threaded executor
//   deadlocks. This node runs a MultiThreadedExecutor (2 threads) in a background thread, which is
//   the rclcpp equivalent of ROS 1's AsyncSpinner(1) plus the ability to service a response while
//   another callback is waiting for it.
//
//   The wait is SLICED and re-checks the context, which is the fix for task-275 mechanism A: an
//   unbounded wait that resumes after the signal handler invalidated the context and then keeps
//   using it. Here a shutdown returns nullptr, and the caller's retry loop ends.
//
//   This is not a ROS 1 compatibility shim: it is one helper the package calls by name, and every
//   call site reads as a service call.

#ifndef MOWER_LOGIC_SERVICE_CALL_H
#define MOWER_LOGIC_SERVICE_CALL_H

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <memory>

namespace mower_logic {

// A zero timestamp with the same clock type the node uses, so comparisons never throw.
inline rclcpp::Time zeroTime() {
  return rclcpp::Time(0, 0, RCL_ROS_TIME);
}

// One service call. Returns the response, or nullptr if the call did not complete — because the
// context went away (shutdown) or because the wait timed out.
// The context is passed in because rclcpp::Client does not expose the node it was created on.
template <class SrvT>
typename SrvT::Response::SharedPtr callService(rclcpp::Client<SrvT>& client, const rclcpp::Context::SharedPtr& context,
                                               const typename SrvT::Request& request, std::chrono::nanoseconds timeout) {
  if (!context || !context->is_valid()) {
    return nullptr;
  }
  if (!client.service_is_ready()) {
    return nullptr;
  }
  auto future = client.async_send_request(std::make_shared<typename SrvT::Request>(request));
  auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (!context->is_valid()) {
      return nullptr;
    }
    if (future.wait_for(std::chrono::milliseconds(100)) == std::future_status::ready) {
      return future.get();
    }
  }
  return nullptr;
}

// Same call, but keeping the reference's shape: the caller holds one `SrvT` and reads
// `srv.response` afterwards, exactly as the ROS 1 code did with ros::ServiceClient::call(). This
// is a helper of this package, called by name at every site — not a compatibility layer: there is
// one build system here and one set of types.
template <class SrvT>
bool callService(rclcpp::Client<SrvT>& client, const rclcpp::Context::SharedPtr& context, SrvT& srv,
                 std::chrono::nanoseconds timeout) {
  auto response = callService<SrvT>(client, context, srv.request, timeout);
  if (!response) {
    return false;
  }
  srv.response = *response;
  return true;
}

// The reference's retry shape: up to `attempts` calls, `sleep` apart, stopping early on shutdown.
// Returns the last response, or nullptr if none succeeded.
template <class SrvT>
typename SrvT::Response::SharedPtr callWithRetry(rclcpp::Client<SrvT>& client, const rclcpp::Context::SharedPtr& context,
                                                 const typename SrvT::Request& request, int attempts = 10,
                                                 std::chrono::nanoseconds per_attempt = std::chrono::seconds(10)) {
  rclcpp::Rate retry_delay(1.0);
  for (int i = 0; i < attempts; i++) {
    if (!context || !context->is_valid()) {
      return nullptr;
    }
    auto response = callService<SrvT>(client, context, request, per_attempt);
    if (response) {
      return response;
    }
    if (!context->is_valid()) {
      return nullptr;
    }
    retry_delay.sleep();
  }
  return nullptr;
}

}  // namespace mower_logic

#endif  // MOWER_LOGIC_SERVICE_CALL_H
