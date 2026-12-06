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
// THE WAIT IS UNBOUNDED. THAT IS THE REFERENCE'S BEHAVIOUR, AND IT IS A DECLARED CONTRACT
// (task-278 review finding F1)
//   An earlier version of this file put a 10-second bound on every wait. That was an undeclared
//   behaviour change, and it landed in the coverage-planner hot path. `MowingBehavior` issues 63
//   coverage-planning calls in its angle search — `for(double test_angle = 0; test_angle <
//   M_PI*2; test_angle += 0.1)`, 63 iterations measured from the loop's own bounds — plus the
//   final one, so 64 calls per mowing area. On the reference a plan that answers late is a slow
//   answer; under a 10 s cap it becomes a failed call, which in the search silently skips that
//   angle (so the chosen mowing angle can be wrong) and on the final call ends the area with
//   `Error during coverage planning`. The reference waited: `pathClient.call(pathSrv)` at
//   0d0a23d:src/mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp:229 and :246 has no
//   timeout. The port waits the same way.
//
//   Unbounded does not mean unkillable. The wait is SLICED and re-checks the context, which is the
//   fix for task-275 mechanism A — a node still inside an unbounded wait after the signal handler
//   invalidated the context, then creating entities on it. Here a shutdown returns nullptr and the
//   caller's loop ends. The other bound is the server disappearing mid-call, which the reference
//   also ended (its socket closes and `call()` returns false).
//
//   If a bound is ever wanted it is a product decision with a measured allowance per service —
//   `slic3r_coverage_planner/plan_path` on a real area is the call that would need the number —
//   not a default buried in a helper that every call site inherits.
//
//   The not-ready case returns nullptr without waiting, and that is the reference's shape too,
//   measured rather than assumed: ROS 1's `ServiceClient::call()` opens
//       if (!isValid()) { return false; }
//   (/opt/ros/noetic/include/ros/service_client.h, read in the pinned ROS 1 reference image
//   fc4fe13be727…). A ROS 1 call to a service that is not there failed fast and the caller's retry
//   loop retried; it did not block. It is logged here rather than silent, because in the angle
//   search a silent nullptr is an angle that vanishes.
//
//   This is not a ROS 1 compatibility shim: it is one helper the package calls by name, and every
//   call site reads as a service call.

#ifndef MOWER_LOGIC_SERVICE_CALL_H
#define MOWER_LOGIC_SERVICE_CALL_H

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <memory>

namespace mower_logic {

// How long one wait slice is. Short enough that a shutdown or a vanished server ends the wait in
// well under a second; long enough that a 64-call loop is not spending its time in syscalls.
inline constexpr auto kCallWaitSlice = std::chrono::milliseconds(100);

// How many consecutive not-ready slices before a server that was there when the request went out
// is called gone. One slice would race the graph cache and turn a live server into a false
// failure, which is the opposite of the defect this file is fixing.
inline constexpr int kServerGoneSlices = 5;

// One service call. Returns the response, or nullptr if the call did not complete — because the
// context went away (shutdown), because the service was not available when the request was made,
// because the server went away while the request was outstanding, or because the transport
// reported the call as failed. There is no time bound.
// The context is passed in because rclcpp::Client does not expose the node it was created on.
template <class SrvT>
typename SrvT::Response::SharedPtr callService(rclcpp::Client<SrvT>& client, const rclcpp::Context::SharedPtr& context,
                                               const typename SrvT::Request& request) {
  if (!context || !context->is_valid()) {
    return nullptr;
  }
  if (!client.service_is_ready()) {
    RCLCPP_WARN(rclcpp::get_logger("mower_logic"),
                "[mower_logic] service '%s' is not available — the call was not sent. The reference's "
                "ros::ServiceClient::call() failed the same way; what happens next is the caller's "
                "retry loop, not a wait here.",
                client.get_service_name());
    return nullptr;
  }
  auto future = client.async_send_request(std::make_shared<typename SrvT::Request>(request));

  // No deadline: the reference's call() had none. The wait ends on the response, on shutdown, or
  // on the server going away.
  int not_ready_slices = 0;
  while (true) {
    if (!context->is_valid()) {
      return nullptr;
    }
    if (future.wait_for(kCallWaitSlice) == std::future_status::ready) {
      try {
        return future.get();
      } catch (const std::exception& e) {
        RCLCPP_WARN(rclcpp::get_logger("mower_logic"),
                    "[mower_logic] service '%s' returned an error for the call: %s", client.get_service_name(),
                    e.what());
        return nullptr;
      }
    }
    if (client.service_is_ready()) {
      not_ready_slices = 0;
      continue;
    }
    if (++not_ready_slices >= kServerGoneSlices) {
      RCLCPP_WARN(rclcpp::get_logger("mower_logic"),
                  "[mower_logic] service '%s' went away while the call was outstanding — giving up on "
                  "this call. The reference's call() returned false on the same event.",
                  client.get_service_name());
      return nullptr;
    }
  }
}

// The reference's shape: one object per call, request filled in, then `srv.response` read
// afterwards — that is what ros::ServiceClient::call() gave you. ROS 2's generated service type has
// nested Request/Response TYPES and no such members (measured: 'struct
// mower_map::srv::GetDockingPointSrv' has no member named 'request'), so this package carries the
// one-object shape itself. It is a helper of this package, named at every call site — not a
// compatibility layer: there is one build system here and one set of types.
template <class SrvT>
struct ServiceCall {
  typename SrvT::Request request;
  typename SrvT::Response::SharedPtr response;
};

template <class SrvT>
bool callService(rclcpp::Client<SrvT>& client, const rclcpp::Context::SharedPtr& context, ServiceCall<SrvT>& call) {
  call.response = callService<SrvT>(client, context, call.request);
  return static_cast<bool>(call.response);
}

// The reference's retry shape: up to `attempts` calls, `sleep` apart, stopping early on shutdown.
// Each attempt waits as long as the service takes — the reference's loop was
// `for (int i = 0; i < 10; i++) { if (client.call(srv)) break; retry_delay.sleep(); }` with an
// unbounded call inside it (0d0a23d:src/mower_logic/src/mower_logic/mower_logic.cpp:209-217 and
// :355-365), so the retry count and the delay are the reference's and there is no per-attempt
// timeout. Returns the last response, or nullptr if none succeeded.
template <class SrvT>
typename SrvT::Response::SharedPtr callWithRetry(rclcpp::Client<SrvT>& client, const rclcpp::Context::SharedPtr& context,
                                                 const typename SrvT::Request& request, int attempts = 10) {
  rclcpp::Rate retry_delay(1.0);
  for (int i = 0; i < attempts; i++) {
    if (!context || !context->is_valid()) {
      return nullptr;
    }
    auto response = callService<SrvT>(client, context, request);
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
