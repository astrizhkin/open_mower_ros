#include "epoll_event_loop.hpp"
#include "odrive_can_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <memory>
#include <thread>

// ROS 2 (Jazzy) port — hardware-ladder §5 step H3 (review carry-in C11).
//
// The node name is the ROS 2 original's, `ODriveCanNode` (reference clone
// `striga/scratch-h3-orig/ros_odrive` at 6386bf7, `odrive_node/src/main.cpp:11`), and it is what
// produces the five wire names in this package's header comment — the ROS 1 copy got the same
// names by using that string as a `ros::NodeHandle` namespace.
//
// Two changes against the original are the C11 rule, not the protocol:
//   * the epoll thread is joined. The original (and the ROS 1 copy) left it joinable, so the
//     `std::thread` destructor ran at scope exit and called `std::terminate` — the process could
//     not exit cleanly even when the run succeeded. `EpollEventLoop::stop()` wakes the blocked
//     epoll_wait so the join cannot hang.
//   * a failed start returns 1 with a FATAL line naming what failed. The original returned -1,
//     i.e. exit status 255, which a supervisor cannot tell apart from a signal.
// The `try`/`catch` is the same rule applied to the paths that throw out of rclcpp (a parameter
// of the wrong type, a description the rosidl runtime refuses).

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const rclcpp::Logger logger = rclcpp::get_logger("odrive_can");

    try {
        EpollEventLoop event_loop;
        auto can_node = std::make_shared<ODriveCanNode>("ODriveCanNode");

        if (!can_node->init(&event_loop)) {
            RCLCPP_FATAL(logger,
                "odrive_can_node: initialization failed (parameter or CAN interface) — exiting 1, "
                "no partially started node");
            can_node->deinit();
            rclcpp::shutdown();
            return 1;
        }

        std::thread can_event_loop([&event_loop]() { event_loop.run_until_empty(); });

        rclcpp::spin(can_node);

        can_node->deinit();
        event_loop.stop();
        can_event_loop.join();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(logger, "odrive_can_node: %s — exiting 1", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
