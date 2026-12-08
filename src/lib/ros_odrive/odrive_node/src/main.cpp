#include "epoll_event_loop.hpp"
#include "odrive_can_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <memory>
#include <thread>

// ROS 2 (Jazzy) port — hardware-ladder §5 step H3, brief §3.2 (review carry-in C11).
//
// The base main had two ways to die badly and neither was a device fault: it constructed
// `std::thread can_event_loop([&]{ event_loop.run_until_empty(); })` and never joined or detached
// it, so the joinable thread's destructor ran at scope exit and called std::terminate — the
// process could not exit cleanly even on a successful run (base `main.cpp:11-13`); and an init
// failure returned `-1`, i.e. exit status 255, which is the shape a supervisor cannot tell apart
// from a signal. Here the thread is joined via the loop's wake-up (`EpollEventLoop::stop()`), and
// the two deliberate exits return 1 with a RCLCPP_FATAL line that names what failed.
// rclcpp::init installs the SIGINT/SIGTERM handlers, so `rclcpp::spin` returns on a supervisor
// stop instead of the process being killed mid-frame.

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const rclcpp::Logger logger = rclcpp::get_logger("odrive_can");

    try {
        auto node = std::make_shared<rclcpp::Node>("odrive_can");
        EpollEventLoop event_loop;
        ODriveCanNode can_node(node);

        if (!can_node.init(&event_loop)) {
            RCLCPP_FATAL(logger,
                "odrive_can_node: initialization failed (parameter or CAN interface) — exiting 1, "
                "no partially started node");
            can_node.deinit();
            rclcpp::shutdown();
            return 1;
        }

        std::thread can_event_loop([&event_loop]() { event_loop.run_until_empty(); });

        rclcpp::spin(node);

        can_node.deinit();
        event_loop.stop();
        can_event_loop.join();
    } catch (const std::exception& e) {
        // A missing/ill-typed parameter or a rosidl failure throws out of init; catching it here
        // is the C11 rule — a FATAL line and exit 1, not std::terminate.
        RCLCPP_FATAL(logger, "odrive_can_node: %s — exiting 1", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
