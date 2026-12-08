#ifndef SOCKET_CAN_HPP
#define SOCKET_CAN_HPP

#include "epoll_event_loop.hpp"
#include <linux/can.h>
#include <linux/can/raw.h>
#include <chrono>
#include <string>
#include <functional>

using FrameProcessor = std::function<void(const can_frame&)>;

class SocketCanIntf {
public:
    bool init(const std::string& interface, EpollEventLoop* event_loop, FrameProcessor frame_processor);
    void deinit();
    bool send_can_frame(const can_frame& frame);
    bool read_nonblocking();

    bool is_send_cooldown_active(double cooldown_sec) const;

    // H3 addition, not a rename: both mains now have to ask whether the socket is actually up
    // after init() (the C11 rule: fail the start loudly instead of reporting success with no
    // device). The two nodes' init paths had no way to ask, and `socket_id_` is private.
    bool is_initialized() const { return socket_id_ >= 0 && !broken_; }

private:
    std::string interface_;
    int socket_id_ = -1;
    EpollEventLoop* event_loop_ = nullptr;
    EpollEventLoop::EvtId socket_evt_id_;
    FrameProcessor frame_processor_;
    bool broken_ = false;
    // Was `mutable ros::Time send_fail_last_time_` (the only ROS 1 dependency left in this
    // transport, H3). Same semantics: default-constructed == "never failed", which is what
    // is_send_cooldown_active() below tests with isZero(). steady_clock, not system_clock:
    // a send cooldown must not move when the wall clock is stepped.
    mutable std::chrono::steady_clock::time_point send_fail_last_time_{};

    void on_socket_event(uint32_t mask);
    void process_can_frame(const can_frame& frame) {
        frame_processor_(frame);
    }
};

#endif  // SOCKET_CAN_HPP
