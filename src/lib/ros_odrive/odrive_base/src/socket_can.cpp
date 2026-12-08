#include "socket_can.hpp"
#include <unistd.h>
#include <cstring>
#include <iostream>
#include <sys/socket.h>
#include <sys/uio.h>
#include <sys/types.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <cerrno>
#include <net/if.h>
#include <sys/ioctl.h>

bool SocketCanIntf::init(const std::string& interface, EpollEventLoop* event_loop, FrameProcessor frame_processor) {
    interface_ = interface;
    event_loop_ = event_loop;
    frame_processor_ = std::move(frame_processor);
    socket_id_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    if (socket_id_ == -1) {
        std::cerr << "Failed to create socket" << std::endl;
        return false;
    }
    canid_t err_mask = CAN_ERR_MASK;
    setsockopt(socket_id_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &err_mask, sizeof(err_mask));

    struct ifreq ifr;
    std::strcpy(ifr.ifr_name, interface_.c_str());
    if (ioctl(socket_id_, SIOCGIFINDEX, &ifr) == -1) {
        std::cerr << "Failed to get interface index" << std::endl;
        close(socket_id_);
        return false;
    }

    struct sockaddr_can addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(socket_id_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == -1) {
        std::cerr << "Failed to bind socket" << std::endl;
        close(socket_id_);
        return false;
    }

    // Field-by-field instead of designated initialisers: the `{ .field = … }` form this file
    // used is a C++20 feature, and the package compiles at C++17 (the repo convention), where it
    // is a GNU extension that -Wpedantic reports. Same values, same struct.
    struct msghdr message = {};
    message.msg_name = nullptr;
    message.msg_namelen = 0;
    message.msg_iov = nullptr;
    message.msg_iovlen = 0;
    message.msg_control = nullptr;
    message.msg_controllen = 0;
    message.msg_flags = 0;

    int retcode = recvmsg(socket_id_, &message, 0);
    if (retcode < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        close(socket_id_);
        // Base assigned 0 here and at the register failure below. 0 is a perfectly valid file
        // descriptor (stdin), and every later send/deinit keys off `socket_id_`, so a failed
        // init left the object able to write() to fd 0. -1 is the class's own "no socket"
        // value (the member's initialiser, `socket_can.hpp:24` at base).
        socket_id_ = -1;
        return false;
    }

    if (!event_loop_->register_event(&socket_evt_id_, socket_id_, EPOLLIN, [this](uint32_t mask) { on_socket_event(mask); })) {
        std::cerr << "Failed to register socket with event loop" << std::endl;
        close(socket_id_);
        socket_id_ = -1;
        return false;
    }

    return true;
}

void SocketCanIntf::deinit() {
    // Guarded so a failed init (socket never registered, `event_loop_` possibly null) and a
    // second deinit() are both no-ops instead of a close of a foreign descriptor. The EPOLLERR
    // path (`on_socket_event`) calls this, and the mains call it on shutdown, so both orders
    // happen in one run.
    if (!broken_ && event_loop_ != nullptr) {
        event_loop_->deregister_event(socket_evt_id_);
    }
    if (socket_id_ >= 0) {
        close(socket_id_);
        socket_id_ = -1;
    }
    broken_ = true;
}

bool SocketCanIntf::send_can_frame(const can_frame& frame) {
    if (broken_) {
        return false;
    }
    if (socket_id_ < 0) {
        return false;
    }
    ssize_t nbytes = write(socket_id_, &frame, sizeof(frame));
    if (nbytes == -1) {
        //if (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS) {
        //    // TX queue full (CAN interface error-passive/bus-off) — return false
        //    return false;
        //}
        send_fail_last_time_ = std::chrono::steady_clock::now();
        std::cerr << "Failed to send CAN frame id=0x" << std::hex << frame.can_id
                  << " errno=" << errno << " (" << strerror(errno) << ")" << std::endl;
        return false;
    }

    send_fail_last_time_ = {};
    return true;
}

bool SocketCanIntf::is_send_cooldown_active(double cooldown_sec) const {
    // isZero() equivalent for a time_point: the epoch sentinel means "no failure recorded".
    return send_fail_last_time_.time_since_epoch().count() != 0 &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         send_fail_last_time_).count() < cooldown_sec;
}

void SocketCanIntf::on_socket_event(uint32_t mask) {
    if (mask & EPOLLIN) {
        while (read_nonblocking() && !broken_);
    }
    if (mask & EPOLLERR) {
        std::cerr << "interface disappeared" << std::endl;
        deinit();
        return;
    }
    if (mask & ~(EPOLLIN | EPOLLERR)) {
        std::cerr << "unexpected event " << mask << std::endl;
        deinit();
        return;
    }
    return;
}

bool SocketCanIntf::read_nonblocking() {
    struct can_frame frame;
    struct cmsghdr ctrlmsg;

    struct iovec vec = {};
    vec.iov_base = &frame;
    vec.iov_len = sizeof(frame);
    struct msghdr message = {};
    message.msg_name = nullptr;
    message.msg_namelen = 0;
    message.msg_iov = &vec;
    message.msg_iovlen = 1;
    message.msg_control = &ctrlmsg;
    message.msg_controllen = sizeof(ctrlmsg);
    message.msg_flags = 0;

    ssize_t n_received = recvmsg(socket_id_, &message, MSG_DONTWAIT);
    if (n_received < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            // std::cerr << "no message received" << std::endl;
            return false;
        } else {
            std::cerr << "Socket read failed: " << std::endl;
            return false;
        }
    }

    if (n_received < static_cast<ssize_t>(sizeof(struct can_frame))) {
        std::cerr << "invalid message length " << n_received << std::endl;
        return true;
    }

    process_can_frame(frame);
    return true;
}
