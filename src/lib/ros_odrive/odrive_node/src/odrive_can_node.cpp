#include "odrive_can_node.hpp"
#include "byte_swap.hpp"
#include "epoll_event_loop.hpp"
#include "odrive_enums.h"

#include <chrono>
#include <functional>
#include <thread>

// ROS 2 (Jazzy) port — hardware-ladder §5 step H3. The protocol behaviour below is unchanged
// from the ROS 1 file at base (`odrive_can_node.cpp` @619748de): same command ids, same
// little-endian field packing, same publish-on-complete-flag masks, same service wait rule.
// What changed is the graph layer (rclcpp publishers/subscriptions/services instead of
// ros::NodeHandle) and the four items recorded at their call sites: the node_id parameter read
// (a `reinterpret_cast<int&>` onto a `uint16_t` member at base `:56` — four bytes written into
// two), the retry-loop exit guard, the third EpollEvent teardown in deinit(), and the retry
// comment that disagreed with the rate it described.

enum CmdId6 : uint32_t {
    kHeartbeat              = 0x001,  // ControllerStatus  - publisher
    kGetError               = 0x003,  // SystemStatus      - publisher
    kSetAxisState           = 0x007,  // SetAxisState      - service
    kGetEncoderEstimates    = 0x009,  // ControllerStatus  - publisher
    kSetControllerMode      = 0x00b,  // ControlMessage    - subscriber
    kSetInputPos,                     // ControlMessage    - subscriber
    kSetInputVel,                     // ControlMessage    - subscriber
    kSetInputTorque,                  // ControlMessage    - subscriber
    kGetIq                  = 0x014,  // ControllerStatus  - publisher
    kGetTemp,                         // SystemStatus      - publisher
    kGetBusVoltageCurrent   = 0x017,  // SystemStatus      - publisher
    kClearErrors            = 0x018,  // ClearErrors       - service
    kGetTorques             = 0x01c,  // ControllerStatus  - publisher
};

enum ControlMode : uint64_t {
    kVoltageControl,
    kTorqueControl,
    kVelocityControl,
    kPositionControl,
};

// 11-bit CAN ids: the id is `node_id_ << 5 | cmd`, and the receive filter below masks the
// node half to 6 bits (`(can_id >> 5) & 0x3F`), so 0..63 is the whole usable range.
constexpr int64_t kNodeIdMin = 0;
constexpr int64_t kNodeIdMax = 0x3F;

ODriveCanNode::ODriveCanNode(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {
    ctrl_publisher_  = node_->create_publisher<ControllerStatus>("controller_status", 10);
    odrv_publisher_  = node_->create_publisher<ODriveStatus>("odrive_status", 10);
    control_sub_     = node_->create_subscription<ControlMessage>(
        "control_message", 10,
        std::bind(&ODriveCanNode::subscriber_callback, this, std::placeholders::_1));
    service_              = node_->create_service<AxisState>(
        "request_axis_state",
        std::bind(&ODriveCanNode::service_callback, this, std::placeholders::_1, std::placeholders::_2));
    service_clear_errors_ = node_->create_service<Empty>(
        "clear_errors",
        std::bind(&ODriveCanNode::service_clear_errors_callback, this, std::placeholders::_1, std::placeholders::_2));
}

void ODriveCanNode::deinit() {
    if (axis_idle_on_shutdown_) {
        struct can_frame frame = {};
        frame.can_id = node_id_ << 5 | kSetAxisState;
        write_le<uint32_t>(ODriveAxisState::AXIS_STATE_IDLE, frame.data);
        frame.can_dlc = 4;
        send_can_frame_log(frame,"AXIS_STATE_IDLE");
    }

    // Base deregistered sub_evt_ and srv_evt_ but not srv_clear_errors_evt_, which left that
    // eventfd + epoll registration alive past shutdown (measured at base `:48-50`: three
    // EpollEvents init'ed at `:70-81`, two deinit'ed here). All three are torn down here.
    sub_evt_.deinit();
    srv_evt_.deinit();
    srv_clear_errors_evt_.deinit();
    can_intf_.deinit();
}

bool ODriveCanNode::init(EpollEventLoop* event_loop) {
    std::string interface;
    if (!node_->has_parameter("interface")) {
        node_->declare_parameter<std::string>("interface", "can0");
    }
    interface = node_->get_parameter("interface").as_string();

    // Base read this parameter with `nh_.param<int>("node_id", reinterpret_cast<int&>(node_id_),
    // 0)` (base `:56`): an `int` lvalue bound to a `uint16_t` member, so a value that does not
    // fit two bytes wrote past the member. Declared as an int parameter (the ROS 1 parameter's
    // type) and range-checked against the id arithmetic before the narrowing store.
    if (!node_->has_parameter("node_id")) {
        node_->declare_parameter<int64_t>("node_id", 0);
    }
    const int64_t requested_node_id = node_->get_parameter("node_id").as_int();
    if (requested_node_id < kNodeIdMin || requested_node_id > kNodeIdMax) {
        RCLCPP_ERROR(node_->get_logger(), "node_id %ld is outside the addressable range %ld..%ld",
            static_cast<long>(requested_node_id), static_cast<long>(kNodeIdMin),
            static_cast<long>(kNodeIdMax));
        return false;
    }
    node_id_ = static_cast<uint16_t>(requested_node_id);

    if (!node_->has_parameter("axis_idle_on_shutdown")) {
        node_->declare_parameter<bool>("axis_idle_on_shutdown", false);
    }
    axis_idle_on_shutdown_ = node_->get_parameter("axis_idle_on_shutdown").as_bool();

    // Retry CAN interface initialization until it succeeds or ROS shuts down.
    // Base said "1 Hz retry" in the comment while constructing `ros::Rate retry_rate(3.0)`
    // (base `:60`); the rate is kept, the comment now says what it is.
    rclcpp::Rate retry_rate(3.0); // 3 Hz retry
    while (rclcpp::ok()) {
        if (can_intf_.init(interface, event_loop,
            std::bind(&ODriveCanNode::recv_callback, this, std::placeholders::_1))) {
            break;
        }
        RCLCPP_WARN(node_->get_logger(),
            "Failed to initialize socket CAN interface '%s', retrying in 3s...", interface.c_str());
        retry_rate.sleep();
    }
    // Guard the loop's other exit: on SIGINT the loop above leaves with `can_intf_` NOT
    // initialised, and base went on to register the three events and return true (base `:61-85`
    // has no check), i.e. a node that reports "up" with no CAN socket behind it.
    if (!can_intf_.is_initialized()) {
        RCLCPP_ERROR(node_->get_logger(),
            "CAN interface '%s' never came up (shutdown requested); failing init", interface.c_str());
        return false;
    }

    if (!sub_evt_.init(event_loop, std::bind(&ODriveCanNode::ctrl_msg_callback, this))) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to initialize subscriber event");
        return false;
    }
    if (!srv_evt_.init(event_loop, std::bind(&ODriveCanNode::request_state_callback, this))) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to initialize service event");
        return false;
    }
    if (!srv_clear_errors_evt_.init(event_loop, std::bind(&ODriveCanNode::request_clear_errors_callback, this))) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to initialize clear errors service event");
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "node_id: %d", node_id_);
    RCLCPP_INFO(node_->get_logger(), "interface: %s", interface.c_str());
    return true;
}

void ODriveCanNode::recv_callback(const can_frame& frame) {
    if (((frame.can_id >> 5) & 0x3F) != node_id_) return;

    switch (frame.can_id & 0x1F) {
        case kHeartbeat: {
            if (!verify_length("kHeartbeat", 8, frame.can_dlc)) break;
            std::lock_guard<std::mutex> guard(ctrl_stat_mutex_);
            ctrl_stat_.active_errors         = read_le<uint32_t>(frame.data + 0);
            ctrl_stat_.axis_state            = read_le<uint8_t>(frame.data + 4);
            ctrl_stat_.procedure_result      = read_le<uint8_t>(frame.data + 5);
            ctrl_stat_.trajectory_done_flag  = read_le<bool>(frame.data + 6);
            ctrl_pub_flag_ |= 0b0001;
            fresh_heartbeat_.notify_one();
            break;
        }
        case kGetError: {
            if (!verify_length("kGetError", 8, frame.can_dlc)) break;
            std::lock_guard<std::mutex> guard(odrv_stat_mutex_);
            odrv_stat_.active_errors = read_le<uint32_t>(frame.data + 0);
            odrv_stat_.disarm_reason = read_le<uint32_t>(frame.data + 4);
            odrv_pub_flag_ |= 0b001;
            break;
        }
        case kGetEncoderEstimates: {
            if (!verify_length("kGetEncoderEstimates", 8, frame.can_dlc)) break;
            std::lock_guard<std::mutex> guard(ctrl_stat_mutex_);
            ctrl_stat_.pos_estimate = read_le<float>(frame.data + 0);
            ctrl_stat_.vel_estimate = read_le<float>(frame.data + 4);
            ctrl_pub_flag_ |= 0b0010;
            break;
        }
        case kGetIq: {
            if (!verify_length("kGetIq", 8, frame.can_dlc)) break;
            std::lock_guard<std::mutex> guard(ctrl_stat_mutex_);
            ctrl_stat_.iq_setpoint = read_le<float>(frame.data + 0);
            ctrl_stat_.iq_measured = read_le<float>(frame.data + 4);
            ctrl_pub_flag_ |= 0b0100;
            break;
        }
        case kGetTemp: {
            if (!verify_length("kGetTemp", 8, frame.can_dlc)) break;
            std::lock_guard<std::mutex> guard(odrv_stat_mutex_);
            odrv_stat_.fet_temperature   = read_le<float>(frame.data + 0);
            odrv_stat_.motor_temperature = read_le<float>(frame.data + 4);
            odrv_pub_flag_ |= 0b010;
            break;
        }
        case kGetBusVoltageCurrent: {
            if (!verify_length("kGetBusVoltageCurrent", 8, frame.can_dlc)) break;
            std::lock_guard<std::mutex> guard(odrv_stat_mutex_);
            odrv_stat_.bus_voltage = read_le<float>(frame.data + 0);
            odrv_stat_.bus_current = read_le<float>(frame.data + 4);
            odrv_pub_flag_ |= 0b100;
            break;
        }
        case kGetTorques: {
            if (!verify_length("kGetTorques", 8, frame.can_dlc)) break;
            std::lock_guard<std::mutex> guard(ctrl_stat_mutex_);
            ctrl_stat_.torque_target   = read_le<float>(frame.data + 0);
            ctrl_stat_.torque_estimate = read_le<float>(frame.data + 4);
            ctrl_pub_flag_ |= 0b1000;
            break;
        }
        case kSetAxisState:
        case kSetControllerMode:
        case kSetInputPos:
        case kSetInputVel:
        case kSetInputTorque:
        case kClearErrors: {
            break; // Ignore commands coming from another master/host on the bus
        }
        default: {
            RCLCPP_WARN(node_->get_logger(), "Received unused message: ID = 0x%x", (frame.can_id & 0x1F));
            break;
        }
    }

    if (ctrl_pub_flag_ == 0b1111) {
        ctrl_publisher_->publish(ctrl_stat_);
        ctrl_pub_flag_ = 0;
    }

    if (odrv_pub_flag_ == 0b111) {
        odrv_publisher_->publish(odrv_stat_);
        odrv_pub_flag_ = 0;
    }
}

void ODriveCanNode::subscriber_callback(const ControlMessage::SharedPtr msg) {
    std::lock_guard<std::mutex> guard(ctrl_msg_mutex_);
    ctrl_msg_ = *msg;
    sub_evt_.set();
}

void ODriveCanNode::service_callback(const AxisState::Request::SharedPtr request,
                                     AxisState::Response::SharedPtr response) {
    {
        std::unique_lock<std::mutex> guard(axis_state_mutex_);
        axis_state_ = request->axis_requested_state;
        RCLCPP_INFO(node_->get_logger(), "requesting axis state: %d", axis_state_);
    }
    srv_evt_.set();

    // Wait for at least 1 second for a new heartbeat to arrive.
    // If the requested state is something other than CLOSED_LOOP_CONTROL, also
    // wait for the procedure to complete (procedure_result != BUSY).
    std::unique_lock<std::mutex> guard(ctrl_stat_mutex_); // define lock for controller status
    auto call_time = std::chrono::steady_clock::now();
    fresh_heartbeat_.wait(guard, [this, &call_time, &request]() {
        bool is_busy               = this->ctrl_stat_.procedure_result == ODrive6ProcedureResult::PROCEDURE_RESULT_BUSY;
        bool requested_closed_loop = request->axis_requested_state == ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL;
        bool minimum_time_passed  = (std::chrono::steady_clock::now() - call_time >= std::chrono::seconds(1));
        return (requested_closed_loop || !is_busy) && minimum_time_passed;
    });

    response->axis_state       = ctrl_stat_.axis_state;
    response->active_errors    = ctrl_stat_.active_errors;
    response->procedure_result = ctrl_stat_.procedure_result;
}

void ODriveCanNode::service_clear_errors_callback(const Empty::Request::SharedPtr /*request*/,
                                                 Empty::Response::SharedPtr /*response*/) {
    RCLCPP_INFO(node_->get_logger(), "clearing errors");
    srv_clear_errors_evt_.set();
}

void ODriveCanNode::request_state_callback() {
    uint32_t axis_state;
    {
        std::unique_lock<std::mutex> guard(axis_state_mutex_);
        axis_state = axis_state_;
    }

    struct can_frame frame;

    if (axis_state != 0) {
        // Clear errors if requested state is not IDLE
        frame.can_id = node_id_ << 5 | kClearErrors;
        write_le<uint8_t>(0, frame.data);
        frame.can_dlc = 1;
        send_can_frame_log(frame,"CLEAR_ERRORS");
    }

    // Set state
    frame.can_id = node_id_ << 5 | kSetAxisState;
    write_le<uint32_t>(axis_state, frame.data);
    frame.can_dlc = 4;
    send_can_frame_log(frame,"AXIS_STATE");
}

void ODriveCanNode::request_clear_errors_callback() {
    struct can_frame frame = {};
    frame.can_id = node_id_ << 5 | kClearErrors;
    write_le<uint8_t>(0, frame.data);
    frame.can_dlc = 1;
    send_can_frame_log(frame,"CLEAR_ERRORS");
}

void ODriveCanNode::ctrl_msg_callback() {

    uint32_t control_mode;
    struct can_frame frame;
    frame.can_id = node_id_ << 5 | kSetControllerMode;
    {
        std::lock_guard<std::mutex> guard(ctrl_msg_mutex_);
        write_le<uint32_t>(ctrl_msg_.control_mode, frame.data);
        write_le<uint32_t>(ctrl_msg_.input_mode,   frame.data + 4);
        control_mode = ctrl_msg_.control_mode;
    }
    frame.can_dlc = 8;
    send_can_frame_log(frame,"CONTROLLER_MODE");

    frame = can_frame{};
    switch (control_mode) {
        case ControlMode::kVoltageControl: {
            RCLCPP_ERROR(node_->get_logger(), "Voltage Control Mode (0) is not currently supported");
            return;
        }
        case ControlMode::kTorqueControl: {
            RCLCPP_DEBUG(node_->get_logger(), "input_torque");
            frame.can_id = node_id_ << 5 | kSetInputTorque;
            std::lock_guard<std::mutex> guard(ctrl_msg_mutex_);
            write_le<float>(ctrl_msg_.input_torque, frame.data);
            frame.can_dlc = 4;
            break;
        }
        case ControlMode::kVelocityControl: {
            RCLCPP_DEBUG(node_->get_logger(), "input_vel");
            frame.can_id = node_id_ << 5 | kSetInputVel;
            std::lock_guard<std::mutex> guard(ctrl_msg_mutex_);
            write_le<float>(ctrl_msg_.input_vel,    frame.data);
            write_le<float>(ctrl_msg_.input_torque, frame.data + 4);
            frame.can_dlc = 8;
            break;
        }
        case ControlMode::kPositionControl: {
            RCLCPP_DEBUG(node_->get_logger(), "input_pos");
            frame.can_id = node_id_ << 5 | kSetInputPos;
            std::lock_guard<std::mutex> guard(ctrl_msg_mutex_);
            write_le<float>(ctrl_msg_.input_pos,  frame.data);
            write_le<int8_t>(((int8_t)((ctrl_msg_.input_vel) * 1000)),    frame.data + 4);
            write_le<int8_t>(((int8_t)((ctrl_msg_.input_torque) * 1000)), frame.data + 6);
            frame.can_dlc = 8;
            break;
        }
        default:
            RCLCPP_ERROR(node_->get_logger(), "unsupported control_mode: %d", control_mode);
            return;
    }

    send_can_frame_log(frame,"INPUT_CMD");
}

inline bool ODriveCanNode::verify_length(const std::string& name, uint8_t expected, uint8_t length) {
    bool valid = expected == length;
    RCLCPP_DEBUG(node_->get_logger(), "received %s", name.c_str());
    if (!valid) RCLCPP_WARN(node_->get_logger(), "Incorrect %s frame length: %d != %d", name.c_str(), length, expected);
    return valid;
}
