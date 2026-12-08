#include "odrive_can_node.hpp"

#include "byte_swap.hpp"
#include "epoll_event_loop.hpp"
#include "odrive_enums.h"

#include <chrono>
#include <functional>

// ROS 2 (Jazzy) port — hardware-ladder §5 step H3. The body below is the ROS 2 original at
// `6386bf7871ec495c74f9a6d37de1fd6fa3bfdece` in the reference clone
// (`striga/scratch-h3-orig/ros_odrive`, `odrive_node/src/odrive_can_node.cpp`); the ROS 1 copy
// this package carried (`a30a1be…`, "backport to ros1") differs only in the graph layer plus the
// items listed in `team/epic/epic-1-ros2/acceptance/H3/run.md`. Protocol behaviour — command ids,
// little-endian field packing, the publish-on-complete masks (0b1111 / 0b111) and the service
// wait rule — is unchanged in both directions.
//
// Names that differ from the ROS 2 original because of local drift that predates the backport
// and is kept: the enum is `CmdId6` here (upstream: `CmdId`) and the firmware enums come from
// `odrive_enums.h` as `ODrive6*` / `ODriveAxisState` (upstream: `ODrive*`), both consequences of
// this tree carrying `can_simple_messages_5.hpp`/`_6.hpp` instead of upstream's single
// `can_simple_messages.hpp`.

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

// 11-bit identifiers: the id is `node_id_ << 5 | cmd` and the receive filter below reads the node
// half back as `(can_id >> 5) & 0x3F`, so 0..63 is the whole addressable set. The ROS 2 original
// bounded the value only by the parameter's declared type (`uint16_t`); the ROS 1 copy that this
// port replaces bounded it with `reinterpret_cast<int&>(node_id_)`, writing four bytes into a
// two-byte member. The explicit check is H3's, not upstream's.
constexpr uint16_t kNodeIdMax = 0x3F;

ODriveCanNode::ODriveCanNode(const std::string& node_name) : rclcpp::Node(node_name) {
    declare_parameter<std::string>("interface", "can0");
    declare_parameter<uint16_t>("node_id", 0);
    declare_parameter<bool>("axis_idle_on_shutdown", false);

    // KeepAll QoS as in the ROS 2 original. Its service call carried an
    // `#if RCLCPP_VERSION_MAJOR >= 18` branch (Jazzy and later pass the QoS object, older
    // rclcpp wanted `get_rmw_qos_profile()`); this branch targets the rclcpp the dev image
    // installs, so only the current spelling is compiled here.
    rclcpp::QoS ctrl_stat_qos(rclcpp::KeepAll{});
    ctrl_publisher_ = create_publisher<ControllerStatus>("controller_status", ctrl_stat_qos);

    rclcpp::QoS odrv_stat_qos(rclcpp::KeepAll{});
    odrv_publisher_ = create_publisher<ODriveStatus>("odrive_status", odrv_stat_qos);

    rclcpp::QoS ctrl_msg_qos(rclcpp::KeepAll{});
    subscriber_ = create_subscription<ControlMessage>("control_message", ctrl_msg_qos,
        std::bind(&ODriveCanNode::subscriber_callback, this, _1));

    rclcpp::QoS srv_qos(rclcpp::KeepAll{});
    service_ = create_service<AxisState>("request_axis_state",
        std::bind(&ODriveCanNode::service_callback, this, _1, _2), srv_qos);
    service_clear_errors_ = create_service<Empty>("clear_errors",
        std::bind(&ODriveCanNode::service_clear_errors_callback, this, _1, _2), srv_qos);
}

void ODriveCanNode::deinit() {
    if (axis_idle_on_shutdown_) {
        struct can_frame frame = {};
        frame.can_id = node_id_ << 5 | kSetAxisState;
        write_le<uint32_t>(ODriveAxisState::AXIS_STATE_IDLE, frame.data);
        frame.can_dlc = 4;
        can_intf_.send_can_frame(frame);
    }

    // H3 fix, not upstream's: the original (and the ROS 1 copy) tear down two of the three
    // EpollEvents that init() creates, leaving the clear-errors eventfd and its epoll
    // registration alive after shutdown.
    sub_evt_.deinit();
    srv_evt_.deinit();
    srv_clear_errors_evt_.deinit();
    can_intf_.deinit();
}

bool ODriveCanNode::init(EpollEventLoop* event_loop) {
    const std::string interface = get_parameter("interface").as_string();
    const int64_t requested_node_id = get_parameter("node_id").as_int();
    if (requested_node_id < 0 || requested_node_id > static_cast<int64_t>(kNodeIdMax)) {
        RCLCPP_ERROR(get_logger(), "node_id %ld is outside the addressable range 0..%d",
            static_cast<long>(requested_node_id), kNodeIdMax);
        return false;
    }
    node_id_ = static_cast<uint16_t>(requested_node_id);
    axis_idle_on_shutdown_ = get_parameter("axis_idle_on_shutdown").as_bool();

    // One attempt, and init() reports the failure: the ROS 2 original does this, and it is what
    // the brief's D5 rule wants (a link that is not there fails the start; the supervisor is the
    // one that retries — `respawn=True` for the ros_control node, and this executable's host
    // exits 1). The ROS 1 copy had added a 3 Hz retry loop here, whose comment said "1 Hz"; that
    // loop is a backport-era local addition and is not carried back.
    if (!can_intf_.init(interface, event_loop,
        std::bind(&ODriveCanNode::recv_callback, this, _1))) {
        RCLCPP_ERROR(get_logger(), "Failed to initialize socket can interface: %s", interface.c_str());
        return false;
    }
    if (!sub_evt_.init(event_loop, std::bind(&ODriveCanNode::ctrl_msg_callback, this))) {
        RCLCPP_ERROR(get_logger(), "Failed to initialize subscriber event");
        return false;
    }
    if (!srv_evt_.init(event_loop, std::bind(&ODriveCanNode::request_state_callback, this))) {
        RCLCPP_ERROR(get_logger(), "Failed to initialize service event");
        return false;
    }
    if (!srv_clear_errors_evt_.init(event_loop, std::bind(&ODriveCanNode::request_clear_errors_callback, this))) {
        RCLCPP_ERROR(get_logger(), "Failed to initialize clear errors service event");
        return false;
    }
    RCLCPP_INFO(get_logger(), "node_id: %d", node_id_);
    RCLCPP_INFO(get_logger(), "interface: %s", interface.c_str());
    return true;
}

void ODriveCanNode::recv_callback(const can_frame& frame) {
    if (((frame.can_id >> 5) & 0x3F) != node_id_) return;

    switch (frame.can_id & 0x1F) {
        case kHeartbeat: {
            if (!verify_length("kHeartbeat", 8, frame.can_dlc)) break;
            std::lock_guard<std::mutex> guard(ctrl_stat_mutex_);
            ctrl_stat_.active_errors        = read_le<uint32_t>(frame.data + 0);
            ctrl_stat_.axis_state           = read_le<uint8_t>(frame.data + 4);
            ctrl_stat_.procedure_result     = read_le<uint8_t>(frame.data + 5);
            ctrl_stat_.trajectory_done_flag = read_le<bool>(frame.data + 6);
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
            break;  // Ignore commands coming from another master/host on the bus
        }
        default: {
            RCLCPP_WARN(get_logger(), "Received unused message: ID = 0x%x", (frame.can_id & 0x1F));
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
        RCLCPP_INFO(get_logger(), "requesting axis state: %d", axis_state_);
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
        bool minimum_time_passed   = (std::chrono::steady_clock::now() - call_time >= std::chrono::seconds(1));
        return (requested_closed_loop || !is_busy) && minimum_time_passed;
    });

    response->axis_state        = ctrl_stat_.axis_state;
    response->active_errors     = ctrl_stat_.active_errors;
    response->procedure_result  = ctrl_stat_.procedure_result;
}

void ODriveCanNode::service_clear_errors_callback(const Empty::Request::SharedPtr /*request*/,
                                                 Empty::Response::SharedPtr /*response*/) {
    RCLCPP_INFO(get_logger(), "clearing errors");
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
        can_intf_.send_can_frame(frame);
    }

    // Set state
    frame.can_id = node_id_ << 5 | kSetAxisState;
    write_le<uint32_t>(axis_state, frame.data);
    frame.can_dlc = 4;
    can_intf_.send_can_frame(frame);
}

void ODriveCanNode::request_clear_errors_callback() {
    struct can_frame frame = {};
    frame.can_id = node_id_ << 5 | kClearErrors;
    write_le<uint8_t>(0, frame.data);
    frame.can_dlc = 1;
    can_intf_.send_can_frame(frame);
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
    can_intf_.send_can_frame(frame);

    frame = can_frame{};
    switch (control_mode) {
        case ControlMode::kVoltageControl: {
            RCLCPP_ERROR(get_logger(), "Voltage Control Mode (0) is not currently supported");
            return;
        }
        case ControlMode::kTorqueControl: {
            RCLCPP_DEBUG(get_logger(), "input_torque");
            frame.can_id = node_id_ << 5 | kSetInputTorque;
            std::lock_guard<std::mutex> guard(ctrl_msg_mutex_);
            write_le<float>(ctrl_msg_.input_torque, frame.data);
            frame.can_dlc = 4;
            break;
        }
        case ControlMode::kVelocityControl: {
            RCLCPP_DEBUG(get_logger(), "input_vel");
            frame.can_id = node_id_ << 5 | kSetInputVel;
            std::lock_guard<std::mutex> guard(ctrl_msg_mutex_);
            write_le<float>(ctrl_msg_.input_vel,    frame.data);
            write_le<float>(ctrl_msg_.input_torque, frame.data + 4);
            frame.can_dlc = 8;
            break;
        }
        case ControlMode::kPositionControl: {
            RCLCPP_DEBUG(get_logger(), "input_pos");
            frame.can_id = node_id_ << 5 | kSetInputPos;
            std::lock_guard<std::mutex> guard(ctrl_msg_mutex_);
            write_le<float>(ctrl_msg_.input_pos,  frame.data);
            write_le<int8_t>(((int8_t)((ctrl_msg_.input_vel) * 1000)),    frame.data + 4);
            write_le<int8_t>(((int8_t)((ctrl_msg_.input_torque) * 1000)), frame.data + 6);
            frame.can_dlc = 8;
            break;
        }
        default:
            RCLCPP_ERROR(get_logger(), "unsupported control_mode: %d", control_mode);
            return;
    }

    can_intf_.send_can_frame(frame);
}

inline bool ODriveCanNode::verify_length(const std::string& name, uint8_t expected, uint8_t length) {
    bool valid = expected == length;
    RCLCPP_DEBUG(get_logger(), "received %s", name.c_str());
    if (!valid) RCLCPP_WARN(get_logger(), "Incorrect %s frame length: %d != %d", name.c_str(), length, expected);
    return valid;
}
