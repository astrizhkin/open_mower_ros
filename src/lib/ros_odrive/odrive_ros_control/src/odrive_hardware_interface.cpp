#include "odrive_hardware_interface.hpp"

#include "can_error_formatter.hpp"
#include "can_helpers.hpp"
#include "can_simple_messages_5.hpp"
#include "odrive_enums.h"

#include "pluginlib/class_list_macros.hpp"

#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <cmath>
#include <string>
#include <utility>

#include <linux/can/error.h>

// ROS 2 (Jazzy) port of the ODrive ros_control plugin — hardware-ladder §5 step H3, brief
// h3-brief-2026-12-08.md §3.1/§3.2. The wire protocol, the init/retry/degrade state machine, the
// status-publish masks and timeouts, and the CAN error-frame accounting are carried over
// unchanged from the ROS 1 file at base; the graph and ros_control layers are the ones the
// installed 4.50.0 headers define (see the header's migration note).
//
// WIRE NAMES, re-derived (AGENTS.md "Wire names"): in ROS 1 the two status publishers and the
// `sdo` service were advertised on the plugin's per-instance private handle
// (`robot_hw_nh`), so their wire names were `/odrive_driver/odrive_status`,
// `/odrive_driver/controller_status`, `/odrive_driver/sdo` — the prefix was the launch node
// name from `_odrive_can4x4.launch:8-12`, never a literal in this file. Here they are relative
// names on the component's own rclcpp node, whose name comes from the `<hardware name="…">` of
// the robot description; the prefix is therefore the hardware name, and the tier-2 gate reads
// the spelling off the live graph rather than asserting it from this file. The consumer side of
// those two names is `src/mower_comms/ODriveDrive.hpp:15-23` (documented in
// `src/mower_comms/README.md:106`), and that package is `ros1-not-built`, so the pair is inert
// today — recorded as a note about the H6 port, not as a defect in this one.

// The member definitions below are inside the class's own namespace: `using namespace` here
// would put them at global scope, which g++ only accepts with -fpermissive and which MSVC
// rejects outright.
namespace odrive_ros_control {

static constexpr double STATUS_TIMEOUT_SEC   = 1.0;
static constexpr double HEARTBEAT_TIMEOUT_SEC = 0.5;
static constexpr double INIT_DELAY_SEC        = 2.0;
static constexpr double INIT_CONFIRM_SEC      = 0.5;
static constexpr uint32_t INIT_RETRY_LIMIT    = 5;
static constexpr double SEND_FAIL_COOLDOWN    = 0.2;

namespace {
// The interface key spelling used by the framework's handles: the prefix of a joint interface
// is the joint name, so `InterfaceDescription::get_name()` is "<joint>/<interface>"
// (hardware_info.hpp:326-355 at the installed headers).
std::string interface_key(const std::string& joint, const std::string& interface) {
    return joint + "/" + interface;
}

// The "never happened yet" stamp. ROS 1 compared against `ros::Time::ZERO`; an rclcpp::Time
// carries a time *source*, so the sentinel is compared by value instead of by construction, and
// every subtraction below is guarded on it: `(time - rclcpp::Time(0))` of a different source
// throws ("invalid time sources"), which in a control loop would take the process down.
bool stamp_unset(const rclcpp::Time& stamp) { return stamp.nanoseconds() == 0; }
}  // namespace

ODriveHardwareInterface::~ODriveHardwareInterface() {
    active_ = false;
    for (auto& axis : axes_) {
        set_axis_command_mode(axis);
    }
    can_intf_.deinit();
}

hardware_interface::CallbackReturn ODriveHardwareInterface::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
    // The framework's own init has to run first: it validates the description, stores the
    // HardwareInfo and creates the interface storage (and the component node). Skipping it, as an
    // early draft of this port did, leaves `has_state`/`set_state` with nothing to look up and
    // `get_node()` empty. Upstream's ROS 2 original has this call at 6386bf7
    // (`odrive_ros2_control/src/odrive_hardware_interface.cpp`, on_init), with the 4.50 signature
    // swap being the §3.1 migration step.
    if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
        return CallbackReturn::ERROR;
    }
    info_ = get_hardware_info();
    executor_ = params.executor;

    // Parameters come from the description's <parameters> block (hardware_parameters) and from
    // each joint's <param> entries (ComponentInfo::parameters). This version has no path that
    // folds the controller-manager node's parameters into the component (measured: no
    // parameter-import helper in the installed hardware_interface/controller_manager headers),
    // which is why the 4-joint description under
    // src/lib/ros_odrive/odrive_ros_control/description/ is the parameter home for H3.
    auto param_it = info_.hardware_parameters.find("can");
    can_intf_name_ = (param_it != info_.hardware_parameters.end()) ? param_it->second : "can0";

    if (info_.joints.empty()) {
        RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] no joints declared for hardware '%s'", info_.name.c_str());
        return CallbackReturn::ERROR;
    }

    for (const auto& joint : info_.joints) {
        auto node_id_it = joint.parameters.find("node_id");
        if (node_id_it == joint.parameters.end()) {
            RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                "[odrive_hi] node_id not declared for joint '%s'", joint.name.c_str());
            return CallbackReturn::ERROR;
        }
        int node_id = 0;
        try {
            node_id = std::stoi(node_id_it->second);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                "[odrive_hi] node_id '%s' for joint '%s' is not an integer: %s",
                node_id_it->second.c_str(), joint.name.c_str(), e.what());
            return CallbackReturn::ERROR;
        }
        if (node_id < 0 || node_id > 0x3F) {
            // 11-bit ids: `node_id_ << 5 | cmd`, and the dispatch below reads the node half
            // back with `frame.can_id >> 5`.
            RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                "[odrive_hi] node_id %d for joint '%s' is outside the addressable range 0..63",
                node_id, joint.name.c_str());
            return CallbackReturn::ERROR;
        }
        axes_.emplace_back(&can_intf_, static_cast<uint32_t>(node_id), joint.name);
    }

    RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
        "[odrive_hi] %zu axes declared for hardware '%s' (CAN interface '%s')",
        axes_.size(), info_.name.c_str(), can_intf_name_.c_str());

    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ODriveHardwareInterface::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    auto node = get_node();
    if (!node) {
        RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] no node available for the hardware component");
        return CallbackReturn::ERROR;
    }

    // Relative names: the ROS 1 wire prefix was the launch node name (see the file header), and
    // here it is the component node's name, which the description's <hardware name="…"> sets.
    // Wire-name decision, made deliberately (the "private handle" case in AGENTS.md). In ROS 1
    // these endpoints lived on the plugin instance's private NodeHandle, so their wire names were
    // `/odrive_driver/odrive_status`, `/odrive_driver/controller_status`,
    // `/odrive_driver/sdo`: the prefix was never written into a literal, it was the node's name.
    // A bare relative name in rcl resolves against the node's *namespace*, not its name - measured
    // on the live graph, where the first tier-3 run showed `/odrive_status` while
    // `ros2 node list` showed `/odrive_driver`. So the prefix is re-derived here from the
    // component node's own name, which the description's `ros2_control name=` provides (see
    // description/odrive4x4.urdf), and the pair is proven at runtime in the tier-3 suite.
    const std::string endpoint_prefix = std::string("/") + node->get_name();

    odrv_publisher_ = node->create_publisher<odrive_can::msg::ODriveStatus>(
        endpoint_prefix + "/odrive_status", 10);
    ctrl_publisher_ = node->create_publisher<odrive_can::msg::ControllerStatus>(
        endpoint_prefix + "/controller_status", 10);
    sdo_service_ = node->create_service<odrive_ros_control::srv::SDO>(
        endpoint_prefix + "/sdo", std::bind(&ODriveHardwareInterface::sdo_service_callback, this,
            std::placeholders::_1, std::placeholders::_2));

    if (!can_intf_.init(can_intf_name_, &event_loop_,
        std::bind(&ODriveHardwareInterface::on_can_msg, this, std::placeholders::_1))) {
        RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] Failed to initialize SocketCAN on %s", can_intf_name_.c_str());
        // Brief §1/D5 decision point: FAILURE, not ERROR. A missing CAN link is retryable — the
        // interface can appear after the process starts (vcan, or a link coming up after a
        // supervisor restart) and the same transition can be attempted again — whereas a
        // malformed description (the on_init failures) can never be repaired by retrying.
        // The product bring-up keeps its D5 shape either way: this line is the fail-fast marker
        // and `respawn=True` in `_odrive_can4x4.launch.py:33` is the supervisor that retries.
        return CallbackReturn::FAILURE;
    }

    RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
        "[odrive_hi] Initialized SocketCAN on %s", can_intf_name_.c_str());

    // The component's endpoints (the `sdo` service above all) are only answerable if its node is
    // in an executor that is spinning. Measured here rather than read off the headers: the
    // ResourceManager adds the component node itself when it is handed an executor in
    // ResourceManagerParams, and calling `add_node` again from here aborts on_configure with
    // "Node '/odrive_driver' has already been added to an executor" (first tier-3 run,
    // acceptance/H3). So the component does not add it; it only reports the case where nobody
    // did, which is what the host in src/main.cpp is written to avoid.
    if (executor_.lock() == nullptr) {
        RCLCPP_WARN(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] no executor handle for the hardware component; the 'sdo' service will "
            "not be serviced");
    }

    active_ = true;
    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ODriveHardwareInterface::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    active_ = true;
    // Zero the commanded values of every declared command interface before any controller can
    // claim them, so activation cannot leave a stale setpoint on the bus.
    for (const auto& joint : info_.joints) {
        for (const auto& command : joint.command_interfaces) {
            const std::string key = interface_key(joint.name, command.name);
            if (has_command(key)) {
                set_command(key, 0.0);
            }
        }
    }
    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ODriveHardwareInterface::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    active_ = false;
    for (auto& axis : axes_) {
        axis.pos_input_enabled_ = false;
        axis.vel_input_enabled_ = false;
        axis.torque_input_enabled_ = false;
        set_axis_command_mode(axis);   // active_ == false path: sends AXIS_STATE_IDLE
    }
    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ODriveHardwareInterface::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    active_ = false;
    can_intf_.deinit();
    odrv_publisher_.reset();
    ctrl_publisher_.reset();
    sdo_service_.reset();
    return CallbackReturn::SUCCESS;
}

hardware_interface::return_type ODriveHardwareInterface::prepare_command_mode_switch(
    const std::vector<std::string>& start_interfaces,
    const std::vector<std::string>& stop_interfaces) {
    pending_mode_changes_.clear();

    auto collect = [&](const std::vector<std::string>& keys, bool enable) {
        for (const auto& key : keys) {
            const auto slash = key.find('/');
            if (slash == std::string::npos) {
                RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                    "[odrive_hi] command interface key '%s' is not '<joint>/<interface>'",
                    key.c_str());
                return false;
            }
            const std::string joint = key.substr(0, slash);
            const std::string iface = key.substr(slash + 1);
            Axis* axis = find_axis(joint);
            if (axis == nullptr) {
                RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                    "[odrive_hi] command interface key '%s' names no axis of this hardware",
                    key.c_str());
                return false;
            }
            int kind = -1;
            if (iface == hardware_interface::HW_IF_POSITION) kind = 0;
            else if (iface == hardware_interface::HW_IF_VELOCITY) kind = 1;
            else if (iface == hardware_interface::HW_IF_EFFORT ||
                     iface == hardware_interface::HW_IF_TORQUE) kind = 2;
            if (kind < 0) {
                RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                    "[odrive_hi] interface '%s' of joint '%s' is not one this hardware drives "
                    "(position, velocity, effort, torque)", iface.c_str(), joint.c_str());
                return false;
            }
            const size_t axis_index = static_cast<size_t>(axis - &axes_[0]);
            pending_mode_changes_.emplace_back(axis_index, enable ? kind : -kind - 10);
        }
        return true;
    };

    if (!collect(stop_interfaces, false) || !collect(start_interfaces, true)) {
        return return_type::ERROR;
    }
    return return_type::OK;
}

hardware_interface::return_type ODriveHardwareInterface::perform_command_mode_switch(
    const std::vector<std::string>& /*start_interfaces*/,
    const std::vector<std::string>& /*stop_interfaces*/) {
    // The ROS 1 form walked `std::list<ControllerInfo>` and matched
    // `hardware_interface::VelocityJointInterface` resource names (`doSwitch`, base `:347-396`);
    // 4.50.0 hands the interface keys directly, which is the same information without the
    // controller-type strings.
    for (const auto& change : pending_mode_changes_) {
        const size_t axis_index = change.first;
        const int kind = change.second;
        if (axis_index >= axes_.size()) {
            continue;
        }
        Axis& axis = axes_[axis_index];
        bool mode_switch = false;
        const bool enable = kind >= 0;
        const int which = enable ? kind : -(kind + 10);
        switch (which) {
            case 0: axis.pos_input_enabled_    = enable; mode_switch = true; break;
            case 1: axis.vel_input_enabled_    = enable; mode_switch = true; break;
            case 2: axis.torque_input_enabled_ = enable; mode_switch = true; break;
            default: break;
        }
        RCLCPP_INFO(rclcpp::get_logger("odrive_hi"), "[odrive_hi] mode switch '%s' -> %s",
            axis.joint_name_.c_str(), enable ? "claimed" : "released");
        if (mode_switch) {
            set_axis_command_mode(axis);
        }
    }
    pending_mode_changes_.clear();
    return return_type::OK;
}

hardware_interface::return_type ODriveHardwareInterface::read(
    const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
    timestamp_ = time;
    while (can_intf_.read_nonblocking()) {
        // drain all pending CAN messages
    }

    for (auto& axis : axes_) {
        // SDO timeout check
        if (axis.sdo_transaction_ &&
            axis.sdo_transaction_->sdo_state_ == SDOTransaction::SDO_WAITING &&
            (time - axis.sdo_transaction_->sdo_timeout_start_).seconds() >
                axis.sdo_transaction_->sdo_timeout_sec_) {
            axis.sdo_transaction_->sdo_state_ = SDOTransaction::SDO_TIMEOUT;
            axis.sdo_transaction_->sdo_cv_.notify_one();
        }

        //init time for first timout
        if (stamp_unset(axis.odrv_sent_status_stamp_)) {
            axis.odrv_sent_status_stamp_ = time;
        }
        if (stamp_unset(axis.ctrl_sent_status_stamp_)) {
            axis.ctrl_sent_status_stamp_ = time;
        }

        // --- ODriveStatus ---
        bool odrv_complete = (axis.odrv_pub_flag_ == 0b111);

        bool connected_now = !stamp_unset(axis.last_heartbeat_stamp_) &&
                             (time - axis.last_heartbeat_stamp_).seconds() < HEARTBEAT_TIMEOUT_SEC;
        bool prev_connected_state = axis.connected;
        axis.connected = connected_now;

        if (!connected_now) {
            axis.init_state_ = Axis::INIT_IDLE;
            if (prev_connected_state) {
                RCLCPP_WARN(rclcpp::get_logger("odrive_hi"),
                    "[odrive_hi] '%s': disconnected, no heartbeat for %.1fs",
                    axis.joint_name_.c_str(),
                    stamp_unset(axis.last_heartbeat_stamp_)
                        ? -1.0 : (time - axis.last_heartbeat_stamp_).seconds());
            } else {
                RCLCPP_WARN_THROTTLE(rclcpp::get_logger("odrive_hi"), *get_clock(), 10000,
                    "[odrive_hi] '%s': still disconnected, no heartbeat for %.1fs",
                    axis.joint_name_.c_str(),
                    stamp_unset(axis.last_heartbeat_stamp_)
                        ? -1.0 : (time - axis.last_heartbeat_stamp_).seconds());
            }
        } else {
            if (!prev_connected_state) {
                RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
                    "[odrive_hi] '%s': axis connected, axis state %d, axis error 0x%x",
                    axis.joint_name_.c_str(), axis.axis_state_, axis.axis_errors_);
                //init stamps with current time so we can collect mesages after connection
                axis.ctrl_sent_status_stamp_ = time;
                axis.odrv_sent_status_stamp_ = time;
                axis.init_start_time_ = time;
                axis.init_retry_count_ = 0;
                axis.init_state_ = Axis::INIT_DELAY;
            }
        }

        // State interfaces: the description declares which ones exist; the values move through
        // the framework's handles (set_state) instead of the ROS 1 member-backing vectors.
        for (const auto& joint : info_.joints) {
            if (joint.name != axis.joint_name_) {
                continue;
            }
            for (const auto& state : joint.state_interfaces) {
                const std::string key = interface_key(joint.name, state.name);
                if (!has_state(key)) {
                    continue;
                }
                if (state.name == hardware_interface::HW_IF_POSITION) {
                    set_state(key, axis.pos_estimate_);
                } else if (state.name == hardware_interface::HW_IF_VELOCITY) {
                    set_state(key, axis.vel_estimate_);
                } else if (state.name == hardware_interface::HW_IF_EFFORT) {
                    // Same backing the ROS 1 JointStateHandle used (base `:56-62` passed
                    // &axis.torque_target_ as the effort state) — kept for parity, and flagged
                    // in the H3 report as a candidate defect: the target, not the measured
                    // torque_estimate_, is what a consumer reads.
                    set_state(key, axis.torque_target_);
                } else if (state.name == hardware_interface::HW_IF_TORQUE) {
                    set_state(key, axis.torque_estimate_);
                }
            }
        }

        bool odrv_timeout  = (time - axis.odrv_sent_status_stamp_).seconds() > STATUS_TIMEOUT_SEC;

        if (odrv_complete || odrv_timeout) {
            odrive_can::msg::ODriveStatus msg;
            msg.header.stamp      = (axis.ctrl_pub_flag_ & 0b001) ?
                                                //has heartbeat
                                                axis.last_heartbeat_stamp_ :
                                                time;
            msg.header.frame_id   = axis.joint_name_;
            msg.connected         = axis.connected;
            msg.active_errors     = axis.axis_errors_;
            msg.disarm_reason     = axis.disarm_reason_;//do we need it?
            msg.fet_temperature   = axis.fet_temperature_;
            msg.motor_temperature = axis.motor_temperature_;
            msg.bus_voltage       = axis.bus_voltage_;
            msg.bus_current       = axis.bus_current_;

            odrv_publisher_->publish(msg);
            axis.odrv_pub_flag_   = 0;
            axis.odrv_sent_status_stamp_ = time;
        }

        // --- ControllerStatus ---
        bool ctrl_complete = (axis.ctrl_pub_flag_ == 0b0111);
        bool ctrl_timeout  = (time - axis.ctrl_sent_status_stamp_).seconds() > STATUS_TIMEOUT_SEC;

        if (ctrl_complete || ctrl_timeout) {
            odrive_can::msg::ControllerStatus msg;
            msg.header.stamp         =  (axis.ctrl_pub_flag_ & 0b0010) ?
                                            //has encoder estimates
                                            axis.last_encoder_estimates_stamp_ :
                                            (axis.ctrl_pub_flag_ & 0b0001) ?
                                                //has heartbeat
                                                axis.last_heartbeat_stamp_ :
                                                time;
            msg.header.frame_id      = axis.joint_name_;
            msg.connected            = axis.connected;
            msg.active_errors        = axis.axis_errors_;
            msg.axis_state           = axis.axis_state_;
            msg.procedure_result     = axis.procedure_result_;
            msg.trajectory_done_flag = axis.trajectory_done_flag_;
            msg.pos_estimate         = axis.pos_estimate_;
            msg.vel_estimate         = axis.vel_estimate_;
            msg.iq_setpoint          = axis.iq_setpoint_;
            msg.iq_measured          = axis.iq_measured_;
            //we don't receive periodically torque messages
            //msg.torque_target        = axis.torque_target_;
            //msg.torque_estimate      = axis.torque_estimate_;

            ctrl_publisher_->publish(msg);
            axis.ctrl_pub_flag_    = 0;
            axis.ctrl_sent_status_stamp_ = time;
        }
    }

    return return_type::OK;
}

hardware_interface::return_type ODriveHardwareInterface::write(
    const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
    // Global CAN bus cooldown — blocks all axis setpoints after a send failure
    bool cooldown_active = can_intf_.is_send_cooldown_active(SEND_FAIL_COOLDOWN);
    if (!cooldown_active && cooldown_frames_drop_ > 0) {
        RCLCPP_WARN(rclcpp::get_logger("odrive_hi"), "[odrive_hi] CAN cooldown droped %d frames",
            cooldown_frames_drop_);
        cooldown_frames_drop_ = 0;
    }
    for (auto& axis : axes_) {
        // Read the commanded values from the framework's handles. The ROS 1 driver read them
        // from member variables the JointHandles wrote into; 4.50.0 owns the storage.
        for (const auto& joint : info_.joints) {
            if (joint.name != axis.joint_name_) {
                continue;
            }
            for (const auto& command : joint.command_interfaces) {
                const std::string key = interface_key(joint.name, command.name);
                if (!has_command(key)) {
                    continue;
                }
                if (command.name == hardware_interface::HW_IF_POSITION) {
                    axis.pos_setpoint_ = get_command<double>(key);
                } else if (command.name == hardware_interface::HW_IF_VELOCITY) {
                    axis.vel_setpoint_ = get_command<double>(key);
                } else if (command.name == hardware_interface::HW_IF_EFFORT ||
                           command.name == hardware_interface::HW_IF_TORQUE) {
                    axis.torque_setpoint_ = get_command<double>(key);
                }
            }
        }

        // Init state machine
        init_steps(axis, time);

        if (!axis.connected) {
            continue;
        }

        // Motor error query
        query_errors(axis);

        // SDO request
        write_sdo(axis);

        // Skip setpoints while axis is still initializing
        if (axis.init_state_ != Axis::INIT_IDLE) {
            continue;
        }

        if (cooldown_active) {
            cooldown_frames_drop_++;
            continue;
        }

        // Setpoint command
        write_setpoint(axis);
    }

    return return_type::OK;
}

void ODriveHardwareInterface::init_steps(Axis& axis, const rclcpp::Time& time) {
    if (axis.init_state_ == Axis::INIT_DELAY) {
        if ((time - axis.init_start_time_).seconds() >= INIT_DELAY_SEC) {
            set_axis_command_mode(axis);
            axis.init_state_ = Axis::INIT_SENT;
        }
    } else if (axis.init_state_ == Axis::INIT_SENT) {
        if (axis.axis_state_ == AXIS_STATE_CLOSED_LOOP_CONTROL && axis.axis_errors_ == 0) {
            RCLCPP_WARN(rclcpp::get_logger("odrive_hi"), "[odrive_hi] '%s': init done",
                axis.joint_name_.c_str());
            axis.init_state_ = Axis::INIT_IDLE;
        } else if ((time - axis.init_start_time_).seconds() >= INIT_CONFIRM_SEC) {
            axis.init_retry_count_++;
            if (axis.init_retry_count_ >= INIT_RETRY_LIMIT) {
                RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                    "[odrive_hi] '%s': init failed after %u retries",
                    axis.joint_name_.c_str(), INIT_RETRY_LIMIT);
                axis.connected = false;
                axis.init_state_ = Axis::INIT_IDLE;
            } else {
                RCLCPP_WARN(rclcpp::get_logger("odrive_hi"), "[odrive_hi] '%s': init retry %u/%u",
                    axis.joint_name_.c_str(), axis.init_retry_count_, INIT_RETRY_LIMIT);
                axis.init_start_time_ = time;
                set_axis_command_mode(axis);
            }
        }
    }
}

void ODriveHardwareInterface::query_errors(Axis& axis) {
    if (axis.axis_errors_ != AXIS_ERROR_NONE && axis.axis_errors_ != AXIS_ERROR_WATCHDOG_TIMER_EXPIRED) {
        Request_Get_Motor_Error_msg_t msg;
        if (!axis.send_silent(msg)) {
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("odrive_hi"), *get_clock(), 1000,
                "[odrive_hi] Failed to request motor error. Node id=%d", axis.node_id_);
        }
    }
}

void ODriveHardwareInterface::write_setpoint(Axis& axis) {
    if (axis.pos_input_enabled_) {
        Set_Input_Pos_msg_t msg;
        msg.Input_Pos   = axis.pos_setpoint_ / (2 * M_PI);
        msg.Vel_FF      = axis.vel_input_enabled_    ? (axis.vel_setpoint_ / (2 * M_PI)) : 0.0f;
        msg.Torque_FF   = axis.torque_input_enabled_ ? axis.torque_setpoint_              : 0.0f;
        if (!axis.send_silent(msg)) {
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("odrive_hi"), *get_clock(), 1000,
                "[odrive_hi] Failed to send setpoint message. Node id=%d", axis.node_id_);
        }
    } else if (axis.vel_input_enabled_) {
        Set_Input_Vel_msg_t msg;
        msg.Input_Vel        = axis.vel_setpoint_ / (2 * M_PI);
        msg.Input_Torque_FF  = axis.torque_input_enabled_ ? axis.torque_setpoint_ : 0.0f;
        if (!axis.send_silent(msg)) {
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("odrive_hi"), *get_clock(), 1000,
                "[odrive_hi] Failed to send setpoint message. Node id=%d", axis.node_id_);
        }
    } else if (axis.torque_input_enabled_) {
        Set_Input_Torque_msg_t msg;
        msg.Input_Torque = axis.torque_setpoint_;
        if (!axis.send_silent(msg)) {
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("odrive_hi"), *get_clock(), 1000,
                "[odrive_hi] Failed to send setpoint message. Node id=%d", axis.node_id_);
        }
    }
    // no control enabled — don't send any setpoint and it is ok
}

void ODriveHardwareInterface::write_sdo(Axis& axis) {
    if (axis.sdo_transaction_ &&
        axis.sdo_transaction_->sdo_state_ == SDOTransaction::SDO_PENDING) {
        SDO_Request_msg_t msg;
        msg.Opcode = axis.sdo_transaction_->sdo_opcode_;
        msg.Endpoint_ID = axis.sdo_transaction_->sdo_endpoint_id_;
        msg.Value = axis.sdo_transaction_->sdo_request_value_;
        axis.send_log(msg, "SDO request");
        axis.sdo_transaction_->sdo_state_ = SDOTransaction::SDO_WAITING;
    }
}

Axis* ODriveHardwareInterface::find_axis(const std::string& joint_name) {
    for (size_t i = 0; i < axes_.size(); ++i) {
        if (axes_[i].joint_name_ == joint_name) {
            return &axes_[i];
        }
    }
    return nullptr;
}

void ODriveHardwareInterface::on_can_msg(const can_frame& frame) {
    // CAN error frame (kernel sends when BusErrorReporting=yes)
    if (frame.can_id & CAN_ERR_FLAG) {
        // The loop's own time base: an error frame is processed inside read(), and the ROS 1
        // version stamped this with ros::Time::now(), a different source from the loop time that
        // every other stamp in this class uses.
        double now = stamp_unset(timestamp_) ? 0.0 : timestamp_.seconds();
        can_error_total_count_++;
        if (frame.can_id != prev_error_) {
            std::string desc = can_utils::format_can_error_frame(frame);
            RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                "[odrive_hi] CAN error (new): %s, errors %d, previous repeated %d times",
                desc.c_str(), can_error_total_count_, can_error_repeating_count_);
            last_print_time_sec_ = now;
            prev_error_ = frame.can_id;
            can_error_repeating_count_ = 0;
        } else {
            can_error_repeating_count_++;
            if (now - last_print_time_sec_ > 2.0) {
                std::string desc = can_utils::format_can_error_frame(frame);
                RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                    "[odrive_hi] CAN error (repeat): %s, errors %d, repeating %d",
                    desc.c_str(), can_error_total_count_, can_error_repeating_count_);
                last_print_time_sec_ = now;
            }
        }
        return;
    }
    bool axis_found = false;
    uint32_t can_id = (frame.can_id >> 5);
    for (auto& axis : axes_) {
        if (can_id == axis.node_id_) {
            axis_found = true;
            axis.on_can_msg(timestamp_, frame);
        }
    }
    if (!axis_found) {
        RCLCPP_WARN(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] Got can message for unknown axis  %d", can_id);
    }
}

void ODriveHardwareInterface::set_axis_command_mode(Axis& axis) {
    if (!axis.connected) {
        RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] Skip control mode setup, axis '%s' is not connected. ",
            axis.joint_name_.c_str());
        return;
    }
    if (!active_) {
        RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] Interface inactive. Setting '%s' to idle.", axis.joint_name_.c_str());
        Set_Axis_State_msg_t idle_msg;
        idle_msg.Axis_Requested_State = AXIS_STATE_IDLE;
        axis.send_log(idle_msg, "AXIS_STATE_IDLE");
        return;
    }

    Set_Controller_Mode_msg_t control_msg;
    Clear_Errors_msg_t        clear_error_msg;
    Set_Axis_State_msg_t      state_msg;

    clear_error_msg.Identify   = 0;
    control_msg.Input_Mode     = INPUT_MODE_PASSTHROUGH;
    state_msg.Axis_Requested_State = AXIS_STATE_CLOSED_LOOP_CONTROL;

    if (axis.pos_input_enabled_) {
        RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] Setting '%s' to position control.", axis.joint_name_.c_str());
        control_msg.Control_Mode = CONTROL_MODE_POSITION_CONTROL;
    } else if (axis.vel_input_enabled_) {
        RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] Setting '%s' to velocity control.", axis.joint_name_.c_str());
        control_msg.Control_Mode = CONTROL_MODE_VELOCITY_CONTROL;
    } else if (axis.torque_input_enabled_) {
        RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] Setting '%s' to torque control.", axis.joint_name_.c_str());
        control_msg.Control_Mode = CONTROL_MODE_TORQUE_CONTROL;
    } else {
        RCLCPP_INFO(rclcpp::get_logger("odrive_hi"),
            "[odrive_hi] No control mode. Setting '%s' to idle.", axis.joint_name_.c_str());
        state_msg.Axis_Requested_State = AXIS_STATE_IDLE;
        axis.send_log(state_msg, "AXIS_STATE_IDLE");
        return;
    }

    axis.send_log(control_msg, "control_msg");
    axis.send_log(clear_error_msg, "clear_error_msg");
    axis.send_log(state_msg, "state_msg");
}

void ODriveHardwareInterface::sdo_service_callback(
    const odrive_ros_control::srv::SDO::Request::SharedPtr request,
    odrive_ros_control::srv::SDO::Response::SharedPtr response) {
    Axis* target = find_axis(request->axis_name);
    if (!target) {
        RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"), "[odrive_hi] SDO: unknown axis '%s'",
            request->axis_name.c_str());
        response->success = false;
        response->return_code = 0xFF;
        response->value = 0;
        return;
    }

    // Create a new SDO transaction
    auto transaction = std::make_unique<SDOTransaction>();
    transaction->sdo_opcode_ = request->opcode;
    transaction->sdo_endpoint_id_ = request->endpoint_id;
    transaction->sdo_request_value_ = request->value;
    transaction->sdo_timeout_sec_ = request->timeout_sec > 0.0f ? request->timeout_sec : 0.5f;
    // The component clock, i.e. the same time base read() runs on — the ROS 1 version stamped
    // this with ros::Time::now() and compared it against the loop's time.
    // Same reason as the error-frame stamp: the timeout is evaluated in read() against the loop
    // time, so the start has to be taken from that base (the ROS 1 version used ros::Time::now()).
    transaction->sdo_timeout_start_ = timestamp_;
    transaction->sdo_state_ = SDOTransaction::SDO_PENDING;
    transaction->sdo_async_ = request->async;

    // Assign to axis (replaces any previous transaction)
    target->sdo_transaction_ = std::move(transaction);

    // Async (fire-and-forget): return immediately without waiting for response
    if (request->async) {
        response->success = true;
        response->return_code = 0;
        response->value = 0;
        return;
    }

    // Wait for the main loop to complete the transaction
    std::unique_lock<std::mutex> lock(target->sdo_transaction_->sdo_mutex_);
    target->sdo_transaction_->sdo_cv_.wait(lock, [target]() {
        return target->sdo_transaction_->sdo_state_ == SDOTransaction::SDO_DONE ||
               target->sdo_transaction_->sdo_state_ == SDOTransaction::SDO_TIMEOUT;
    });

    bool ok = target->sdo_transaction_->sdo_state_ == SDOTransaction::SDO_DONE;
    response->success = ok;
    response->return_code = target->sdo_transaction_->sdo_return_code_;
    response->value = target->sdo_transaction_->sdo_response_value_;

    if (!ok) {
        RCLCPP_WARN(rclcpp::get_logger("odrive_hi"), "[odrive_hi] SDO timeout for axis '%s' endpoint 0x%x",
            request->axis_name.c_str(), request->endpoint_id);
    }
}

Axis::Axis(SocketCanIntf* can_intf, uint32_t node_id, const std::string& joint_name)
    : can_intf_(can_intf), node_id_(node_id), joint_name_(joint_name) {}

void Axis::on_can_msg(const rclcpp::Time& timestamp, const can_frame& frame) {
    uint8_t cmd = frame.can_id & 0x1f;
    bool message_too_short = false;
    switch (cmd) {
        case Heartbeat_msg_t::cmd_id: {
            if (frame.can_dlc < Heartbeat_msg_t::msg_length) {
                message_too_short = true;
                break;
            }
            Heartbeat_msg_t msg;
            msg.decode_buf(frame.data);
            axis_errors_        = msg.Axis_Error;
            axis_state_         = msg.Axis_State;
            procedure_result_   = msg.Procedure_Result;
            trajectory_done_flag_ = msg.Trajectory_Done_Flag;
            ctrl_pub_flag_ |= 0b0001;
            odrv_pub_flag_ |= 0b001;
            last_heartbeat_stamp_ = timestamp;
            break;
        }
        case Get_Encoder_Estimates_msg_t::cmd_id: {
            if (frame.can_dlc < Get_Encoder_Estimates_msg_t::msg_length) {
                message_too_short = true;
                break;
            }
            Get_Encoder_Estimates_msg_t msg;
            msg.decode_buf(frame.data);
            pos_estimate_ = msg.Pos_Estimate * (2 * M_PI);
            vel_estimate_ = msg.Vel_Estimate * (2 * M_PI);
            ctrl_pub_flag_ |= 0b0010;
            last_encoder_estimates_stamp_ = timestamp;
            break;
        }
        case Get_Encoder_Count_msg_t::cmd_id: {
            if (frame.can_dlc < Get_Encoder_Count_msg_t::msg_length) {
                message_too_short = true;
                break;
            }
            Get_Encoder_Count_msg_t msg;
            msg.decode_buf(frame.data);
            // = msg.Shadow_Count;
            // = msg.Count_in_CPR;
            //odrv_pub_flag_ |= 0b001;
            break;
        }
        case Get_Iq_msg_t::cmd_id: {
            if (frame.can_dlc < Get_Iq_msg_t::msg_length) {
                message_too_short = true;
                break;
            }
            Get_Iq_msg_t msg;
            msg.decode_buf(frame.data);
            iq_setpoint_ = msg.Iq_Setpoint;
            iq_measured_ = msg.Iq_Measured;
            ctrl_pub_flag_ |= 0b0100;
            break;
        }
        case Get_Motor_Error_msg_t::cmd_id: {
            if (frame.can_dlc < Get_Motor_Error_msg_t::msg_length) {
                message_too_short = true;
                break;
            }
            Get_Motor_Error_msg_t msg;
            msg.decode_buf(frame.data);
            motor_errors_ = msg.Active_Errors;
            disarm_reason_ = msg.Disarm_Reason;
            RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                "[odrive_hi] Received '%s' motor error 0x%x", joint_name_.c_str(), motor_errors_);
            break;
        }
        case Get_Temperature_msg_t::cmd_id: {
            if (frame.can_dlc < Get_Temperature_msg_t::msg_length) {
                message_too_short = true;
                break;
            }
            Get_Temperature_msg_t msg;
            msg.decode_buf(frame.data);
            fet_temperature_   = msg.FET_Temperature;
            motor_temperature_ = msg.Motor_Temperature;
            odrv_pub_flag_ |= 0b010;
            break;
        }
        case SDO_Response_msg_t::cmd_id: {
            if (!sdo_transaction_ || sdo_transaction_->sdo_state_ != SDOTransaction::SDO_WAITING) { break; }
            if (frame.can_dlc < SDO_Response_msg_t::msg_length) {
                message_too_short = true;
                break;
            }
            SDO_Response_msg_t msg;
            msg.decode_buf(frame.data);
            sdo_transaction_->sdo_response_value_ = msg.Value;
            sdo_transaction_->sdo_return_code_ = msg.Return_Code;
            if (sdo_transaction_->sdo_async_) {
                if (msg.Return_Code != 0) {
                    RCLCPP_WARN(rclcpp::get_logger("odrive_hi"),
                        "[odrive_hi] SDO async error: endpoint=0x%x, value=0x%x, return_code=%u %s",
                        msg.Endpoint_ID, msg.Value, msg.Return_Code, joint_name_.c_str());
                }
            }
            sdo_transaction_->sdo_state_ = SDOTransaction::SDO_DONE;
            sdo_transaction_->sdo_cv_.notify_one();
            break;
        }
        case Get_Bus_Voltage_Current_msg_t::cmd_id: {
            if (frame.can_dlc < Get_Bus_Voltage_Current_msg_t::msg_length) {
                message_too_short = true;
                break;
            }
            Get_Bus_Voltage_Current_msg_t msg;
            msg.decode_buf(frame.data);
            bus_voltage_ = msg.Bus_Voltage;
            bus_current_ = msg.Bus_Current;
            odrv_pub_flag_ |= 0b100;
            break;
        }
        default:
            RCLCPP_WARN(rclcpp::get_logger("odrive_hi"),
                "[odrive_hi] Got unknown message axis %d, cmd 0x%x", node_id_, cmd);
            break;
    }
    if (message_too_short) {
        RCLCPP_WARN(rclcpp::get_logger("odrive_hi"), "[odrive_hi] message 0x%x too short", cmd);
    }
}

}  // namespace odrive_ros_control

PLUGINLIB_EXPORT_CLASS(
    odrive_ros_control::ODriveHardwareInterface,
    hardware_interface::SystemInterface
)
