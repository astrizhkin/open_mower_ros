#ifndef ODRIVE_HARDWARE_INTERFACE_HPP
#define ODRIVE_HARDWARE_INTERFACE_HPP

// ROS 2 (Jazzy) ros_control plugin — hardware-ladder §5 step H3, brief
// h3-brief-2026-12-08.md §3.1, compiled against the headers the dev image installs
// (ros-jazzy-hardware-interface / ros-jazzy-controller-manager 4.50.0-1noble…,
// /opt/ros/jazzy/include/hardware_interface), not against 1.x-era ros_control examples.
//
// What the migration is, measured against those headers:
//   * base class: `hardware_interface::SystemInterface` (the ROS 1 `RobotHW` base is gone);
//   * lifecycle: `CallbackReturn on_init(const HardwareComponentInterfaceParams &)`,
//     plus the lifecycle transitions `on_configure/on_activate/on_deactivate/on_cleanup`
//     (hardware_component_interface.hpp:156 and the LifecycleNodeInterface it derives from);
//   * interfaces are declared by the robot description and their handles are created by the
//     framework: `on_export_state_interfaces()/on_export_command_interfaces()` still exist in
//     4.50.0 but are `[[deprecated("… Exporting is handled by the Framework.")]]`
//     (hardware_component_interface.hpp:179-181, 214-216), so this plugin declares nothing in
//     code and moves values with `set_state("<joint>/<iface>", v)` / `get_command<double>(
//     "<joint>/<iface>")` (:380-406, 528-564). mock_components' override set in the shipped
//     libmock_components.so is the same shape — on_init, on_configure, prepare/perform
//     command mode switch, read — and no on_export_* override.
//   * mode switching: `prepare_command_mode_switch` / `perform_command_mode_switch` take the
//     interface-key vectors (:250, :264) instead of ROS 1's `std::list<ControllerInfo>`.
//   * the component owns an rclcpp node (`get_node()`, :584) — that is where the two status
//     publishers and the `sdo` service live; in ROS 1 they were on the plugin's private handle
//     of the node named `odrive_driver` (see the wire-name note in the .cpp).
//
// The wire protocol is unchanged: ODrive 0.5.x simple CAN set, same ids, same packing, same
// init/retry/degrade cadence (constants below, asserted at their call sites).

#include "socket_can.hpp"

#include "odrive_can/msg/controller_status.hpp"
#include "odrive_can/msg/o_drive_status.hpp"
#include "odrive_ros_control/srv/sdo.hpp"

#include <hardware_interface/hardware_info.hpp>
#include <rclcpp/executors.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <linux/can.h>

namespace odrive_ros_control {

struct SDOTransaction {
    enum SdoState : uint8_t {
        SDO_IDLE = 0,
        SDO_PENDING = 1,
        SDO_WAITING = 2,
        SDO_DONE = 3,
        SDO_TIMEOUT = 4,
    };

    SdoState sdo_state_ = SDO_IDLE;
    uint8_t sdo_opcode_ = 0;
    uint16_t sdo_endpoint_id_ = 0;
    uint32_t sdo_request_value_ = 0;
    uint32_t sdo_response_value_ = 0;
    uint8_t sdo_return_code_ = 0;
    bool sdo_async_ = false;
    rclcpp::Time sdo_timeout_start_ = rclcpp::Time(0LL, RCL_ROS_TIME);
    float sdo_timeout_sec_ = 0.5f;

    std::mutex sdo_mutex_;
    std::condition_variable sdo_cv_;
};

struct Axis {
    Axis() = default;
    Axis(SocketCanIntf* can_intf, uint32_t node_id, const std::string& joint_name);

    // Transport / identity
    SocketCanIntf* can_intf_ = nullptr;
    uint32_t node_id_ = 0;
    std::string joint_name_;
    bool connected = false;

    // init state machine (the D5 degrade path)
    enum InitState : uint8_t { INIT_IDLE = 0, INIT_DELAY = 1, INIT_SENT = 2 };
    InitState init_state_ = INIT_IDLE;
    rclcpp::Time init_start_time_ = rclcpp::Time(0LL, RCL_ROS_TIME);
    uint8_t init_retry_count_ = 0;

    // commands
    double pos_setpoint_ = 0.0;
    double vel_setpoint_ = 0.0;
    double torque_setpoint_ = 0.0;

    // state
    double pos_estimate_ = 0.0;
    double vel_estimate_ = 0.0;
    double torque_target_ = 0.0;
    double torque_estimate_ = 0.0;

    // which input the claimed command interface drives
    bool pos_input_enabled_ = false;
    bool vel_input_enabled_ = false;
    bool torque_input_enabled_ = false;

    // ODriveStatus fields
    uint32_t axis_errors_ = 0;
    uint32_t motor_errors_ = 0;
    uint32_t disarm_reason_ = 0;
    float fet_temperature_ = 0.0f;
    float motor_temperature_ = 0.0f;
    float bus_voltage_ = 0.0f;
    float bus_current_ = 0.0f;

    // ControllerStatus fields
    uint8_t axis_state_ = 0;
    uint8_t procedure_result_ = 0;
    bool trajectory_done_flag_ = false;
    float iq_setpoint_ = 0.0f;
    float iq_measured_ = 0.0f;

    // stamps, all on the control-loop clock (the `time` argument of read()), as in ROS 1
    rclcpp::Time last_heartbeat_stamp_ = rclcpp::Time(0LL, RCL_ROS_TIME);
    rclcpp::Time last_encoder_estimates_stamp_ = rclcpp::Time(0LL, RCL_ROS_TIME);
    rclcpp::Time odrv_sent_status_stamp_ = rclcpp::Time(0LL, RCL_ROS_TIME);
    rclcpp::Time ctrl_sent_status_stamp_ = rclcpp::Time(0LL, RCL_ROS_TIME);

    // per-cycle completeness masks (0b111 / 0b0111 at the publish sites)
    short int odrv_pub_flag_ = 0;
    short int ctrl_pub_flag_ = 0;

    std::unique_ptr<SDOTransaction> sdo_transaction_;

    void on_can_msg(const rclcpp::Time& timestamp, const can_frame& frame);

    template <typename TMsg>
    bool send_silent(TMsg& msg) {
        struct can_frame frame = {};
        frame.can_id = node_id_ << 5 | TMsg::cmd_id;
        frame.can_dlc = TMsg::msg_length;
        msg.encode_buf(frame.data);
        return can_intf_->send_can_frame(frame);
    }

    template <typename TMsg>
    bool send_log(TMsg& msg, const std::string& message) {
        struct can_frame frame = {};
        frame.can_id = node_id_ << 5 | TMsg::cmd_id;
        frame.can_dlc = TMsg::msg_length;
        msg.encode_buf(frame.data);
        bool success = can_intf_->send_can_frame(frame);
        if (!success) {
            RCLCPP_ERROR(rclcpp::get_logger("odrive_hi"),
                "Failed to send CAN frame for axis '%s': %s", joint_name_.c_str(), message.c_str());
        }
        return success;
    }
};

class ODriveHardwareInterface : public hardware_interface::SystemInterface {
public:
    using CallbackReturn = hardware_interface::CallbackReturn;
    using return_type = hardware_interface::return_type;

    ~ODriveHardwareInterface() override;

    CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

    return_type prepare_command_mode_switch(
        const std::vector<std::string>& start_interfaces,
        const std::vector<std::string>& stop_interfaces) override;
    return_type perform_command_mode_switch(
        const std::vector<std::string>& start_interfaces,
        const std::vector<std::string>& stop_interfaces) override;

    return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
    void on_can_msg(const can_frame& frame);
    void set_axis_command_mode(Axis& axis);
    void init_steps(Axis& axis, const rclcpp::Time& time);
    void write_setpoint(Axis& axis);
    void write_sdo(Axis& axis);
    void query_errors(Axis& axis);
    void sdo_service_callback(
        const odrive_ros_control::srv::SDO::Request::SharedPtr request,
        odrive_ros_control::srv::SDO::Response::SharedPtr response);
    Axis* find_axis(const std::string& joint_name);

    hardware_interface::HardwareInfo info_;
    // The executor the component was loaded under, taken from on_init's params; used to add the
    // component's own node so its `sdo` service is answerable (see on_configure).
    rclcpp::Executor::WeakPtr executor_;

    bool active_ = false;
    EpollEventLoop event_loop_;
    std::vector<Axis> axes_;
    std::string can_intf_name_ = "can0";
    SocketCanIntf can_intf_;
    rclcpp::Time timestamp_ = rclcpp::Time(0LL, RCL_ROS_TIME);

    // bus-error accounting (the CAN_RAW_ERR_FILTER path)
    uint32_t prev_error_ = 0;
    double last_print_time_sec_ = 0.0;
    uint32_t can_error_total_count_ = 0;
    uint32_t can_error_repeating_count_ = 0;
    uint32_t cooldown_frames_drop_ = 0;

    // pending mode switch, committed in perform_command_mode_switch
    std::vector<std::pair<size_t, int>> pending_mode_changes_;  // (axis index, interface kind)

    rclcpp::Publisher<odrive_can::msg::ODriveStatus>::SharedPtr odrv_publisher_;
    rclcpp::Publisher<odrive_can::msg::ControllerStatus>::SharedPtr ctrl_publisher_;
    rclcpp::Service<odrive_ros_control::srv::SDO>::SharedPtr sdo_service_;
};

}  // namespace odrive_ros_control

#endif  // ODRIVE_HARDWARE_INTERFACE_HPP
