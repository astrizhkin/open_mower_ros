#pragma once
// ROS 2 (rclcpp) translation of the ODrive wheel-status view (H5, h5-brief §3.4/§2.4).
// Wire names are §2.4 VERBATIM — the H3 plugin (odrive_hardware_interface.cpp:147-159 at
// the base) re-derives exactly these names, so the literals here are cross-package
// contract, not local choice:
//   subs  /odrive_driver/controller_status , /odrive_driver/odrive_status
//   srv   odrive_driver/sdo
// `ros::TransportHints().tcpNoDelay(true)` has no Jazzy analog and no QoS semantic the
// status path depends on — dropped, recorded (h5-brief §3.1, same reasoning as H4).
// The SDO client stays C++-only: `req.async` is a member the rosidl PYTHON generator
// refuses (task-68 gap), so `ros2 service call` is unusable for SDO — no H5 leg may use
// the CLI for it (task-68/§2.4).
#include "DriveInterface.hpp"
#include <xesc_msgs/msg/xesc_state.hpp>
#include <odrive_can/msg/controller_status.hpp>
#include <odrive_can/msg/o_drive_status.hpp>
#include <odrive_enums.h>
#include <odrive_ros_control/srv/sdo.hpp>
#include <rclcpp/rclcpp.hpp>
#include <map>
#include <string>

class ODriveDrive : public DriveInterface {
public:
    bool init(rclcpp::Node::SharedPtr node) override {
        node_ = node.get();
        ctrl_sub_ = node->create_subscription<odrive_can::msg::ControllerStatus>(
            "/odrive_driver/controller_status", 10,
            std::bind(&ODriveDrive::onCtrlStatus, this, std::placeholders::_1));
        odrv_sub_ = node->create_subscription<odrive_can::msg::ODriveStatus>(
            "/odrive_driver/odrive_status", 10,
            std::bind(&ODriveDrive::onOdrvStatus, this, std::placeholders::_1));
        _sdo_client = node->create_client<odrive_ros_control::srv::SDO>("odrive_driver/sdo");

        RCLCPP_INFO(node_->get_logger(), "[ODriveDrive] Initialized, subscribed to controller_status and odrive_status");
        return true;
    }

    // Release the endpoints before the node dies (H4 rc-134 lesson: rclcpp::shutdown with
    // live handles outliving the node aborts teardown). Called from main()'s exit paths.
    void release() {
        ctrl_sub_.reset();
        odrv_sub_.reset();
        _sdo_client.reset();
    }

    static constexpr float FET_TEMP_WARN_C   = 55.0f;//60 lower in fw cfg
    static constexpr float FET_TEMP_ERROR_C   = 70.0f;//75 upper in fw cfg, 80 - hard error

    static constexpr float MOTOR_TEMP_WARN_C  = 55.0f;//60 lower in fw cfg
    static constexpr float MOTOR_TEMP_ERROR_C = 75.0f;//75 upper in fw cfg, 80 - hard fault

    static constexpr uint16_t SDO_ENDPOINT_VEL_INTEGRATOR_TORQUE_AXIX0 = 275;//see flat_endpoints.json axis0.controller.vel_integrator_torque
    static constexpr uint16_t SDO_ENDPOINT_VEL_INTEGRATOR_TORQUE_AXIX1 = 595;//see flat_endpoints.json axis1.controller.vel_integrator_torque

    void getESCStatus(WheelId wheel, bool esc_power,
                      const rclcpp::Time& esc_enabled_time,
                      mower_msgs::msg::ESCStatus& status) override {
        const auto& ctrl = getCtrl(wheel);
        const auto& odrv = getOdrv(wheel);

        // Always populate sensor fields
        float pos_estimate_rad = isLeft(wheel) ? -ctrl.pos_estimate : ctrl.pos_estimate;
        float iq_measured = isLeft(wheel) ? -ctrl.iq_measured : ctrl.iq_measured;
        float vel_estimate_rads = isLeft(wheel) ? -ctrl.vel_estimate : ctrl.vel_estimate;

        status.tacho             = pos_estimate_rad;
        status.current           = iq_measured;
        status.rpm               = vel_estimate_rads * 60 / (2* M_PI);
        status.temperature_motor = odrv.motor_temperature;
        status.temperature_pcb   = odrv.fet_temperature;
        status.xesc_status       = mapToXescStatus(ctrl.active_errors, ctrl.axis_state);

        // --- Power / startup guard ---
        if (!esc_power ||
            (node_->get_clock()->now() - esc_enabled_time).seconds() < 3.0) {
            status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OFF;
            return;
        }

        // --- Connection check ---
        if (!ctrl.connected) {
            RCLCPP_ERROR_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "[ODriveDrive] " << wheelName(wheel) << " disconnected");
            status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_DISCONNECTED;
            return;
        }

        // Strip temperature errors
        //uint32_t errors = ctrl.active_errors & ~(AXIS_ERROR_OVER_TEMP);
        uint16_t errorNoTemperatures = status.xesc_status & ~(xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_MOTOR | xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_PCB);

        // --- Error check ---
        if (errorNoTemperatures) {
            RCLCPP_ERROR_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "[ODriveDrive] " << wheelName(wheel)
                << " active_errors=0x" << std::hex << ctrl.active_errors
                << " axis_state=" << ctrl.axis_state
                << " disarm_reason=0x" << std::hex << odrv.disarm_reason);
            status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_ERROR;
            return;
        }

        // --- OK — check temperatures ---
        status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OK;

        if (odrv.fet_temperature > FET_TEMP_WARN_C) {
            RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
                "[ODriveDrive] " << wheelName(wheel)
                << " FET temperature warning: " << odrv.fet_temperature << "C");

            // Temperature warnings from ODriveStatus (not in active_errors)
            status.xesc_status |= xesc_msgs::msg::XescState::XESC_FAULT_TEMP_WARNING_PCB;
        }
        if ((status.xesc_status & xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_PCB)
             || odrv.fet_temperature > FET_TEMP_ERROR_C) {
            RCLCPP_ERROR_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "[ODriveDrive] " << wheelName(wheel)
                << " FET overtemperature: " << odrv.fet_temperature << "C");
            status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED;
            return;
        }
        if (odrv.motor_temperature > MOTOR_TEMP_WARN_C) {
            RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
                "[ODriveDrive] " << wheelName(wheel)
                << " motor temperature warning: " << odrv.motor_temperature << "C");
            // Temperature warnings from ODriveStatus (not in active_errors)
            status.xesc_status |= xesc_msgs::msg::XescState::XESC_FAULT_TEMP_WARNING_MOTOR;
        }
        if ((status.xesc_status & xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_MOTOR)
            || odrv.motor_temperature > MOTOR_TEMP_ERROR_C) {
            RCLCPP_ERROR_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "[ODriveDrive] " << wheelName(wheel)
                << " motor overtemperature: " << odrv.motor_temperature << "C");
            //status.status = mower_msgs::msg::ESCStatus::ESC_STATUS_OVERHEATED;
            return;
        }
    }

    void resetVelocityIntegrators() override {
        static const WheelId all_wheels[] = {
            WheelId::FRONT_LEFT, WheelId::FRONT_RIGHT,
            WheelId::REAR_LEFT,  WheelId::REAR_RIGHT
        };

        for (const auto w : all_wheels) {
            auto req = std::make_shared<odrive_ros_control::srv::SDO::Request>();
            req->axis_name = wheelName(w);
            req->opcode = 1; // WRITE
            req->endpoint_id = isLeft(w) ?
                    SDO_ENDPOINT_VEL_INTEGRATOR_TORQUE_AXIX0 : SDO_ENDPOINT_VEL_INTEGRATOR_TORQUE_AXIX1;
            req->value = 0; // 0.0f as uint32
            req->timeout_sec = 0.5f;
            req->async = true;
            // Fire-and-forget, NOT the ROS 1 blocking `.call(req,res)`: this runs from the
            // 0.02 s actuator timer on the executor thread, and a synchronous call there
            // would deadlock the single-threaded executor that has to deliver the reply.
            // The request carries async=true (server answers without waiting for CAN to
            // land), and a missing reply must not stall the safety loop — h5-brief §2.4.
            _sdo_client->async_send_request(req);
        }
    }

    double getWheelPosition(WheelId wheel) override {
        float pos_estimate = getCtrl(wheel).pos_estimate;
        if(isLeft(wheel)) {
            pos_estimate = -pos_estimate;
        }
        return pos_estimate;
    }

    uint8_t getAxleStatusAge(WheelId left, WheelId right) override {
        // ODrive has per-wheel stamps — use the older of the two
        rclcpp::Time left_stamp  = getCtrl(left).header.stamp;
        rclcpp::Time right_stamp = getCtrl(right).header.stamp;
        rclcpp::Time older = (left_stamp < right_stamp) ? left_stamp : right_stamp;

        bool connected = getCtrl(left).connected && getCtrl(right).connected;
        if (!connected || older.nanoseconds() == 0) return UINT8_MAX;

        double age = (node_->get_clock()->now() - older).seconds();
        return age > UINT8_MAX ? UINT8_MAX : static_cast<uint8_t>(age);
    }

private:
    rclcpp::Node* node_ = nullptr;
    std::map<std::string, odrive_can::msg::ControllerStatus> ctrl_status_;
    std::map<std::string, odrive_can::msg::ODriveStatus>     odrv_status_;
    rclcpp::Subscription<odrive_can::msg::ControllerStatus>::SharedPtr ctrl_sub_;
    rclcpp::Subscription<odrive_can::msg::ODriveStatus>::SharedPtr odrv_sub_;
    rclcpp::Client<odrive_ros_control::srv::SDO>::SharedPtr _sdo_client;

    void onCtrlStatus(const odrive_can::msg::ControllerStatus::SharedPtr msg) {
        //RCLCPP_INFO_STREAM(node_->get_logger(), "[ODriveDrive] ControllerStatus received for '" << msg->header.frame_id << "'");
        ctrl_status_[msg->header.frame_id] = *msg;
    }
    void onOdrvStatus(const odrive_can::msg::ODriveStatus::SharedPtr msg) {
        //RCLCPP_INFO_STREAM(node_->get_logger(), "[ODriveDrive] ODriveStatus received for '" << msg->header.frame_id << "'");
        odrv_status_[msg->header.frame_id] = *msg;
    }

    const odrive_can::msg::ControllerStatus& getCtrl(WheelId wheel) const {
        static const odrive_can::msg::ControllerStatus empty;
        auto it = ctrl_status_.find(wheelName(wheel));
        if (it == ctrl_status_.end()) {
            RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[ODriveDrive] No ControllerStatus received yet for '" << wheelName(wheel) << "'");
            return empty;
        }
        return it->second;
    }
    const odrive_can::msg::ODriveStatus& getOdrv(WheelId wheel) const {
        static const odrive_can::msg::ODriveStatus empty;
        auto it = odrv_status_.find(wheelName(wheel));
        if (it == odrv_status_.end()) {
            RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[ODriveDrive] No ODriveStatus received yet for '" << wheelName(wheel) << "'");
            return empty;
        }
        return it->second;
    }

    static uint32_t mapToXescStatus(uint32_t axis_err, uint8_t axis_state) {
        uint32_t xesc = 0;

        if (axis_err == AXIS_ERROR_NONE && axis_state == AXIS_STATE_CLOSED_LOOP_CONTROL)
            return xesc;

        if(axis_state != AXIS_STATE_CLOSED_LOOP_CONTROL) {
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
        }

        // Watchdog / timing
        if (axis_err & AXIS_ERROR_WATCHDOG_TIMER_EXPIRED)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_WATCHDOG;

        // Internal errors
        if (axis_err & AXIS_ERROR_MOTOR_FAILED)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INTERNAL_ERROR;
        if (axis_err & AXIS_ERROR_CONTROLLER_FAILED)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INTERNAL_ERROR;
        if (axis_err & AXIS_ERROR_INVALID_STATE)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INTERNAL_ERROR;
        if (axis_err & AXIS_ERROR_SENSORLESS_ESTIMATOR_FAILED)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INTERNAL_ERROR;
        if (axis_err & AXIS_ERROR_ESTOP_REQUESTED)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INTERNAL_ERROR;
        if (axis_err & AXIS_ERROR_MIN_ENDSTOP_PRESSED)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INTERNAL_ERROR;
        if (axis_err & AXIS_ERROR_MAX_ENDSTOP_PRESSED)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INTERNAL_ERROR;
        if (axis_err & AXIS_ERROR_HOMING_WITHOUT_ENDSTOP)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INTERNAL_ERROR;


        // Hall / encoder
        if (axis_err & AXIS_ERROR_ENCODER_FAILED)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INVALID_HALL;
        if (axis_err & AXIS_ERROR_UNKNOWN_POSITION)
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_INVALID_HALL;


        // Temperature
        if (axis_err & AXIS_ERROR_OVER_TEMP) {
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_MOTOR;
            xesc |= xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_PCB;
        }

        return xesc;
    }
};
