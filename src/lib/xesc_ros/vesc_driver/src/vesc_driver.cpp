/*********************************************************************
 * Copyright (c) 2019, SoftBank Corp.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of Softbank Corp. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 ********************************************************************/

/** NOTE *************************************************************
 * This program had been developed by Michael T. Boulet at MIT under
 * the BSD 3-clause License until Dec. 2016. Since Nov. 2019, Softbank
 * Corp. takes over development as new packages.
 ********************************************************************/

#include "vesc_driver/vesc_driver.h"

#include <stdexcept>
#include <utility>

#include <hwcomm_proxy/serial_tap.h>

namespace vesc_driver {
    namespace {
        /**
         * Declare a parameter unless the node already has it (a launch tree that sets a
         * parameter has usually declared it, and rclcpp throws on a double declaration), and
         * leave it UNSET when nobody did — which is what lets the caller distinguish "the
         * operator chose a value" from "the default filled in".
         */
        void declareIfUnset(rclcpp::Node &node, const std::string &name, rclcpp::ParameterType type) {
            if (!node.has_parameter(name)) {
                // The typed-without-a-value overload (rclcpp node.hpp:445-478: "a default value
                // is not provided and the user must provide a parameter override of the correct
                // type"). Two shapes that look like shortcuts were tried and are NOT valid:
                // `declare_parameter(name, rclcpp::ParameterValue())` throws "cannot declare a
                // statically typed parameter with an uninitialized value", and
                // `PARAMETER_NOT_SET` throws "the provided parameter type cannot be
                // rclcpp::PARAMETER_NOT_SET" — both measured on Jazzy in this step's first runs.
                // This form is also the honest one: the name is advertised, and an unset value
                // reads back as "nobody chose it", which is what every caller below tests for.
                node.declare_parameter(name, type);
            }
        }
        std::unique_ptr<hwcomm_proxy::ISerialPort> makeDevicePort(rclcpp::Node &node) {
            declareIfUnset(node, "serial_port", rclcpp::ParameterType::PARAMETER_STRING);
            declareIfUnset(node, "hwcomm_publish", rclcpp::ParameterType::PARAMETER_BOOL);
            declareIfUnset(node, "hwcomm_topic", rclcpp::ParameterType::PARAMETER_STRING);

            std::string port;
            node.get_parameter("serial_port", port);  // empty here is fine; the body reports it

            // Read once, at startup, into a plain bool — design §0 item 2. An unset parameter
            // leaves `record` false, so record mode is off unless an operator sets it.
            bool record = false;
            node.get_parameter("hwcomm_publish", record);

            // The topic is a parameter rather than a bare literal because it crosses a package
            // boundary (this node publishes, a recorder or a test subscribes) — AGENTS.md
            // "prefer a parameter for a crossing name". The default is the pinned name.
            std::string topic(hwcomm_proxy::kSerialTrafficTopic);
            node.get_parameter("hwcomm_topic", topic);

            return std::make_unique<hwcomm_proxy::ProxySerial>(&node, port, record, topic);
        }
    }  // namespace

    VescDriver::VescDriver(rclcpp::Node::SharedPtr node)
            : VescDriver(node, nullptr) {
        // The production form asks for a device port; the delegating constructor's body does
        // the rest. `nullptr` means "build the ProxySerial from the parameters", which happens
        // in the target constructor below so there is exactly one place that decides what the
        // byte source is.
    }

    VescDriver::VescDriver(rclcpp::Node::SharedPtr node, std::unique_ptr<hwcomm_proxy::ISerialPort> serial_port)
            : serial_port_(serial_port ? std::move(serial_port) : makeDevicePort(*node)),
              // The port is declared before `vesc_` in the class, so it is constructed first and
              // `*serial_port_` is valid here — and destroyed last, after `vesc_`'s destructor
              // has joined the two threads that used it.
              vesc_(std::bind(&VescDriver::vescErrorCallback, this, std::placeholders::_1), *serial_port_),
              node_(node),
              clock_(node->get_clock()),
              duty_cycle_limit_(*node, "duty_cycle", -1.0, 1.0) {
        // get vesc serial port address
        std::string port;
        declareIfUnset(*node_, "serial_port", rclcpp::ParameterType::PARAMETER_STRING);
        if (!node_->get_parameter("serial_port", port) || port.empty()) {
            RCLCPP_FATAL(node_->get_logger(), "VESC communication port parameter required.");
            // ROS 1 threw ros::InvalidParameterException from here; rclcpp has no equivalent
            // exception type, so the standard one it replaces is std::invalid_argument. The
            // shape is unchanged: fatal log, throw, no node that looks started.
            throw std::invalid_argument("VESC communication port parameter required.");
        }

        // get motor pole pairs, just needed for eRPM to RPM calculation
        declareIfUnset(*node_, "motor_pole_pairs", rclcpp::ParameterType::PARAMETER_INTEGER);
        if (!node_->get_parameter("motor_pole_pairs", pole_pairs)) {
            RCLCPP_WARN(node_->get_logger(), "VESC config misses motor_pole_pairs parameter. Assuming 4.");
            pole_pairs = 4;
        }
        if (pole_pairs == 0) {
            RCLCPP_WARN(node_->get_logger(), "VESC config has wrong motor_pole_pairs value %i. Forced to 1.",
                        pole_pairs);
            pole_pairs = 1;
        }

        vesc_.start(port);
    }


    void VescDriver::vescErrorCallback(const std::string &error) {
        RCLCPP_ERROR(node_->get_logger(), "[xesc_driver] %s", error.c_str());
    }

    uint8_t VescDriver::convertVescConnectionState(VESC_CONNECTION_STATE vescConnectionState) const {
        switch (vescConnectionState) {
            case DISCONNECTED:
                return xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_DISCONNECTED;
            case WAITING_FOR_FW:
                return xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_DISCONNECTED;
            case CONNECTED_INCOMPATIBLE_FW:
                return xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_CONNECTED_INCOMPATIBLE_FW;
            case CONNECTED:
                return xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_CONNECTED;
            default:
                return xesc_msgs::msg::XescState::XESC_CONNECTION_STATE_DISCONNECTED;
        }
    }

    uint16_t VescDriver::convertVescFaultCode(uint8_t vescFaultCode) const {
        switch (vescFaultCode) {
	        case FAULT_CODE_NONE:
                return 0;
            case FAULT_CODE_OVER_VOLTAGE:
                return xesc_msgs::msg::XescState::XESC_FAULT_OVERVOLTAGE;
            case FAULT_CODE_UNDER_VOLTAGE:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNDERVOLTAGE;
            case FAULT_CODE_DRV:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_ABS_OVER_CURRENT:
                return xesc_msgs::msg::XescState::XESC_FAULT_OVERCURRENT;
            case FAULT_CODE_OVER_TEMP_FET:
                return xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_PCB;
            case FAULT_CODE_OVER_TEMP_MOTOR:
                return xesc_msgs::msg::XescState::XESC_FAULT_OVERTEMP_MOTOR;
            case FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE:
                return xesc_msgs::msg::XescState::XESC_FAULT_OVERVOLTAGE;
            case FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNDERVOLTAGE;
            case FAULT_CODE_MCU_UNDER_VOLTAGE:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNDERVOLTAGE;
            case FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET:
                return xesc_msgs::msg::XescState::XESC_FAULT_WATCHDOG;
            case FAULT_CODE_ENCODER_SPI:
                return xesc_msgs::msg::XescState::XESC_FAULT_INVALID_HALL;
            case FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE:
                return xesc_msgs::msg::XescState::XESC_FAULT_INVALID_HALL;
            case FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE:
                return xesc_msgs::msg::XescState::XESC_FAULT_INVALID_HALL;
            case FAULT_CODE_FLASH_CORRUPTION:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_UNBALANCED_CURRENTS:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_BRK:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_RESOLVER_LOT:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_RESOLVER_DOS:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_RESOLVER_LOS:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_FLASH_CORRUPTION_APP_CFG:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_FLASH_CORRUPTION_MC_CFG:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
            case FAULT_CODE_ENCODER_NO_MAGNET:
                return xesc_msgs::msg::XescState::XESC_FAULT_INVALID_HALL;
            case FAULT_CODE_ENCODER_MAGNET_TOO_STRONG:
                return xesc_msgs::msg::XescState::XESC_FAULT_INVALID_HALL;
            default:
                return xesc_msgs::msg::XescState::XESC_FAULT_UNINITIALIZED;
        }
    }

    void VescDriver::stop() {
        vesc_.stop();
    }

    void VescDriver::getStatus(xesc_msgs::msg::XescStateStamped &state_msg) {
        vesc_.get_status(&vesc_status);

        state_msg.header.stamp = clock_->now();
        state_msg.state.connection_state = convertVescConnectionState(vesc_status.connection_state);
        state_msg.state.fw_major = vesc_status.fw_version_major;
        state_msg.state.fw_minor = vesc_status.fw_version_minor;
        state_msg.state.voltage_input = vesc_status.voltage_input;
        state_msg.state.temperature_pcb = vesc_status.temperature_pcb;
        state_msg.state.temperature_motor = vesc_status.temperature_motor;
        state_msg.state.current_input = vesc_status.current_input;
        state_msg.state.duty_cycle = vesc_status.duty_cycle;
        state_msg.state.tacho = vesc_status.tacho;
        state_msg.state.fault_code = convertVescFaultCode(vesc_status.fault_code);
        state_msg.state.tacho_absolute = vesc_status.tacho_absolute;
        state_msg.state.direction = vesc_status.direction;
        state_msg.state.rpm = vesc_status.speed_erpm / pole_pairs;
    }

    void VescDriver::getStatusBlocking(xesc_msgs::msg::XescStateStamped &state_msg) {
        vesc_.wait_for_status(&vesc_status);

        state_msg.header.stamp = clock_->now();
        state_msg.state.connection_state = convertVescConnectionState(vesc_status.connection_state);
        state_msg.state.fw_major = vesc_status.fw_version_major;
        state_msg.state.fw_minor = vesc_status.fw_version_minor;
        state_msg.state.voltage_input = vesc_status.voltage_input;
        state_msg.state.temperature_pcb = vesc_status.temperature_pcb;
        state_msg.state.temperature_motor = vesc_status.temperature_motor;
        state_msg.state.current_input = vesc_status.current_input;
        state_msg.state.duty_cycle = vesc_status.duty_cycle;
        state_msg.state.tacho = vesc_status.tacho;
        state_msg.state.fault_code = convertVescFaultCode(vesc_status.fault_code);
        state_msg.state.tacho_absolute = vesc_status.tacho_absolute;
        state_msg.state.direction = vesc_status.direction;
        state_msg.state.rpm = vesc_status.speed_erpm / pole_pairs;
    }

    void VescDriver::setDutyCycle(float duty_cycle) {
        // No clip() call — and that is upstream's behavior, not an oversight of this port.
        // Measured at the base: `CommandLimit::clip` has one definition (vesc_driver.cpp:255 at
        // the base) and zero call sites, so the duty-cycle limit pair is read, validated and
        // logged but never applied. Changing that would be a control-path change, which H2 is
        // not; the finding is reported instead.
        vesc_.setDutyCycle(duty_cycle);
    }


    VescDriver::CommandLimit::CommandLimit(rclcpp::Node &node, const std::string &str,
                                           double min_lower, double max_upper)
            : name(str) {
        declareIfUnset(node, name + "_min", rclcpp::ParameterType::PARAMETER_DOUBLE);
        declareIfUnset(node, name + "_max", rclcpp::ParameterType::PARAMETER_DOUBLE);

        // check if user's minimum value is outside of the range min_lower to max_upper
        double param_min;
        if (node.get_parameter(name + "_min", param_min)) {
            if (param_min < min_lower) {
                lower = min_lower;
                RCLCPP_WARN_STREAM(node.get_logger(), "Parameter " << name << "_min (" << param_min
                                                                   << ") is less than the feasible minimum ("
                                                                   << min_lower << ").");
            } else if (param_min > max_upper) {
                lower = max_upper;
                RCLCPP_WARN_STREAM(node.get_logger(), "Parameter " << name << "_min (" << param_min
                                                                   << ") is greater than the feasible maximum ("
                                                                   << max_upper << ").");
            } else {
                lower = param_min;
            }
        } else {
            lower = min_lower;
        }

        // check if the users' maximum value is outside of the range min_lower to max_upper
        double param_max;
        if (node.get_parameter(name + "_max", param_max)) {
            if (param_max < min_lower) {
                upper = min_lower;
                RCLCPP_WARN_STREAM(node.get_logger(), "Parameter " << name << "_max (" << param_max
                                                                   << ") is less than the feasible minimum ("
                                                                   << min_lower << ").");
            } else if (param_max > max_upper) {
                upper = max_upper;
                RCLCPP_WARN_STREAM(node.get_logger(), "Parameter " << name << "_max (" << param_max
                                                                   << ") is greater than the feasible maximum ("
                                                                   << max_upper << ").");
            } else {
                upper = param_max;
            }
        } else {
            upper = max_upper;
        }

        // check for min > max
        if (lower && upper && *lower > *upper) {
            RCLCPP_WARN_STREAM(node.get_logger(), "Parameter " << name << "_max (" << *upper << ") is less than parameter "
                                                              << name << "_min (" << *lower << ").");
            const double temp(*lower);
            lower = *upper;
            upper = temp;
        }

        std::ostringstream oss;
        oss << "  " << name << " limit: ";
        if (lower)
            oss << *lower << " ";
        else
            oss << "(none) ";
        if (upper)
            oss << *upper;
        else
            oss << "(none)";
        RCLCPP_DEBUG_STREAM(node.get_logger(), oss.str());
    }

    double VescDriver::CommandLimit::clip(rclcpp::Logger logger, const rclcpp::Clock &clock, double value) const {
        if (lower && value < *lower) {
            RCLCPP_INFO_THROTTLE(logger, clock, 10000, "%s command value (%f) below minimum limit (%f), clipping.",
                                 name.c_str(), value, *lower);
            return *lower;
        }
        if (upper && value > *upper) {
            RCLCPP_INFO_THROTTLE(logger, clock, 10000, "%s command value (%f) above maximum limit (%f), clipping.",
                                 name.c_str(), value, *upper);
            return *upper;
        }
        return value;
    }

}  // namespace vesc_driver
