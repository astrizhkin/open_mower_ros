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

#ifndef VESC_DRIVER_VESC_DRIVER_H_
#define VESC_DRIVER_VESC_DRIVER_H_

#include <cassert>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <hwcomm_proxy/i_serial_port.h>
#include <hwcomm_proxy/proxy_serial.h>

#include "vesc_driver/vesc_interface.h"
#include "vesc_driver/vesc_packet.h"
#include "xesc_interface/xesc_interface.h"

namespace vesc_driver
{
/**
 * The xesc_mini driver: the VESC protocol behind the `xesc_interface` façade.
 *
 * ROS 2 (Jazzy) form of the ROS 1 class. Two structural changes beyond the API rename:
 *  - the byte source is injected (h2-brief §3.4), which is what lets the five VESC
 *    scenarios drive THIS class over a fixture instead of a device;
 *  - record mode is decided once, in the constructor, from the `hwcomm_publish` parameter,
 *    and handed to the port as a cached bool (design §0 item 2).
 */
class VescDriver : public xesc_interface::XescInterface
{
public:
  /**
   * Production form: reads `serial_port` (required), `motor_pole_pairs`, the duty-cycle
   * limit pair, and the record-mode pair, then opens the device path through `ProxySerial`.
   */
  explicit VescDriver(rclcpp::Node::SharedPtr node);

  /**
   * Injection form for tests and for any later bench tool: the byte source comes from the
   * caller (a `ReplayPort` over a `uartlog/v1` fixture, or a `PublishingPort` wrapping one),
   * so the scenario tests run the same class the product runs.
   *
   * `hwcomm_publish` is still read here when a node is present: what changes is the byte
   * source, not whether tapping is available.
   */
  VescDriver(rclcpp::Node::SharedPtr node, std::unique_ptr<hwcomm_proxy::ISerialPort> serial_port);

  void getStatus(xesc_msgs::msg::XescStateStamped &state) override;

  void getStatusBlocking(xesc_msgs::msg::XescStateStamped &state) override;

  void setDutyCycle(float duty_cycle) override;

  void stop() override;

private:
  // limits on VESC commands
  struct CommandLimit
  {
    CommandLimit(rclcpp::Node &node, const std::string &str,
                 double min_lower, double max_upper);
    double clip(rclcpp::Logger logger, const rclcpp::Clock &clock, double value) const;
    std::string name;
    std::optional<double> lower;
    std::optional<double> upper;
  };

  // interface to the VESC
  // Declared BEFORE vesc_ on purpose: `vesc_` holds a reference to the port, and destruction
  // runs in reverse declaration order, so this ordering guarantees the port outlives the
  // object that references it (and `vesc_`'s destructor joins its two threads first).
  std::unique_ptr<hwcomm_proxy::ISerialPort> serial_port_;
  VescInterface vesc_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Clock::SharedPtr clock_;
  CommandLimit duty_cycle_limit_;

  VescStatusStruct vesc_status = {0};

  int pole_pairs;

  void vescErrorCallback(const std::string& error);
  uint16_t convertVescFaultCode(uint8_t vescFaultCode) const;
  uint8_t  convertVescConnectionState(VESC_CONNECTION_STATE vescConnectionState) const;
};

}  // namespace vesc_driver

#endif  // VESC_DRIVER_VESC_DRIVER_H_
