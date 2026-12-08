#ifndef HWCOMM_PROXY_PROXY_SERIAL_H_
#define HWCOMM_PROXY_PROXY_SERIAL_H_

// The production backend of the seam (task-63, design §1): holds `serial::Serial` **by
// value**, delegates every call, and when armed publishes `SerialTraffic` around
// read/write. Composition only — the vendored library is never edited and never inherits
// anything (design §0 item 12), so the H0 blob-identity table stays green through this file.
//
// The default construction is not incidental: site 1 built its member as
// `serial_(std::string(), 115200, serial::Timeout::simpleTimeout(100), eightbits,
// parity_none, stopbits_one, flowcontrol_none)` at `vesc_interface.cpp:41-43`, and h2-brief
// §3.4 requires those ctor semantics to survive the seam. They are reproduced here, in the
// same order, with the same values, and the driver no longer mentions `serial::Serial`.
//
// Record mode is OFF unless something arms the tap with a node (h2-brief §3.4: `hwcomm_publish`
// defaults false, read once at startup, passed as a cached bool). An un-armed proxy is a thin
// delegation and adds no publisher to the graph.

#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <serial/serial.h>

#include "hwcomm_proxy/i_serial_port.h"
#include "hwcomm_proxy/serial_tap.h"

namespace hwcomm_proxy {

class ProxySerial : public ISerialPort {
 public:
  /// Device only: the exact construction site 1 used. No tap, no ROS participation.
  ProxySerial();

  /// Device plus the record-mode tap. `enable_record` is the caller's cached decision —
  /// this class never reads an environment variable itself, so the "read once at startup"
  /// rule is enforced by construction rather than by discipline.
  ProxySerial(rclcpp::Node *node, const std::string &port, bool enable_record,
              const std::string &topic = kSerialTrafficTopic);

  void setPort(const std::string &port) override;
  void setBaudrate(uint32_t baudrate) override;
  void setTimeout(const serial::Timeout &timeout) override;

  void open() override;
  void close() override;
  bool isOpen() const override;

  size_t available() override;

  /// Delegates to the vector overload of the library, which APPENDS to its argument
  /// (`serial.cc:131-145`, the insert at `:145`, verified at this tip). This seam returns the
  /// chunk instead, so the append happens once, in one place, and the tap sees exactly the
  /// bytes the read produced.
  std::vector<uint8_t> read(size_t size) override;

  size_t write(const std::vector<uint8_t> &data) override;

  bool recording() const { return tap_.enabled(); }
  const std::string &port() const { return port_; }

 private:
  serial::Serial serial_;
  std::string port_;
  SerialTap tap_;
};

}  // namespace hwcomm_proxy

#endif  // HWCOMM_PROXY_PROXY_SERIAL_H_
