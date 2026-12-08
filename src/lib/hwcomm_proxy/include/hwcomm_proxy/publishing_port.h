#ifndef HWCOMM_PROXY_PUBLISHING_PORT_H_
#define HWCOMM_PROXY_PUBLISHING_PORT_H_

// Record mode composed onto ANY `ISerialPort`, using the same `SerialTap` that `ProxySerial`
// uses in production (design §1-§2). Two reasons this exists as its own type rather than
// living only inside `ProxySerial`:
//
//  1. It is what makes the record-mode acceptance line testable without a device. h2-brief §4
//     requires "a publish-visibility test: SensorDataQoS subscriber on /hwcomm/serial_traffic
//     in-process, assert topic name, both direction constants emitted with correct roles,
//     payload byte-exact against the fixture" and forbids a pty at unit level — and
//     `ProxySerial`'s inner object is a real `serial::Serial`, which needs a real node. So a
//     driver-under-test over `ReplayPort` is wrapped in this to produce the same records the
//     production path produces.
//  2. It states the seam's actual invariant: tapping is orthogonal to what is behind it. The
//     same holds for H4/H5, where the hook lands on a *global* `serial::Serial` rather than a
//     member (design §4 sites 4-5 and 7).
//
// Production site 1 still uses `ProxySerial` (which taps around its by-value serial object),
// exactly as design §1 words it; nothing here replaces that path.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "hwcomm_proxy/i_serial_port.h"
#include "hwcomm_proxy/serial_tap.h"

namespace hwcomm_proxy {

class PublishingPort : public ISerialPort {
 public:
  PublishingPort(ISerialPort &inner, rclcpp::Node *node, const std::string &port, bool enable_record,
                 const std::string &topic = kSerialTrafficTopic);

  void setPort(const std::string &port) override;
  void setBaudrate(uint32_t baudrate) override;
  void setTimeout(const serial::Timeout &timeout) override;

  void open() override { inner_.open(); }
  void close() override { inner_.close(); }
  bool isOpen() const override { return inner_.isOpen(); }
  size_t available() override { return inner_.available(); }

  std::vector<uint8_t> read(size_t size) override;
  size_t write(const std::vector<uint8_t> &data) override;

  /// What the port behind this one wrote (only meaningful for backends that keep it).
  const std::vector<std::vector<uint8_t>> &written() const { return written_; }

 private:
  ISerialPort &inner_;
  SerialTap tap_;
  std::vector<std::vector<uint8_t>> written_;
};

}  // namespace hwcomm_proxy

#endif  // HWCOMM_PROXY_PUBLISHING_PORT_H_
