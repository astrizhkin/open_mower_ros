#ifndef HWCOMM_PROXY_SERIAL_TAP_H_
#define HWCOMM_PROXY_SERIAL_TAP_H_

// The record-mode publisher (task-63, design §2). One small object that turns a chunk of
// bytes plus a direction into one `hwcomm_msgs/msg/SerialTraffic`, so the publish path is
// written ONCE and shared by `ProxySerial` (production) and `PublishingPort` (the test-side
// decorator). Direction is decided HERE, at the read/write wrapper, and never guessed
// downstream (design §0 item 1 / §2 "Direction: device-relative … recorded at the read/write
// wrapper").
//
// The gate is a cached bool read once at startup (design §0 item 2 + qa E4: the OFF path is
// indistinguishable from no code at all): `SerialTap::init()` is the only place the flag is
// consulted, and when it is off the tap creates **no publisher at all** — so an untouched
// deployment does not even add a topic to the discovery graph.
//
// QoS is SensorDataQoS (best-effort / keep-last / volatile) — design §0 item 3, the exact
// combination qa E3 proved capturable at 500/500 on both images with no override. Bursts
// drop by design (item 4): a diagnostic tap must never back-pressure the driver, and the
// publisher is never waited on.

#include <cstdint>
#include <string>
#include <vector>

#include <hwcomm_msgs/msg/serial_traffic.hpp>
#include <rclcpp/rclcpp.hpp>

namespace hwcomm_proxy {

/// The topic the tap publishes on, as shipped. A crossing name (this package publishes it,
/// a recorder or a test subscribes), so it is also declared as a parameter by the drivers
/// that arm the tap — see the wire-names rule in AGENTS.md.
constexpr char kSerialTrafficTopic[] = "/hwcomm/serial_traffic";

class SerialTap {
 public:
  SerialTap() = default;

  /// Arm the tap. `enable` is the cached decision (the driver read `hwcomm_publish` once at
  /// startup); `port` is the label that goes in the message's `port` field so one topic can
  /// carry several ports (design §2 "single topic, discriminated by the port field");
  /// `topic` defaults to the pinned name.
  ///
  /// Passing `node == nullptr` with `enable == true` is a wiring bug and throws rather than
  /// silently publishing nothing: a tap that looks armed and records nothing is the worst
  /// failure mode of a diagnostic.
  void init(rclcpp::Node *node, const std::string &port, bool enable,
            const std::string &topic = kSerialTrafficTopic);

  /// False until a successful armed init(). Hot path: one bool test, nothing else.
  bool enabled() const { return enabled_; }

  /// The port label this tap stamps (empty when not armed).
  const std::string &port() const { return port_; }

  void publishFromDevice(const std::vector<uint8_t> &bytes);
  void publishToDevice(const std::vector<uint8_t> &bytes);

 private:
  void publish(const std::vector<uint8_t> &bytes, uint8_t direction);

  bool enabled_ = false;
  std::string port_;
  rclcpp::Node *node_ = nullptr;
  rclcpp::Publisher<hwcomm_msgs::msg::SerialTraffic>::SharedPtr pub_;
};

}  // namespace hwcomm_proxy

#endif  // HWCOMM_PROXY_SERIAL_TAP_H_
