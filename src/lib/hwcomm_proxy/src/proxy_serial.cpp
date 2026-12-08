#include "hwcomm_proxy/proxy_serial.h"

namespace hwcomm_proxy {

ProxySerial::ProxySerial()
    // The construction site 1 used, value for value and in the same order
    // (`vesc_interface.cpp:41-43`): empty port, 115200, a 100 ms simple timeout, 8N1, no
    // flow control. The empty port is not a typo — the library defers opening until
    // setPort()/open(), and the driver's reconnect loop is what calls those.
    : serial_(std::string(), 115200, serial::Timeout::simpleTimeout(100), serial::eightbits, serial::parity_none,
              serial::stopbits_one, serial::flowcontrol_none) {}

ProxySerial::ProxySerial(rclcpp::Node *node, const std::string &port, bool enable_record, const std::string &topic)
    : ProxySerial() {
  port_ = port;
  // arm-or-nothing happens once, here; every later call site just tests the cached bool.
  tap_.init(node, port, enable_record, topic);
}

void ProxySerial::setPort(const std::string &port) {
  port_ = port;
  serial_.setPort(port);
}

void ProxySerial::setBaudrate(uint32_t baudrate) { serial_.setBaudrate(baudrate); }

void ProxySerial::setTimeout(const serial::Timeout &timeout) {
  // The library's own signature is `setTimeout (Timeout &timeout)` — a non-const reference to
  // a value it does not modify (`serial.h:461`). The seam keeps a const reference rather than
  // exporting that quirk to every driver, so the copy happens here.
  serial::Timeout copy = timeout;
  serial_.setTimeout(copy);
}

void ProxySerial::open() { serial_.open(); }

void ProxySerial::close() { serial_.close(); }

bool ProxySerial::isOpen() const { return serial_.isOpen(); }

size_t ProxySerial::available() { return serial_.available(); }

std::vector<uint8_t> ProxySerial::read(size_t size) {
  std::vector<uint8_t> chunk;
  // The library's vector overload appends (serial.cc:145); starting from an empty vector
  // makes the returned chunk exactly the bytes this read produced.
  serial_.read(chunk, size);
  if (tap_.enabled()) {
    tap_.publishFromDevice(chunk);
  }
  return chunk;
}

size_t ProxySerial::write(const std::vector<uint8_t> &data) {
  const size_t written = serial_.write(data);
  if (tap_.enabled()) {
    if (written == data.size()) {
      tap_.publishToDevice(data);
    } else {
      // Only bytes that actually left this process are TO_DEVICE. The library throws on a
      // short write today, so this is defensive rather than observed.
      tap_.publishToDevice(std::vector<uint8_t>(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(written)));
    }
  }
  return written;
}

}  // namespace hwcomm_proxy
