#include "hwcomm_proxy/publishing_port.h"

namespace hwcomm_proxy {

PublishingPort::PublishingPort(ISerialPort &inner, rclcpp::Node *node, const std::string &port, bool enable_record,
                              const std::string &topic)
    : inner_(inner) {
  setPort(port);
  tap_.init(node, port, enable_record, topic);
}

void PublishingPort::setPort(const std::string &port) {
  inner_.setPort(port);
}

void PublishingPort::setBaudrate(uint32_t baudrate) { inner_.setBaudrate(baudrate); }

void PublishingPort::setTimeout(const serial::Timeout &timeout) { inner_.setTimeout(timeout); }

std::vector<uint8_t> PublishingPort::read(size_t size) {
  std::vector<uint8_t> chunk = inner_.read(size);
  if (tap_.enabled()) {
    tap_.publishFromDevice(chunk);
  }
  return chunk;
}

size_t PublishingPort::write(const std::vector<uint8_t> &data) {
  const size_t written = inner_.write(data);
  written_.push_back(data);
  if (tap_.enabled()) {
    tap_.publishToDevice(data);
  }
  return written;
}

}  // namespace hwcomm_proxy
