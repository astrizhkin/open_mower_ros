#include "serial_gps_device.h"

#include <hwcomm_proxy/proxy_serial.h>

namespace xbot {
    namespace driver {
        namespace gps {
            SerialGpsDevice::SerialGpsDevice()
                    : port_(std::make_unique<hwcomm_proxy::ProxySerial>()) {
                // Un-armed by construction (h2-brief §3.4 rule inherited by H4): the tap is
                // armed only when the factory hands in an armed ProxySerial, so nothing here
                // reads an environment variable, ever.
            }

            SerialGpsDevice::SerialGpsDevice(std::unique_ptr<hwcomm_proxy::ISerialPort> port)
                    : port_(std::move(port)) {
            }

            void SerialGpsDevice::set_serial_port(std::string port) {
                serial_port_ = port;
            }

            void SerialGpsDevice::set_baudrate(uint32_t baudrate) {
                baudrate_ = baudrate;
            }

            bool SerialGpsDevice::check_parameters() {
                if (baudrate_ == 0) {
                    log("no baudrate set, can't start", ERROR);
                    return false;
                }
                if (serial_port_.empty()) {
                    log("no serial port set, can't start", ERROR);
                    return false;
                }
                return true;
            }

            bool SerialGpsDevice::is_open() {
                return port_->isOpen();
            }

            bool SerialGpsDevice::open() {
                log("opening serial port: " + serial_port_ + " with baudrate: " + std::to_string(baudrate_), INFO);
                try {
                    // Exact pre-port call order, kept deliberately (h4-brief §3.1):
                    // setPort -> setBaudrate -> setTimeout -> open.
                    port_->setPort(serial_port_);
                    port_->setBaudrate(baudrate_);
                    // The lvalue idiom survives verbatim (C10, H2 review :370): the seam
                    // speaks `serial::Timeout` (i_serial_port.h), and a GPS-side abstraction
                    // of the timeout type is NOT part of H4.
                    auto to = serial::Timeout::simpleTimeout(100);
                    port_->setTimeout(to);
                    port_->open();
                    return true;
                } catch (std::exception &e) {
                    log("error opening serial port.", ERROR);
                    return false;
                }
            }

            void SerialGpsDevice::close() {
                port_->close();
            }

            size_t SerialGpsDevice::read(std::vector<uint8_t> &buffer, size_t size) {
                // The seam returns the chunk instead of appending to the caller's vector
                // (i_serial_port.h: "This seam returns the chunk instead"). The pre-port
                // library call appended, and the only caller (gps_interface.cpp rx_thread)
                // cleared the buffer before every read — so replace-with-chunk is
                // byte-identical to the old append-into-empty, and the tap sees exactly the
                // bytes the read produced (one append, one place).
                buffer = port_->read(size);
                return buffer.size();
            }

            size_t SerialGpsDevice::write(const uint8_t *data, size_t size) {
                return port_->write(std::vector<uint8_t>(data, data + size));
            }
        }
    }
}
