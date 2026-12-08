#ifndef OPEN_MOWER_ROS_SERIAL_GPS_DEVICE_H
#define OPEN_MOWER_ROS_SERIAL_GPS_DEVICE_H

// h4-brief §3.1 — design §4 site 5. The member that used to be `serial::Serial serial_;`
// is now an `hwcomm_proxy::ISerialPort` handle (composition, design §0 item 12): the
// production default is an un-armed `ProxySerial`, the test seam accepts a `ReplayPort`,
// and the record-mode arming is decided ONCE by the factory in `driver_gps_node.cpp`
// (cached bool, never per call). The vendored `serial` library stays byte-identical and
// is reached only through the proxy (H0 blob gate).

#include "gps_device.h"

#include <memory>
#include <string>

#include <hwcomm_proxy/i_serial_port.h>

namespace xbot {
    namespace driver {
        namespace gps {
            class SerialGpsDevice : public GpsDevice {
                public:
                    // Production default: the un-armed ProxySerial (no tap, no ROS
                    // participation). `driver_gps_node.cpp`'s factory passes the ARMED
                    // variant through the seam constructor below instead — one place
                    // decides what the byte source is (vesc_driver.cpp precedent, H2).
                    SerialGpsDevice();

                    // Test seam (and the armed-production path): the caller owns the
                    // backend choice — `ProxySerial` armed by the cached record flag, or
                    // `ReplayPort` over an authored fixture (no pty at unit level).
                    explicit SerialGpsDevice(std::unique_ptr<hwcomm_proxy::ISerialPort> port);

                    void set_serial_port(std::string port);
                    void set_baudrate(uint32_t baudrate);

                    bool check_parameters() override;
                    bool is_open() override;
                    bool open() override;
                    void close() override;
                    size_t read(std::vector<uint8_t> &buffer, size_t size) override;
                    size_t write(const uint8_t *data, size_t size) override;

                private:
                    std::unique_ptr<hwcomm_proxy::ISerialPort> port_;
                    // Renamed from `port_`: that name is now the seam handle (brief §3.1).
                    // Internal name only — no wire name touches it.
                    std::string serial_port_;
                    uint32_t baudrate_;
            };
        }
    }
}

#endif //OPEN_MOWER_ROS_SERIAL_GPS_DEVICE_H
