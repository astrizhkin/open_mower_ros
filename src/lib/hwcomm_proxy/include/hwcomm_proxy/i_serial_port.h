#ifndef HWCOMM_PROXY_I_SERIAL_PORT_H_
#define HWCOMM_PROXY_I_SERIAL_PORT_H_

// The serial seam (task-63, hwcomm-proxy-design-2026-12-08.md §1). One interface, two
// backends: `ProxySerial` (a real device, optionally tapped) and `ReplayPort` (a fixture,
// no device). Drivers hold a reference to this and know nothing else.
//
// WHY THIS SHAPE. The method list is the design's sketch "frozen as written" —
// open/read(size_t)/write(vector)/available — plus `close`, `setPort`, `setBaudrate`,
// `setTimeout` and `isOpen`, which the design defers to the call sites ("as the call
// sites need … the sites' actual methods are already grep-visible"). Measured for site 1
// (`vesc_interface.cpp`, read in full at this tip): `isOpen()` at :95, `setPort()`/`open()`
// at :102-103, `close()` at :185/:204, `available()` at :172, `read(vector&,n)` at :174 and
// `write(frame)` at :284 (through send()). So `isOpen` is in: it is the driver's reconnect
// state machine, not an extra. `setBaudrate` is in because the ctor semantics of site 1
// (`115200` + `simpleTimeout(100)` at `vesc_interface.cpp:41-43`) have to be expressible
// without a `serial::Serial` constructor sneaking back into a driver.
//
// read(size_t) returns the bytes that arrived — fewer than requested is the normal case,
// and an empty return means the read timeout expired (design §3: "a silent fixture position
// makes read block for the requested timeout then return empty, matching serial::Serial
// timeout semantics"). Throwing behaviour is part of the contract the reconnect loops
// depend on (H0 review §3: "serial::Serial throws … any replacement must preserve throwing
// semantics"); `ProxySerial` propagates what the library throws, and `ReplayPort` throws
// the same exception types where it simulates a device.
//
// No edit ever lands inside `src/lib/serial/`: the library stays byte-identical at
// `69e0372` and is used through composition (design §0 item 12, the H0 blob-id gate).

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <serial/serial.h>  // serial::Timeout — the timeout type the seam speaks

namespace hwcomm_proxy {

class ISerialPort {
 public:
  virtual ~ISerialPort() = default;

  virtual void setPort(const std::string &port) = 0;
  virtual void setBaudrate(uint32_t baudrate) = 0;
  virtual void setTimeout(const serial::Timeout &timeout) = 0;

  virtual void open() = 0;
  virtual void close() = 0;
  virtual bool isOpen() const = 0;

  virtual size_t available() = 0;

  // At most `size` bytes; fewer is normal; empty means the timeout expired.
  virtual std::vector<uint8_t> read(size_t size) = 0;

  // Returns the number of bytes actually written.
  virtual size_t write(const std::vector<uint8_t> &data) = 0;
};

}  // namespace hwcomm_proxy

#endif  // HWCOMM_PROXY_I_SERIAL_PORT_H_
