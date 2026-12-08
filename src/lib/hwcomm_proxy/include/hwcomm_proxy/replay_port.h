#ifndef HWCOMM_PROXY_REPLAY_PORT_H_
#define HWCOMM_PROXY_REPLAY_PORT_H_

// `uartlog/v1` replay backend (task-63, design §3; fixtures-doc §2/§3). Serves a fixture's
// FROM bytes through the same `ISerialPort` seam a real device uses, so a driver test runs
// `fixture -> proxy(REPLAY) -> the real driver class` with **no pty, no socat, no emitter**
// at unit level (h2-brief §4's transport correction: the pty-emitter wording in fixtures §H2
// predates this seam; pty stays for the full-stack line).
//
// What the parser is strict about, because the fixture format is the contract:
//  * a file with no parseable `# uartlog/v1` header is REFUSED at load (fixtures §3: "a
//    fixture without a parseable uartlog/v1 header fails the test that loads it") — a silent
//    empty replay would otherwise pass every "did the driver see it" assertion by accident;
//  * a fixture carrying `GAP` records, or declaring `rec_loss` > 0, is refused unless
//    `allowLoss(true)` is called first (fixtures §2 rule 3: "a lossy fixture may not silently
//    pass a framing test");
//  * only `FROM` records are ever injected. `TO` records in a fixture are ignored with a
//    count available from `fixtureToRecords()` — the TX discipline is that a driver's written
//    bytes are CAPTURED and asserted, never fed back in (fixtures §2 rule 1, h2-brief §4).
//
// Semantics that match the library the seam replaces (design §3):
//  * `read(size)` returns a partial chunk bounded by `size` — never more than requested — so
//    the driver's own frame scanner sees byte-exactly what a real wire gives it. One record
//    is never split across fixture records, but a record larger than `size` is served over
//    several reads, which is what a 5-byte `bytes_needed` read does against a 59-byte frame.
//  * a silent position blocks for the timeout that `setTimeout` set and then returns empty;
//    it does not throw, because that is what `serial::Serial` does on a quiet port
//    (`unix.cc` read with a read_timeout; the H0 loopback test pins the same behavior).
//  * `refuseOpen(n)` makes the next n `open()` calls throw `serial::IOException`, which is how
//    the `silence` scenario exercises the driver's 1 s open-retry loop
//    (`vesc_interface.cpp:95-110`) without a missing /dev node.

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <serial/serial.h>

#include "hwcomm_proxy/i_serial_port.h"

namespace hwcomm_proxy {

/// Anything that stops a fixture from being a faithful source: unreadable file, missing or
/// malformed `uartlog/v1` header, undeclared loss. Throwing is deliberate: a test that loads
/// a broken fixture must fail loudly, not replay zero bytes.
class ReplayError : public std::runtime_error {
 public:
  explicit ReplayError(const std::string &what) : std::runtime_error(what) {}
};

class ReplayPort : public ISerialPort {
 public:
  /// Pacing knob (design §3, qa §9.3): ONE_X preserves inter-record gaps from the fixture's
  /// epoch-ns stamps; ASAP serves as fast as the reader asks. Tests use ASAP unless the
  /// assertion is about driver timing.
  enum class Speed { ONE_X, ASAP };

  /// `allow_loss` must be decided before the file is read, because the loss check happens at
  /// load: a setter could not undo a refusal. Callers that want the lossy file pass true and
  /// then assert on `gapRecords()` themselves.
  explicit ReplayPort(const std::string &path, Speed speed = Speed::ASAP, bool allow_loss = false);

  void setPort(const std::string &port) override { port_ = port; }
  void setBaudrate(uint32_t baudrate) override { baudrate_ = baudrate; }
  void setTimeout(const serial::Timeout &timeout) override { timeout_ = timeout; }

  void open() override;
  void close() override { open_ = false; }
  bool isOpen() const override { return open_; }

  /// Bytes of the current record not yet served. Zero at a silent position, which is what
  /// makes the driver's `available()`-driven read size behave as it does on a real port.
  size_t available() override;

  std::vector<uint8_t> read(size_t size) override;

  /// Captured, never re-injected. Each call appends one entry, so a test can assert the
  /// driver's request cadence and its exact TO bytes.
  size_t write(const std::vector<uint8_t> &data) override;

  /// Make the next `times` open() attempts throw, simulating "the device is not there yet".
  void refuseOpen(unsigned times) { open_refusals_ = times; }
  unsigned openAttempts() const { return open_attempts_; }

  /// Fixture statistics, for assertions that a scenario actually contained what it claims.
  size_t fromRecords() const { return from_index_.size(); }
  size_t fixtureToRecords() const { return to_record_count_; }
  size_t gapRecords() const { return gap_record_count_; }
  const std::vector<std::vector<uint8_t>> &written() const { return written_; }
  const std::string &path() const { return path_; }

  /// Header fields, kept for the assertions that a fixture is the scenario it is named as.
  const std::string &iface() const { return iface_; }
  const std::string &protocol() const { return protocol_; }
  const std::string &provenance() const { return provenance_; }

 private:
  struct Record {
    uint64_t epoch_ns = 0;
    std::vector<uint8_t> bytes;
  };

  std::string path_;
  Speed speed_;
  std::vector<Record> from_index_;  // FROM records, in file order
  size_t from_pos_ = 0;             // index into from_index_
  size_t byte_pos_ = 0;             // offset inside the record at from_pos_
  uint64_t last_epoch_ns_ = 0;
  bool have_last_epoch_ = false;

  size_t to_record_count_ = 0;
  size_t gap_record_count_ = 0;
  std::vector<std::vector<uint8_t>> written_;

  bool open_ = false;
  unsigned open_refusals_ = 0;
  unsigned open_attempts_ = 0;
  bool allow_loss_ = false;

  std::string port_;
  uint32_t baudrate_ = 115200;
  serial::Timeout timeout_ = serial::Timeout::simpleTimeout(100);

  std::string iface_, protocol_, provenance_;
};

}  // namespace hwcomm_proxy

#endif  // HWCOMM_PROXY_REPLAY_PORT_H_
