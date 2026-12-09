// gps_seam_test — h4-brief §3.1 / §4 (task-69). The serial seam of the GPS device: what
// `SerialGpsDevice` does to its `hwcomm_proxy::ISerialPort`, and what the seam promises back.
//
// In-process, no pty, no NET_ADMIN (the pty legs are the named gates under
// team/epic/epic-1-ros2/acceptance/H4/, not ctest entries — H3 precedent, so "could not ask"
// stays distinguishable from a failure). The byte source is the frozen ReplayPort over the
// authored fixtures in test/data/ — see test/data/README.md for what those bytes are.
//
// `ament_add_gtest` links the gtest main; this file deliberately defines none.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include <sys/wait.h>

#include <hwcomm_proxy/i_serial_port.h>
#include <hwcomm_proxy/proxy_serial.h>
#include <hwcomm_proxy/replay_port.h>
#include <serial/serial.h>

#include <rclcpp/rclcpp.hpp>

#include "../src/devices/gps_device.h"
#include "../src/devices/serial_gps_device.h"
#include "../src/gps_log.h"

#ifndef GPS_DRIVER_BINARY
#error "GPS_DRIVER_BINARY must be defined by CMake (the built driver_gps_node to refuse in a subprocess)"
#endif
#ifndef GPS_TEST_DATA_DIR
#error "GPS_TEST_DATA_DIR must be defined by CMake (absolute path of test/data)"
#endif

namespace {

using xbot::driver::gps::LogLevel;
using xbot::driver::gps::SerialGpsDevice;
using hwcomm_proxy::ISerialPort;
using hwcomm_proxy::ReplayPort;

std::string fixture(const char *name) {
  return std::string(GPS_TEST_DATA_DIR) + "/" + name;
}

// ── the fixture file, read the way the tests need it: FROM bytes concatenated ──
std::vector<uint8_t> unhex(const std::string &s) {
  std::vector<uint8_t> out;
  for (size_t i = 0; i + 1 < s.size(); i += 2) {
    out.push_back(static_cast<uint8_t>(std::stoi(s.substr(i, 2), nullptr, 16)));
  }
  return out;
}

// Parse the `uartlog/v1` record lines (not the header) into the bytes the ReplayPort will
// serve, so an assertion can compare against the file itself rather than a copy of it that
// could drift. `FROM` only — `TO` records are captured, never injected (fixtures §2 rule 1).
std::vector<uint8_t> fixture_from_bytes(const std::string &path) {
  std::vector<uint8_t> all;
  std::FILE *f = std::fopen(path.c_str(), "r");
  EXPECT_NE(f, nullptr) << "cannot open fixture " << path;
  if (!f) return all;
  char line[65536];
  while (std::fgets(line, sizeof(line), f)) {
    const std::string s(line);
    if (s.empty() || s[0] == '#') continue;
    const auto t1 = s.find('\t');
    const auto t2 = s.find('\t', t1 + 1);
    if (t1 == std::string::npos || t2 == std::string::npos) continue;
    const std::string dir = s.substr(t1 + 1, t2 - t1 - 1);
    if (dir == "FROM") {
      for (const auto b : unhex(s.substr(t2 + 1))) all.push_back(b);
    }
  }
  std::fclose(f);
  return all;
}

// ── 1. call order + the lvalue timeout idiom (brief §3.1, C10) ────────────────
// The pre-port order was setPort -> setBaudrate -> setTimeout -> open, with the Timeout
// built as an lvalue. A spy port records the order and keeps the Timeout it was handed, so
// the assertion is about the product code's calls, not about a comment.
class SpyPort : public ISerialPort {
 public:
  std::vector<std::string> calls;
  std::string port_set_to;
  uint32_t baud_set_to = 0;
  serial::Timeout timeout{1, 2, 3, 4, 5};  // deliberately not a Timeout we would pass

  void setPort(const std::string &port) override { calls.emplace_back("setPort"); port_set_to = port; }
  void setBaudrate(uint32_t baudrate) override { calls.emplace_back("setBaudrate"); baud_set_to = baudrate; }
  void setTimeout(const serial::Timeout &timeout_in) override {
    calls.emplace_back("setTimeout");
    timeout = timeout_in;
  }
  void open() override { calls.emplace_back("open"); opened = true; }
  void close() override { calls.emplace_back("close"); opened = false; }
  bool isOpen() const override { return opened; }
  size_t available() override { calls.emplace_back("available"); return 0; }
  std::vector<uint8_t> read(size_t) override { calls.emplace_back("read"); return {}; }
  size_t write(const std::vector<uint8_t> &data) override {
    calls.emplace_back("write");
    return data.size();
  }
  bool opened = false;
};

TEST(GpsSeam, open_calls_the_seam_in_the_pre_port_order_with_the_100ms_lvalue_timeout) {
  auto spy = std::make_unique<SpyPort>();
  SpyPort *raw = spy.get();
  SerialGpsDevice device(std::move(spy));
  device.set_serial_port("/dev/ttyAMA2");
  device.set_baudrate(115200);
  device.set_log_function([](const std::string &, LogLevel) {});

  ASSERT_TRUE(device.open());
  EXPECT_EQ(raw->calls,
            (std::vector<std::string>{"setPort", "setBaudrate", "setTimeout", "open"}));
  EXPECT_EQ(raw->port_set_to, "/dev/ttyAMA2");
  EXPECT_EQ(raw->baud_set_to, 115200u);
  // Exactly `serial::Timeout::simpleTimeout(100)` (serial.h:112), field by field: the idiom
  // survived the port as an lvalue handed to setTimeout (C10, H2 review :370) rather than as
  // a temporary or a GPS-side timeout abstraction.
  const serial::Timeout expected = serial::Timeout::simpleTimeout(100);
  EXPECT_EQ(raw->timeout.inter_byte_timeout, expected.inter_byte_timeout);
  EXPECT_EQ(raw->timeout.read_timeout_constant, expected.read_timeout_constant);
  EXPECT_EQ(raw->timeout.read_timeout_multiplier, expected.read_timeout_multiplier);
  EXPECT_EQ(raw->timeout.write_timeout_constant, expected.write_timeout_constant);
  EXPECT_EQ(raw->timeout.write_timeout_multiplier, expected.write_timeout_multiplier);
  EXPECT_EQ(raw->timeout.read_timeout_constant, 100u);
}

// ── 2. read-chunk concatenation == the fixture, byte for byte ─────────────────
TEST(GpsSeam, read_chunks_concatenate_to_the_fixture_bytes_and_never_exceed_the_request) {
  const std::string path = fixture("gps__nmea_absolute__auth.uartlog");
  auto replay = std::make_unique<ReplayPort>(path);
  ReplayPort *raw = replay.get();
  SerialGpsDevice device(std::move(replay));
  device.set_serial_port("/dev/ttyAMA2");
  device.set_baudrate(115200);
  device.set_log_function([](const std::string &, LogLevel) {});
  ASSERT_TRUE(device.open());

  std::vector<uint8_t> got;
  size_t max_chunk = 0;
  std::vector<uint8_t> buf;
  for (int i = 0; i < 500; ++i) {
    const size_t n = device.read(buf, 7);  // 5-byte-ish reads are what the scanner asks for
    if (n == 0) break;                     // silent position: the seam's answer, not an EOF
    max_chunk = std::max(max_chunk, n);
    got.insert(got.end(), buf.begin(), buf.end());
  }
  const std::vector<uint8_t> want = fixture_from_bytes(path);
  ASSERT_FALSE(want.empty());
  EXPECT_LE(max_chunk, 7u) << "the seam must never hand back more than was asked for";
  EXPECT_EQ(got, want) << "replayed bytes differ from the fixture (" << got.size()
                       << " vs " << want.size() << ")";
  EXPECT_TRUE(device.is_open()) << "an exhausted fixture is a silent port, not a closed one";
  EXPECT_EQ(raw->fromRecords(), 4u) << "the scenario claims four FROM records";
}

// ── 3. write passthrough, byte identical, counted ─────────────────────────────
TEST(GpsSeam, write_passes_the_exact_bytes_through_and_reports_the_count) {
  auto replay = std::make_unique<ReplayPort>(fixture("gps__nmea_absolute__auth.uartlog"));
  ReplayPort *raw = replay.get();
  SerialGpsDevice device(std::move(replay));
  device.set_log_function([](const std::string &, LogLevel) {});
  ASSERT_TRUE(device.open());

  const std::string cmd = "$GNGGA,195959.000*1A\r\n";
  const size_t written = device.write(reinterpret_cast<const uint8_t *>(cmd.data()), cmd.size());
  EXPECT_EQ(written, cmd.size());
  ASSERT_EQ(raw->written().size(), 1u) << "one write call, one captured entry";
  const std::vector<uint8_t> &cap = raw->written().front();
  ASSERT_EQ(cap.size(), cmd.size());
  EXPECT_TRUE(std::equal(cap.begin(), cap.end(), cmd.begin()));
  // Captured, never re-injected (ReplayPort header): nothing the driver wrote comes back as
  // input bytes, so a TX assertion cannot be satisfied by its own echo.
}

// ── 4. the device-level named refusals, with the preserved strings ────────────
TEST(GpsSeam, check_parameters_refuses_missing_baud_and_missing_port_by_name) {
  std::vector<std::pair<std::string, LogLevel>> lines;
  SerialGpsDevice device;  // production default (un-armed ProxySerial), never opened here
  device.set_log_function([&lines](const std::string &m, LogLevel l) { lines.emplace_back(m, l); });

  device.set_baudrate(0);
  device.set_serial_port("/dev/ttyAMA2");
  EXPECT_FALSE(device.check_parameters());
  device.set_baudrate(115200);
  device.set_serial_port("");
  EXPECT_FALSE(device.check_parameters());
  device.set_serial_port("/dev/ttyAMA2");
  EXPECT_TRUE(device.check_parameters());

  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0].first, "no baudrate set, can't start");
  EXPECT_EQ(lines[1].first, "no serial port set, can't start");
  EXPECT_EQ(lines[0].second, xbot::driver::gps::ERROR);
  EXPECT_EQ(lines[1].second, xbot::driver::gps::ERROR);
}

// ── 5. the product binary's invalid device_type refusal (C11, rc 2) ───────────
// Subprocess on purpose: the refusal is about the exit code the supervisor sees.
// Without the typed parameter declarations in main, this run would die as an
// rclcpp::exceptions::ParameterNotDeclared escaping main (terminate, rc 250-ish) and never
// print the named line — which is precisely the C11 failure the brief forbids.
struct SubprocessResult {
  int code = -1;
  std::string output;
};

SubprocessResult run_binary(const std::string &binary, const std::string &ros_args) {
  SubprocessResult r;
  const std::string cmd = "timeout 25 " + binary + " --ros-args " + ros_args + " 2>&1";
  std::FILE *pipe = ::popen(cmd.c_str(), "r");
  if (!pipe) { r.code = -2; return r; }
  char line[4096];
  while (std::fgets(line, sizeof(line), pipe)) r.output += line;
  const int status = ::pclose(pipe);
  r.code = WIFEXITED(status) ? WEXITSTATUS(status) : (128 + WTERMSIG(status));
  return r;
}

TEST(GpsSeam, product_binary_refuses_an_unknown_device_type_by_name_with_rc2) {
  const SubprocessResult r = run_binary(GPS_DRIVER_BINARY, "-p device_type:=modem");
  EXPECT_EQ(r.code, 2) << "output was:\n" << r.output;
  EXPECT_NE(r.output.find("[driver_gps] Invalid device type"), std::string::npos)
      << "output was:\n" << r.output;
}

// ── 6. the absent-device path: the seam throws, the device reports false ──────
TEST(GpsSeam, a_missing_device_makes_open_return_false_and_keeps_the_named_line) {
  auto replay = std::make_unique<ReplayPort>(fixture("radio__silence__auth.uartlog"));
  ReplayPort *raw = replay.get();
  raw->refuseOpen(2);
  std::vector<std::pair<std::string, LogLevel>> lines;
  SerialGpsDevice device(std::move(replay));
  device.set_serial_port("/dev/ttyAMA2");
  device.set_baudrate(115200);
  device.set_log_function([&lines](const std::string &m, LogLevel l) { lines.emplace_back(m, l); });

  EXPECT_FALSE(device.open()) << "the seam throws serial::IOException; the device must absorb it";
  EXPECT_FALSE(device.is_open());
  EXPECT_FALSE(device.open());
  EXPECT_TRUE(device.open()) << "the third attempt is not refused — this is the retry path";
  EXPECT_EQ(raw->openAttempts(), 3u);
  bool named = false;
  for (const auto &l : lines) if (l.first == "error opening serial port.") named = true;
  EXPECT_TRUE(named) << "the driver's own line must be the one the operator sees";
}

// ── 7. arming is a construction decision, not a per-call check ───────────────
// The production default ctor is un-armed: no publisher appears on the graph at all
// (h2-brief §3.4, design §0 item 2 — the OFF path adds nothing to discovery).
TEST(GpsSeam, the_production_default_is_unarmed_and_an_armed_proxy_adds_the_tap_publisher) {
  rclcpp::init(0, nullptr);
  {
    rclcpp::Node node("gps_seam_arm_probe");

    SerialGpsDevice unarmed;  // exactly what the node gets when nothing arms it
    EXPECT_FALSE(unarmed.is_open());

    hwcomm_proxy::ProxySerial off(&node, "/dev/ttyAMA2", false);
    EXPECT_FALSE(off.recording()) << "record mode is a cached bool decided once, OFF unless armed";
    // Counted BEFORE anything armed exists: an un-armed proxy must leave the topic off the
    // discovery graph entirely (h2-brief §3.4 / design §0 item 2 — the OFF path is
    // indistinguishable from no code).
    EXPECT_EQ(node.count_publishers(hwcomm_proxy::kSerialTrafficTopic), 0u)
        << "an un-armed proxy must not put the topic on the graph";
    {
      hwcomm_proxy::ProxySerial on(&node, "/dev/ttyAMA2", true);
      EXPECT_TRUE(on.recording());
      rclcpp::spin_some(node.get_node_base_interface());
      EXPECT_GE(node.count_publishers(hwcomm_proxy::kSerialTrafficTopic), 1u)
          << "the armed proxy's publisher must be discoverable";
    }
  }
  rclcpp::shutdown();
}

}  // namespace
