// driver_parse_test — h4-brief §4 (task-69). The GPS parse path fed by a fixture:
// fixture bytes -> ReplayPort -> the real SerialGpsDevice -> the real NmeaGpsInterface ->
// GpsState. No pty, no emitter (transport ruling, synthetic-fixtures §0): the unit-level byte
// source is the seam. Floors: fixture -> pose fields; short_no_fix -> no valid publish;
// missing datum in absolute mode -> named refusal rc 2; the F-4 bound assertions.
//
// `ament_add_gtest` links the gtest main; this file deliberately defines none.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <sys/wait.h>

#include <hwcomm_proxy/replay_port.h>

#include "../src/devices/serial_gps_device.h"
#include "../src/gps_log.h"
#include "../src/interfaces/gps_interface.h"
#include "../src/interfaces/nmea_gps_interface.h"

#ifndef GPS_DRIVER_BINARY
#error "GPS_DRIVER_BINARY must be defined by CMake (the built driver_gps_node, for the refusal legs)"
#endif
#ifndef GPS_TEST_DATA_DIR
#error "GPS_TEST_DATA_DIR must be defined by CMake (absolute path of test/data)"
#endif

namespace {

using xbot::driver::gps::GpsInterface;
using xbot::driver::gps::LogLevel;
using xbot::driver::gps::NmeaGpsInterface;
using xbot::driver::gps::SerialGpsDevice;
using hwcomm_proxy::ReplayPort;

std::string fixture(const char *name) {
  return std::string(GPS_TEST_DATA_DIR) + "/" + name;
}

// The deployment datum — the values `_gps.launch.py` hands the node from the corrected env
// copy (striga-ros2.env:42-44: OM_DATUM_LAT=61.23001016, OM_DATUM_LONG=29.60879847,
// OM_DATUM_HEIGHT=45.50). The fixture's authored position sits north-east of it; see
// test/data/README.md.
constexpr double DATUM_LAT = 61.23001016;
constexpr double DATUM_LON = 29.60879847;
constexpr double DATUM_H = 45.50;

// The position the NMEA block encodes: dd 23.8066100' N, ddd 36.5939502' E as written by the
// author helper (test/data/README.md manifest), i.e. 61 + 23.80661/60 N, 29 + 36.59395/60 E.
constexpr double FIX_LAT = 61.0 + 23.8066100 / 60.0;
constexpr double FIX_LON = 29.0 + 36.5939502 / 60.0;
// Authored in the GGA block: altitude 45.5 M, geoid separation 20.0 M.
constexpr double FIX_ALT = 45.5;
constexpr double FIX_GEOID = 20.0;

// Collects every state the interface reports, thread-safe (the interface reports from its
// own rx thread).
struct StateSink {
  std::mutex m;
  std::vector<GpsInterface::GpsState> states;
  std::vector<std::pair<std::string, LogLevel>> logs;

  void add(const GpsInterface::GpsState &s) {
    std::lock_guard<std::mutex> lk(m);
    states.push_back(s);
  }
  void addlog(const std::string &line, LogLevel level) {
    std::lock_guard<std::mutex> lk(m);
    logs.emplace_back(line, level);
  }
  size_t count() {
    std::lock_guard<std::mutex> lk(m);
    return states.size();
  }
  bool anyValidPosition() {
    std::lock_guard<std::mutex> lk(m);
    for (const auto &s : states) if (s.position_valid) return true;
    return false;
  }
  bool lastValid(GpsInterface::GpsState &out) {
    std::lock_guard<std::mutex> lk(m);
    for (auto it = states.rbegin(); it != states.rend(); ++it) {
      if (it->position_valid) { out = *it; return true; }
    }
    return false;
  }
  size_t logMatching(const std::string &needle) {
    std::lock_guard<std::mutex> lk(m);
    size_t n = 0;
    for (const auto &l : logs) if (l.first.find(needle) != std::string::npos) ++n;
    return n;
  }
};

// Run the interface over the fixture until the fixture is drained (the seam then answers
// empty-on-timeout), then stop it. Returns the sink the caller asserts on.
void drain_for(GpsInterface &iface, int milliseconds) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
  while (std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  iface.stop();
}

// ── 1. the valid block parses into a valid RTK fix at the authored position ────
TEST(DriverParse, nmea_absolute_fixture_yields_a_valid_rtk_fix_at_the_authored_position) {
  StateSink sink;
  ReplayPort *raw = nullptr;
  {
    auto replay = std::make_unique<ReplayPort>(fixture("gps__nmea_absolute__auth.uartlog"));
    raw = replay.get();
    auto device = std::make_unique<SerialGpsDevice>(std::move(replay));
    device->set_serial_port("/dev/ttyAMA2");
    device->set_baudrate(115200);

    NmeaGpsInterface iface(false, true);  // verbose off, reportEveryUpdate — the node's choice
    iface.set_log_function([&sink](const std::string &l, LogLevel lv) { sink.addlog(l, lv); });
    iface.set_datum(DATUM_LAT, DATUM_LON, DATUM_H);
    iface.set_mode(GpsInterface::ABSOLUTE);
    iface.set_device(device.get());
    iface.set_state_callback([&sink](const GpsInterface::GpsState &s) { sink.add(s); });

    ASSERT_TRUE(iface.start());
    drain_for(iface, 1500);

    // The fixture is the scenario it is named as — asserted while the port is still alive.
    EXPECT_EQ(raw->iface(), "gps");
    EXPECT_EQ(raw->protocol(), "nmea");
    EXPECT_NE(raw->provenance().find("authored@"), std::string::npos);
    EXPECT_EQ(raw->gapRecords(), 0u) << "an authored fixture declares no loss (fixtures §2 rule 3)";
    EXPECT_EQ(raw->fixtureToRecords(), 0u) << "this scenario injects only FROM bytes";
  }

  ASSERT_GT(sink.count(), 0u) << "no state was ever reported; parser or seam is broken";
  GpsInterface::GpsState st;
  ASSERT_TRUE(sink.lastValid(st)) << "no state carried position_valid; log lines:\n"
                                 << [&] {
                                      std::string all;
                                      for (auto &l : sink.logs) all += l.first + "\n";
                                      return all;
                                    }();

  // The authored numbers, and the RTK quality the block claims (GGA q=4, GSA 3D fix).
  EXPECT_NEAR(st.pos_lat, FIX_LAT, 1e-6);
  EXPECT_NEAR(st.pos_lon, FIX_LON, 1e-6);
  EXPECT_EQ(st.fix_type, GpsInterface::GpsState::FIX_3D);
  EXPECT_EQ(st.rtk_type, GpsInterface::GpsState::RTK_FIX);
  EXPECT_TRUE(st.motion_heading_valid);
  EXPECT_TRUE(st.position_accuracy_valid);

  // ABSOLUTE mode means the UTM position is carried relative to the datum. Recomputed here
  // with the same conversion the interface uses, so the assertion is about the arithmetic
  // the product performs — not about a hard-coded offset that could drift with the datum.
  double dn = 0, de = 0, zn = 0, ze = 0, zone1, zone2;
  robot_localization::navsat_conversions::LLtoUTM(FIX_LAT, FIX_LON, dn, de, zone1);
  robot_localization::navsat_conversions::LLtoUTM(DATUM_LAT, DATUM_LON, zn, ze, zone2);
  EXPECT_NEAR(st.pos_e, de - ze, 1e-6);
  EXPECT_NEAR(st.pos_n, dn - zn, 1e-6);
  EXPECT_NEAR(st.pos_u, FIX_ALT + FIX_GEOID - DATUM_H, 1e-6);
}

// ── 2. the no-fix block: bytes reach the parser, a valid position never appears ─
TEST(DriverParse, short_no_fix_stream_reaches_the_parser_and_never_yields_a_valid_position) {
  StateSink sink;
  auto replay = std::make_unique<ReplayPort>(fixture("gps__short_no_fix__auth.uartlog"));
  auto device = std::make_unique<SerialGpsDevice>(std::move(replay));
  device->set_serial_port("/dev/ttyAMA2");
  device->set_baudrate(115200);

  NmeaGpsInterface iface(false, true);
  iface.set_log_function([&sink](const std::string &l, LogLevel lv) { sink.addlog(l, lv); });
  iface.set_datum(DATUM_LAT, DATUM_LON, DATUM_H);
  iface.set_mode(GpsInterface::ABSOLUTE);
  iface.set_device(device.get());
  iface.set_state_callback([&sink](const GpsInterface::GpsState &s) { sink.add(s); });

  ASSERT_TRUE(iface.start());
  drain_for(iface, 1200);

  EXPECT_FALSE(sink.anyValidPosition()) << "a no-fix stream produced a valid position";
  // Proof the bytes were actually read and parsed, not silently swallowed: the interface's own
  // drop paths (invalid fix type / invalid lat-lon-height) are named in the log.
  const size_t dropped = sink.logMatching("invalid gnssFix") + sink.logMatching("invalid lat, lon, height");
  EXPECT_GT(dropped, 0u) << "the fixture never reached the parser; log lines:\n"
                        << [&] {
                             std::string all;
                             for (auto &l : sink.logs) all += l.first + "\n";
                             return all;
                           }();
}

// ── 3. C11: absolute mode with no datum is a named refusal with rc 2 ──────────
// Subprocess, because the exit code is the contract the supervisor sees. The same run also
// proves the parameter declarations in main: without them this would die as a
// ParameterNotDeclared escaping main (terminate, ~rc 250) with no named line at all.
TEST(DriverParse, absolute_mode_without_a_datum_refuses_by_name_with_rc2) {
  const std::string cmd =
      std::string("timeout 25 ") + GPS_DRIVER_BINARY +
      " --ros-args -p device_type:=serial -p serial_port:=/dev/ttyAMA2 -p baudrate:=115200"
      " -p mode:=absolute 2>&1";
  int code = -1;
  std::string out;
  std::FILE *pipe = ::popen(cmd.c_str(), "r");
  ASSERT_NE(pipe, nullptr);
  char line[4096];
  while (std::fgets(line, sizeof(line), pipe)) out += line;
  const int status = ::pclose(pipe);
  code = WIFEXITED(status) ? WEXITSTATUS(status) : (128 + WTERMSIG(status));

  EXPECT_EQ(code, 2) << "output was:\n" << out;
  EXPECT_NE(out.find("[driver_gps] You need to provide datum_lat and datum_long and datum_height"
                     " in order to use the absolute mode"),
            std::string::npos)
      << "output was:\n" << out;
  EXPECT_EQ(out.find("ParameterNotDeclared"), std::string::npos)
      << "a parameter throw escaped main — the C11 shape; output was:\n" << out;
}

// ── 4. F-4 bound, seam level: a drained replay is a silent port, not an EOF ────
// The contract (h4-brief §3.6): in REPLAY the driver never reaches a file-EOF. The seam
// blocks for the read timeout it was given, returns empty, keeps the port open, and the
// driver's read loop is unchanged by that.
TEST(DriverParse, a_drained_replay_read_is_empty_on_timeout_and_the_port_stays_open) {
  auto replay = std::make_unique<ReplayPort>(fixture("gps__short_no_fix__auth.uartlog"));
  ReplayPort *raw = replay.get();
  SerialGpsDevice device(std::move(replay));
  device.set_serial_port("/dev/ttyAMA2");
  device.set_baudrate(115200);
  device.set_log_function([](const std::string &, LogLevel) {});
  ASSERT_TRUE(device.open());

  // Drain the fixture.
  std::vector<uint8_t> buf;
  for (int i = 0; i < 5000; ++i) {
    if (device.read(buf, 64) == 0) break;
  }
  ASSERT_EQ(raw->available(), 0u) << "a drained fixture should report nothing available";

  for (int i = 0; i < 4; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    const size_t n = device.read(buf, 100);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - t0).count();
    EXPECT_EQ(n, 0u) << "read " << i << " returned bytes at a silent position";
    EXPECT_GE(ms, 90) << "a silent read must block for the configured timeout, not spin";
    EXPECT_TRUE(device.is_open()) << "emptiness is not closure — there is no EOF to reach";
  }
}

// ── 5. F-4 bound, in-process file mode: EOF is reached once and is bounded ─────
// The file path (`rx_thread_file`) is the only place a byte stream CAN end, and it is bound
// by contract rather than exercised as product behaviour: after EOF the thread logs once,
// returns, no further state is reported, and stop() joins cleanly.
//
// NOTE, honestly: `GpsInterface::start()` dereferences `device_` (gps_interface.cpp:236)
// even in file mode, and the node's own `device_type=file` branch never calls set_device().
// That is a pre-existing defect (measured identical at base 8f7c1bb41730), not something H4
// may fix outside its allow-list; the node-level consequence is measured at the named gate
// (acceptance/H4/run.md), and this leg sets a device precisely so the *boundedness* claim
// can be measured at all.
TEST(DriverParse, file_mode_reaches_eof_once_and_republishes_nothing_after_it) {
  // The raw NMEA bytes of the valid block, written out as a plain byte stream — file mode
  // reads raw bytes, never a uartlog (test/data/README.md, file-mode note).
  std::vector<uint8_t> bytes;
  {
    ReplayPort probe(fixture("gps__nmea_absolute__auth.uartlog"));
    ASSERT_TRUE(probe.open());
    std::vector<uint8_t> buf;
    while (probe.read(buf, 256) > 0) bytes.insert(bytes.end(), buf.begin(), buf.end());
  }
  ASSERT_FALSE(bytes.empty());

  const auto tmp = std::filesystem::temp_directory_path() / "h4_file_mode_stream.nmea";
  {
    std::FILE *f = std::fopen(tmp.c_str(), "wb");
    ASSERT_NE(f, nullptr);
    std::fwrite(bytes.data(), 1, bytes.size(), f);
    std::fclose(f);
  }

  StateSink sink;
  auto device = std::make_unique<SerialGpsDevice>();  // not read from; see the NOTE above
  device->set_serial_port("/dev/ttyAMA2");
  device->set_baudrate(115200);

  NmeaGpsInterface iface(false, true);
  iface.set_log_function([&sink](const std::string &l, LogLevel lv) { sink.addlog(l, lv); });
  iface.set_datum(DATUM_LAT, DATUM_LON, DATUM_H);
  iface.set_mode(GpsInterface::ABSOLUTE);
  iface.set_device(device.get());
  iface.set_state_callback([&sink](const GpsInterface::GpsState &s) { sink.add(s); });
  iface.set_file_name(tmp.string());

  ASSERT_TRUE(iface.start());
  // The stream is ~800 bytes at 100 us/byte; 1.5 s is generous.
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  const size_t after_eof = sink.count();
  EXPECT_GE(after_eof, 1u) << "the file stream produced no state at all";
  EXPECT_EQ(sink.logMatching("end of file"), 1u) << "EOF must be reported exactly once";
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_EQ(sink.count(), after_eof) << "a stale fix was republished after EOF";
  iface.stop();  // joins both threads: the interface survives EOF, it does not spin or exit
  std::error_code ec;
  std::filesystem::remove(tmp, ec);
}

}  // namespace
