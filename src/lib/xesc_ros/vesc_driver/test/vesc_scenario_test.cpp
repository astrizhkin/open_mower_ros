// The five H2 VESC scenarios, driven through the REAL driver classes over `ReplayPort`
// (h2-brief §4, hwcomm-proxy-design §3 + §6 line 4). No pty, no emitter, no device: the
// fixture is the wire and `vesc_interface.cpp`'s own scanner/parsers are the thing under test.
//
// What each scenario is for, in the brief's words (§4 / fixtures §H2):
//   fw52                 the leniency path — the shipped Flipsky 75100 firmware is 5.2 and the
//                        gate at vesc_interface.cpp:253-257 accepts only 5.3 as CONNECTED
//   fw53                 the gate's accept branch, so the leniency result is proven to be a
//                        gate and not a blanket "everything is incompatible"
//   state_stream         COMM_GET_VALUES decoding into XescState fields
//   silence              open-retry loop (:95-110) + the 1000 ms response watchdog (:192-200)
//   garbage_then_frame   the out-of-sync discard path (:132-137, :163-167)
// plus three that the acceptance lines ask for beyond the five: the TX request cadence
// (fixtures §H2 "the emitter captures TO bytes and the test asserts the request cadence"),
// publish visibility on /hwcomm/serial_traffic, and delete-through-base-pointer (N3).
//
// Case counting, stated honestly because a grep over-counts: this file contains
// **8 TEST cases**. `grep -c "TEST(" ` also matches nothing extra here, but the package's
// serial-side sibling (src/lib/serial/test/loopback_test.cpp) does have that problem — see
// H2's §5 line about 5 real cases and 6 grep hits.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <hwcomm_msgs/msg/serial_traffic.hpp>
#include <hwcomm_proxy/publishing_port.h>
#include <hwcomm_proxy/replay_port.h>

#include "vesc_driver/vesc_driver.h"
#include "vesc_driver/vesc_interface.h"
#include "vesc_driver/vesc_packet.h"
#include "xesc_interface/xesc_interface.h"

#ifndef VESC_TEST_DATA_DIR
#define VESC_TEST_DATA_DIR "."
#endif

namespace {

std::string fixture(const std::string &scenario) {
  return std::string(VESC_TEST_DATA_DIR) + "/vesc__" + scenario + "__auth.uartlog";
}

/// Captures the driver's own error/status callbacks. `VescInterface` reports everything —
/// errors AND the "got FW from VESC x.y" status line — through this one handler, so the
/// handler is a first-class assertion surface, not just a log sink.
///
/// Shared and pointed-at, not passed by value: `ErrorHandlerFunction` is a `std::function`,
/// and a sink holding a `std::mutex` is not copy-constructible (the compiler says so with a
/// static assertion inside `<functional>`, which is a confusing error site).
struct ErrorSink {
  mutable std::mutex mu;  // mutable: the read-side assertions lock it from const methods
  std::vector<std::string> lines;

  void add(const std::string &line) {
    std::lock_guard<std::mutex> lk(mu);
    lines.push_back(line);
  }
  bool saw(const std::string &needle) const {
    std::lock_guard<std::mutex> lk(mu);
    for (const auto &l : lines) {
      if (l.find(needle) != std::string::npos) {
        return true;
      }
    }
    return false;
  }
  /// For assertion messages: a driver that did not reach an expected state is far easier to
  /// read about when the message carries what the driver itself said.
  std::string dump() const {
    std::lock_guard<std::mutex> lk(mu);
    std::string out;
    for (const auto &l : lines) {
      out += "\n      [" + l + "]";
    }
    return out;
  }
  size_t count() const {
    std::lock_guard<std::mutex> lk(mu);
    return lines.size();
  }
};

using ErrorSinkPtr = std::shared_ptr<ErrorSink>;

ErrorSinkPtr newSink() {
  auto sink = std::make_shared<ErrorSink>();
  return sink;
}

template <typename Pred>
bool waitFor(Pred pred, int timeout_ms) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return pred();
}

constexpr int kWaitMs = 5000;

}  // namespace

// ---------------------------------------------------------------- scenario 1: fw52 ---------

TEST(VescScenario, Fw52TakesTheLeniencyPath) {
  auto errors = newSink();
  hwcomm_proxy::ReplayPort port(fixture("fw52"));
  vesc_driver::VescInterface iface(
      [errors](const std::string &line) { errors->add(line); }, port);

  iface.start("/dev/probe");
  vesc_driver::VescStatusStruct status{};
  const bool got = waitFor([&] {
    iface.get_status(&status);
    return status.connection_state == vesc_driver::CONNECTED_INCOMPATIBLE_FW;
  }, kWaitMs);
  iface.stop();

  EXPECT_TRUE(got) << "never reached CONNECTED_INCOMPATIBLE_FW. driver said:" << errors->dump();
  EXPECT_EQ(5, status.fw_version_major);
  EXPECT_EQ(2, status.fw_version_minor);
  EXPECT_TRUE(errors->saw("got FW from VESC 5.2"));
}

// ---------------------------------------------------------------- scenario 2: fw53 ---------

TEST(VescScenario, Fw53IsTheGateNotTheException) {
  auto errors = newSink();
  hwcomm_proxy::ReplayPort port(fixture("fw53"));
  vesc_driver::VescInterface iface(
      [errors](const std::string &line) { errors->add(line); }, port);

  iface.start("/dev/probe");
  vesc_driver::VescStatusStruct status{};
  const bool got = waitFor([&] {
    iface.get_status(&status);
    return status.connection_state == vesc_driver::CONNECTED;
  }, kWaitMs);
  iface.stop();

  EXPECT_TRUE(got) << "FW 5.3 did not reach CONNECTED — the gate would be dead code";
  EXPECT_EQ(5, status.fw_version_major);
  EXPECT_EQ(3, status.fw_version_minor);
}

// ----------------------------------------------------------- scenario 3: state_stream ------

TEST(VescScenario, StateStreamDecodesIntoStatusFields) {
  auto errors = newSink();
  hwcomm_proxy::ReplayPort port(fixture("state_stream"));
  vesc_driver::VescInterface iface(
      [errors](const std::string &line) { errors->add(line); }, port);

  iface.start("/dev/probe");
  vesc_driver::VescStatusStruct status{};
  // One FWVersion packet + three Values packets, and `seq` is bumped by both
  // (vesc_interface.cpp:221 and :244).
  const bool got = waitFor([&] {
    iface.get_status(&status);
    return status.seq >= 4;
  }, kWaitMs);
  // The request cadence is a time property, and under ASAP replay the four fixture packets
  // arrive inside the first milliseconds. Waiting only for `seq` therefore sampled the port
  // before the update thread's first 20 ms sleep had ended (measured: 0 writes at that
  // instant, which is what made this assertion red the first time). Wait for the requests.
  waitFor([&] { return port.written().size() >= 3; }, kWaitMs);
  const auto written = port.written();
  iface.stop();

  ASSERT_TRUE(got) << "the Values packets never decoded (seq=" << status.seq << ")";

  // The THIRD Values record, which is what a fresh get_status() returns. Values are the
  // fixture's own numbers divided by the getters' scales (vesc_packet.cpp).
  EXPECT_DOUBLE_EQ(47.0, status.temperature_pcb);      // 470 / 10
  EXPECT_DOUBLE_EQ(63.1, status.temperature_motor);    // 631 / 10
  EXPECT_DOUBLE_EQ(14.0, status.current_motor);        // 1400 / 100
  EXPECT_DOUBLE_EQ(9.5, status.current_input);         // 950 / 100
  EXPECT_DOUBLE_EQ(9000.0, status.speed_erpm);
  EXPECT_DOUBLE_EQ(23.8, status.voltage_input);        // 238 / 10
  EXPECT_EQ(246912u, status.tacho);
  EXPECT_EQ(197530u, status.tacho_absolute);
  EXPECT_EQ(4, status.fault_code);                     // FAULT_CODE_ABS_OVER_CURRENT

  // `direction` is derived from the sign of eRPM (vesc_interface.cpp:238). The third packet
  // is positive, and the middle one is negative — so a run that reached seq>=4 saw the sign
  // flip at least once; asserting the final value pins the derivation.
  EXPECT_FALSE(status.direction);
  EXPECT_GE(written.size(), 3u) << "no state requests were sent once connected";
}

// -------------------------------------------------------------- scenario 4: silence --------

TEST(VescScenario, SilenceKeepsTheDriverUpAndRetrying) {
  auto errors = newSink();
  hwcomm_proxy::ReplayPort port(fixture("silence"));
  // Two refusals, so the driver's "port not there" path runs twice and its 1 s retry
  // (vesc_interface.cpp:104-107, `sleep(1)` inside the catch) is actually exercised.
  port.refuseOpen(2);
  vesc_driver::VescInterface iface(
      [errors](const std::string &line) { errors->add(line); }, port);

  iface.start("/dev/absent-probe");

  // Early on the state is DISCONNECTED — the driver did not give up, it is looping.
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  vesc_driver::VescStatusStruct status{};
  iface.get_status(&status);
  EXPECT_EQ(vesc_driver::DISCONNECTED, status.connection_state);

  // Then the open succeeds and the driver sits in WAITING_FOR_FW, asking, and the response
  // watchdog fires ("response timout. requesting FW ..." at :195). A driver that died on the
  // missing device would satisfy neither half.
  const bool opened = waitFor([&] {
    iface.get_status(&status);
    return status.connection_state == vesc_driver::WAITING_FOR_FW;
  }, kWaitMs);
  const bool watchdog = waitFor([&] { return errors->saw("response timout. requesting FW"); }, kWaitMs);
  iface.stop();

  EXPECT_TRUE(opened) << "the retry loop never got the port open";
  EXPECT_TRUE(watchdog) << "the 1000 ms response watchdog never fired";
  EXPECT_GE(port.openAttempts(), 3u) << "expected two refusals and then a successful open";

  // The other half of the silent-bus contract: a driver with nothing answering keeps ASKING.
  // The fixture produced no FROM bytes at all, so any write on this port is the update
  // thread's firmware request (vesc_interface.cpp:66-70, the 250 ms gate) — and the request
  // must be byte-exact, because that is the byte sequence a real VESC has to recognise.
  const bool asked = waitFor([&] { return !port.written().empty(); }, kWaitMs);
  EXPECT_TRUE(asked) << "the driver never sent a firmware request into the silence";
  if (!port.written().empty()) {
    EXPECT_EQ(vesc_driver::VescPacketRequestFWVersion().getFrame(), port.written().front())
        << "the first request on the wire is not a COMM_FW_VERSION frame";
  }
}

// ----------------------------------------------------- scenario 5: garbage_then_frame ------

TEST(VescScenario, OutOfSyncBytesAreDiscardedAndTheFrameStillDecodes) {
  auto errors = newSink();
  hwcomm_proxy::ReplayPort port(fixture("garbage_then_frame"));
  vesc_driver::VescInterface iface(
      [errors](const std::string &line) { errors->add(line); }, port);

  iface.start("/dev/probe");
  vesc_driver::VescStatusStruct status{};
  const bool got = waitFor([&] {
    iface.get_status(&status);
    return status.connection_state == vesc_driver::CONNECTED;
  }, kWaitMs);
  // The scanner reports the junk it stepped over. Either wording counts — which one fires
  // depends on whether the junk is still in the buffer when a frame is found
  // (:132-137 "unknown data leading valid frame" vs :163-167 "discarding N bytes").
  const bool discard_reported = waitFor([&] { return errors->saw("Out-of-sync with VESC"); }, 1000);
  iface.stop();

  EXPECT_TRUE(got) << "the frame after the junk never decoded";
  EXPECT_TRUE(discard_reported) << "the driver silently swallowed the out-of-sync bytes";
}

// --------------------------------------------------------- TX cadence (fixtures §H2) -------

TEST(VescScenario, DriverWritesRequestsAndNeverReceivesThemBack) {
  auto errors = newSink();
  hwcomm_proxy::ReplayPort port(fixture("fw53"));
  vesc_driver::VescInterface iface(
      [errors](const std::string &line) { errors->add(line); }, port, /*state_request_millis=*/20);

  iface.start("/dev/probe");
  vesc_driver::VescStatusStruct status{};
  waitFor([&] {
    iface.get_status(&status);
    return status.connection_state == vesc_driver::CONNECTED;
  }, kWaitMs);
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  auto written = port.written();
  iface.stop();

  // The two request classes, byte for byte, straight from the package's own packet classes.
  const auto fw_frame = vesc_driver::VescPacketRequestFWVersion().getFrame();
  const auto values_frame = vesc_driver::VescPacketRequestValues().getFrame();

  ASSERT_FALSE(written.empty()) << "the driver never wrote a single request";
  size_t fw_requests = 0, values_requests = 0, other = 0;
  for (const auto &w : written) {
    if (w == fw_frame) {
      ++fw_requests;
    } else if (w == values_frame) {
      ++values_requests;
    } else {
      ++other;
    }
  }
  EXPECT_EQ(0u, other) << "a written frame is neither request — byte-exact framing broke";
  // No assertion on `fw_requests` here, deliberately: under ASAP replay the fixture answers
  // the firmware question before the driver asks it (the driver reads whatever the wire
  // offers; it does not gate reads on its own requests), so the first byte the driver writes
  // is already a state request. Measured: first written frame is `02 01 04 40 84 03` —
  // COMM_GET_VALUES. The "driver asks for the firmware while WAITING_FOR_FW" path is pinned
  // in the silence scenario, where nothing answers and that gate is the only thing running.
  // 20 ms pacing over 120 ms of CONNECTED time is several requests, not one.
  EXPECT_GE(values_requests, 2u) << "the state-request cadence is not being kept";

  // And note what is NOT asserted here: that a written frame never arrives back as FROM
  // bytes. That property belongs to the replay backend and is pinned in hwcomm_proxy's own
  // seam_test (WritesAreCapturedAndNeverEchoedBack); re-checking it against the driver would
  // only compare the same vector with itself.
}

// -------------------------------------------------- publish visibility on the pinned topic --

TEST(VescPublish, DriverTrafficAppearsOnHwcommSerialTraffic) {
  // h2-brief §4: topic name, both direction constants with the correct roles, payload
  // byte-exact against the fixture — measured from a real in-process subscriber while the
  // real driver is running.
  auto node = std::make_shared<rclcpp::Node>("vesc_publish_probe");
  node->declare_parameter("serial_port", "/dev/probe");
  node->declare_parameter("motor_pole_pairs", 4);

  std::mutex mu;
  std::vector<hwcomm_msgs::msg::SerialTraffic> got;
  // The subscriber exists BEFORE the driver starts. That ordering is not decoration: record
  // mode publishes with SensorDataQoS (design §0 item 3 — best-effort, volatile), and a
  // volatile publisher has nothing to hand a late joiner, so a fixture byte published before
  // the endpoint attached is legitimately gone. Asserting visibility of bytes that were
  // already on the wire would be testing the middleware's history policy, not the tap.
  auto sub = node->create_subscription<hwcomm_msgs::msg::SerialTraffic>(
      hwcomm_proxy::kSerialTrafficTopic, rclcpp::SensorDataQoS(),
      [&](const hwcomm_msgs::msg::SerialTraffic &m) {
        std::lock_guard<std::mutex> lk(mu);
        got.push_back(m);
      });

  // ONE_X, not ASAP: pacing comes from the fixtures' epoch-ns gaps, so `state_stream`'s four
  // records are served at ~0, 100, 200 and 300 ms instead of all inside the first
  // millisecond — the timing condition fixtures-doc §2 rule 2 asks for when a test is
  // timing-dependent. It also means a first record that misses matching still leaves three
  // more to prove the byte-exactness.
  auto replay = std::make_unique<hwcomm_proxy::ReplayPort>(fixture("state_stream"),
                                                           hwcomm_proxy::ReplayPort::Speed::ONE_X);
  auto port = std::make_unique<hwcomm_proxy::PublishingPort>(*replay, node.get(), "/dev/probe", true);

  // Let the two endpoints match before anything is on the wire. src/open_mower/AGENTS.md is
  // explicit that a zero from a just-started graph can be an empty discovery cache, and a
  // visibility test whose first record races that window is a flaky test.
  std::this_thread::sleep_for(std::chrono::milliseconds(250));

  vesc_driver::VescDriver driver(node, std::move(port));

  // A spinning thread, not `spin_some()` in the polling loop. The first version of this test
  // polled with spin_some() and burned a core for the whole 10 s window while delivering
  // nothing to the assertion loop: `spin_some()` with its default zero max-duration does not
  // wait in the wait set, so the loop and the delivery thread starve each other and the
  // messages show up only after the loop is over (measured: 81 delivered, 0 inspected).
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::atomic<bool> spinning{true};
  std::thread spinner([&] {
    while (spinning.load()) {
      exec.spin_some(std::chrono::milliseconds(20));
    }
  });

  // Collect until the fixture has been fully served, not merely until the first record of
  // each direction shows up. The first version exited on the first FROM+TO pair, which under
  // ONE_X pacing stopped at ~250 ms and left three of the four records unread — the
  // byte-exactness check then compared one record against four.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  size_t from_records = 0, to_records = 0;
  while (std::chrono::steady_clock::now() < deadline) {
    // Recomputed from scratch every poll. The first version incremented the counters inside
    // the poll loop, so each iteration re-counted messages it had already counted; the
    // predicate was satisfied on the second iteration (~5 ms in), which ended the wait before
    // the driver's first 20 ms request or the fixture's 100/200/300 ms records had happened.
    {
      std::lock_guard<std::mutex> lk(mu);
      from_records = 0;
      to_records = 0;
      for (const auto &m : got) {
        if (m.direction == hwcomm_msgs::msg::SerialTraffic::DIRECTION_FROM_DEVICE) {
          ++from_records;
        } else if (m.direction == hwcomm_msgs::msg::SerialTraffic::DIRECTION_TO_DEVICE) {
          ++to_records;
        }
      }
    }
    if (from_records >= 4 && to_records >= 1) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  spinning.store(false);
  spinner.join();
  exec.remove_node(node);
  driver.stop();

  // Diagnostics that make a red run readable: which endpoints the middleware sees from inside
  // this process, and how much actually landed.
  std::string topics;
  for (const auto &kv : node->get_topic_names_and_types()) {
    topics += " " + kv.first;
  }
  const std::string graph =
      std::string("\n  graph topics:") + topics +
      "\n  count_publishers=" + std::to_string(node->count_publishers(hwcomm_proxy::kSerialTrafficTopic)) +
      "  count_subscribers=" + std::to_string(node->count_subscribers(hwcomm_proxy::kSerialTrafficTopic)) +
      "  messages_received=" + std::to_string(got.size()) +
      "  from_records=" + std::to_string(from_records) +
      "  to_records=" + std::to_string(to_records);

  EXPECT_GE(from_records, 4u) << "the fixture's four records never all reached the topic"
                             << graph;
  EXPECT_GE(to_records, 1u) << "no TO_DEVICE record for the driver's requests" << graph;
  bool bad_direction = false, wrong_port = false;
  {
    std::lock_guard<std::mutex> lk(mu);
    for (const auto &m : got) {
      if (m.port != "/dev/probe") {
        wrong_port = true;
      }
      if (m.direction != hwcomm_msgs::msg::SerialTraffic::DIRECTION_FROM_DEVICE &&
          m.direction != hwcomm_msgs::msg::SerialTraffic::DIRECTION_TO_DEVICE) {
        bad_direction = true;
      }
    }
  }
  EXPECT_FALSE(bad_direction) << "a record carried a direction outside the two constants";
  EXPECT_FALSE(wrong_port) << "a record carried a port other than the one the port object was built with";

  // Byte-exact in both directions. The FROM records, concatenated in arrival order, must be
  // exactly the fixture's FROM bytes — that is design §6 line 4's standard ("same payloads",
  // no invented framing) — and every TO record must be byte-identical to one of the two
  // request frames the package itself builds.
  const auto fw_frame = vesc_driver::VescPacketRequestFWVersion().getFrame();
  const auto values_frame = vesc_driver::VescPacketRequestValues().getFrame();
  std::vector<uint8_t> from_concat;
  size_t unrecognised_to = 0, values_to = 0;
  {
    std::lock_guard<std::mutex> lk(mu);
    for (const auto &m : got) {
      if (m.direction == hwcomm_msgs::msg::SerialTraffic::DIRECTION_FROM_DEVICE) {
        from_concat.insert(from_concat.end(), m.data.begin(), m.data.end());
      } else if (m.data == values_frame) {
        ++values_to;
      } else if (m.data != fw_frame) {
        ++unrecognised_to;
      }
    }
  }
  EXPECT_EQ(0u, unrecognised_to) << "a published TO record is byte-different from both request frames";
  EXPECT_GE(values_to, 1u) << "no COMM_GET_VALUES request was ever published; the driver should be connected";

  // The fixture's FROM bytes, re-read directly by the same backend the recorder will use.
  hwcomm_proxy::ReplayPort again(fixture("state_stream"));
  again.open();
  std::vector<uint8_t> fixture_bytes;
  while (true) {
    const auto chunk = again.read(64);
    if (chunk.empty()) {
      break;
    }
    fixture_bytes.insert(fixture_bytes.end(), chunk.begin(), chunk.end());
  }
  ASSERT_FALSE(fixture_bytes.empty()) << "the fixture yielded no FROM bytes";
  EXPECT_EQ(fixture_bytes, from_concat) << "the tapped FROM bytes are not the fixture bytes";
}

// ------------------------------------------------------------- N3: delete through base -----

TEST(VescN3, DeletingThroughTheBasePointerRunsTheDerivedDestructor) {
  // The façade owns its driver as `xesc_interface::XescInterface *` and deletes it through
  // that pointer (xesc_driver.cpp:55 at the base). With a non-virtual base destructor that is
  // undefined behaviour and the derived destructor — whose job is `VescInterface::~VescInterface()`
  // -> stop(), i.e. joining the rx and update threads — never runs.
  auto node = std::make_shared<rclcpp::Node>("vesc_n3_probe");
  node->declare_parameter("serial_port", "/dev/probe");
  node->declare_parameter("motor_pole_pairs", 4);

  auto replay = std::make_unique<hwcomm_proxy::ReplayPort>(fixture("fw53"));
  auto *observer = replay.get();  // outlives the driver: it is owned by this test

  xesc_interface::XescInterface *base =
      new vesc_driver::VescDriver(node, std::move(replay));

  // Precondition: the driver is actually running — it has written at least one request, so
  // its threads are live and there is something for the destructor to join.
  ASSERT_TRUE(waitFor([&] { return !observer->written().empty(); }, kWaitMs))
      << "the driver never started requesting, so this test would prove nothing";

  delete base;  // <-- through the base pointer

  const size_t after_delete = observer->written().size();
  std::this_thread::sleep_for(std::chrono::milliseconds(150));  // > the 20 ms request period
  // If the derived destructor had been skipped, the update thread would still be writing.
  EXPECT_EQ(after_delete, observer->written().size())
      << "the driver kept writing after delete — the derived destructor did not run";
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
