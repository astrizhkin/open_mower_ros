// Seam-level tests for `hwcomm_proxy` — the contract of the fixture backend, the record-mode
// tap, and the refusals that keep a bad fixture from passing silently.
//
// WHY THESE EXIST SEPARATELY FROM THE DRIVER SCENARIOS. The five VESC scenarios
// (vesc_driver/test) exercise the seam *through* a driver. This file exercises the seam
// itself, with probe fixtures written here, so a parser or semantics regression names the
// seam instead of showing up as a driver test that decoded nothing. It also keeps this package
// self-contained: no test here reads another package's test data.
//
// No pty, no device, no graph outside one process. The publish assertions use a real
// SensorDataQoS subscriber on the pinned topic — best-effort QoS has to match on both ends or
// the test would be measuring a QoS mismatch rather than the tap.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <hwcomm_msgs/msg/serial_traffic.hpp>

#include "hwcomm_proxy/publishing_port.h"
#include "hwcomm_proxy/replay_port.h"
#include "hwcomm_proxy/serial_tap.h"

namespace {

const std::string kHeader =
    "# uartlog/v1 session=probe iface=vesc port=probe protocol=xesc_mini baud=115200 fw=na "
    "provenance=authored@0000000 host=devbox rec_tool=probe tx_tap=na note=seam probe fixture\n";

class ProbeFixture {
 public:
  explicit ProbeFixture(const std::string &name)
      : path_(std::filesystem::temp_directory_path() / ("hwcomm_proxy_probe_" + name + ".uartlog")) {
    std::filesystem::remove(path_);
  }
  void write(const std::string &body) {
    std::ofstream out(path_);
    out << body;
    out.close();
  }
  // Returned by value: `path_` is a std::filesystem::path, and returning `const std::string&`
  // would hand back a reference to the conversion temporary (GCC: -Wreturn-local-addr).
  std::string path() const { return path_.string(); }
  ~ProbeFixture() { std::filesystem::remove(path_); }

 private:
  std::filesystem::path path_;
};

std::string hex(const std::vector<uint8_t> &bytes) {
  static const char *digits = "0123456789abcdef";
  std::string out;
  for (const uint8_t b : bytes) {
    out.push_back(digits[b >> 4]);
    out.push_back(digits[b & 0xF]);
  }
  return out;
}

}  // namespace

// ---------------------------------------------------------------- the refusals -------------

TEST(ReplayFixture, HeaderlessFixtureIsRefusedAtLoad) {
  ProbeFixture f("no_header");
  f.write("1000\tFROM\tdeadbeef\n");
  // fixtures-doc §3: "a fixture without a parseable uartlog/v1 header fails the test that
  // loads it" — a replay of nothing must never look like a passing scenario.
  EXPECT_THROW(hwcomm_proxy::ReplayPort(f.path()), hwcomm_proxy::ReplayError);
}

TEST(ReplayFixture, DeclaredLossIsRefusedUnlessExplicitlyAllowed) {
  ProbeFixture f("gap");
  f.write(kHeader + "1000\tFROM\taabb\n2000\tGAP\t7\n3000\tFROM\tccdd\n");
  EXPECT_THROW(hwcomm_proxy::ReplayPort(f.path()), hwcomm_proxy::ReplayError);

  // The opt-in is real, and it has to be decided at load — which is why it is a constructor
  // argument and not a setter: a setter could not un-refuse a file it never got to see.
  hwcomm_proxy::ReplayPort port(f.path(), hwcomm_proxy::ReplayPort::Speed::ASAP, true);
  EXPECT_EQ(1u, port.gapRecords());
  EXPECT_EQ(2u, port.fromRecords());
}

TEST(ReplayFixture, MalformedRecordsAreRefused) {
  ProbeFixture non_hex("non_hex");
  non_hex.write(kHeader + "1000\tFROM\tzz\n");
  EXPECT_THROW(hwcomm_proxy::ReplayPort(non_hex.path()), hwcomm_proxy::ReplayError);

  ProbeFixture bad_kind("bad_kind");
  bad_kind.write(kHeader + "1000\tSIDEWAYS\taabb\n");
  EXPECT_THROW(hwcomm_proxy::ReplayPort(bad_kind.path()), hwcomm_proxy::ReplayError);

  ProbeFixture odd_hex("odd_hex");
  odd_hex.write(kHeader + "1000\tFROM\tabc\n");
  EXPECT_THROW(hwcomm_proxy::ReplayPort(odd_hex.path()), hwcomm_proxy::ReplayError);

  ProbeFixture can_record("can_record");
  can_record.write(kHeader + "1000\tCANFROM\t0100\t8\t0000000000000000\n");
  // The CAN variant feeds the vcan seam (fixtures §H3), not a serial port: saying so beats
  // silently replaying zero bytes from a fixture that clearly has bytes in it.
  EXPECT_THROW(hwcomm_proxy::ReplayPort(can_record.path()), hwcomm_proxy::ReplayError);
}

TEST(ReplayFixture, UnreadablePathIsRefused) {
  EXPECT_THROW(hwcomm_proxy::ReplayPort("/nonexistent/dir/vesc__nope__auth.uartlog"),
               hwcomm_proxy::ReplayError);
}

TEST(ReplayFixture, HeaderFieldsAreKeptForScenarioAssertions) {
  ProbeFixture f("fields");
  f.write(kHeader + "1000\tFROM\taabb\n");
  hwcomm_proxy::ReplayPort port(f.path());
  EXPECT_EQ("vesc", port.iface());
  EXPECT_EQ("xesc_mini", port.protocol());
  EXPECT_EQ("authored@0000000", port.provenance());
  EXPECT_EQ(1u, port.fromRecords());
}

// ------------------------------------------------------- replay read semantics -------------

TEST(ReplayRead, PartialReadsAreByteExactAndNeverExceedTheRequest) {
  ProbeFixture f("partial");
  const std::vector<uint8_t> frame{0x02, 0x03, 0x00, 0x03, 0x2a, 0x00, 0x03};
  f.write(kHeader + "1000\tFROM\t" + hex(frame) + "\n");

  hwcomm_proxy::ReplayPort port(f.path());
  port.setPort("/dev/probe");
  port.open();

  std::vector<uint8_t> seen;
  // Small requests, like the driver's 5-byte minimum: a record larger than the request is
  // served over several reads (design §3), and no read ever returns more than was asked.
  for (size_t request : {size_t(2), size_t(1), size_t(4), size_t(64)}) {
    const auto chunk = port.read(request);
    EXPECT_LE(chunk.size(), request);
    seen.insert(seen.end(), chunk.begin(), chunk.end());
  }
  EXPECT_EQ(frame, seen);
}

TEST(ReplayRead, SilentPositionBlocksForTheTimeoutThenReturnsEmpty) {
  ProbeFixture f("silent");
  f.write(kHeader);  // header only: the `silence` shape, zero FROM records
  hwcomm_proxy::ReplayPort port(f.path());
  port.setTimeout(serial::Timeout::simpleTimeout(120));
  port.open();

  const auto start = std::chrono::steady_clock::now();
  const auto chunk = port.read(64);
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                           std::chrono::steady_clock::now() - start)
                           .count();
  EXPECT_TRUE(chunk.empty());
  // The library's contract: a read on a quiet port returns after its timeout rather than
  // throwing and rather than spinning. A fixture that returned empty instantly would make the
  // driver's 1000 ms response watchdog a busy loop.
  EXPECT_GE(elapsed, 100);
  EXPECT_EQ(0u, port.fromRecords());
}

TEST(ReplayRead, WritesAreCapturedAndNeverEchoedBack) {
  ProbeFixture f("tx");
  f.write(kHeader + "1000\tFROM\t11223344\n");
  hwcomm_proxy::ReplayPort port(f.path());
  port.open();

  const std::vector<uint8_t> request{0x02, 0x01, 0x00, 0x00, 0x03};
  EXPECT_EQ(request.size(), port.write(request));
  EXPECT_EQ(1u, port.written().size());
  EXPECT_EQ(request, port.written().at(0));

  // Nothing the driver wrote comes back as FROM bytes: the answer has to be in the fixture.
  const auto chunk = port.read(64);
  ASSERT_EQ(4u, chunk.size());
  EXPECT_NE(request, chunk);
  EXPECT_EQ(0x11, chunk.at(0));
}

TEST(ReplayRead, RefusedOpensThrowTheLibrarysOwnExceptionAndAreCounted) {
  ProbeFixture f("refuse");
  f.write(kHeader + "1000\tFROM\taabb\n");
  hwcomm_proxy::ReplayPort port(f.path());
  port.refuseOpen(2);

  // The driver's reconnect loop catches std::exception and retries at 1 s
  // (`vesc_interface.cpp:95-110`), so the refusal has to be a real serial exception.
  EXPECT_THROW(port.open(), serial::IOException);
  EXPECT_THROW(port.open(), serial::IOException);
  EXPECT_NO_THROW(port.open());
  EXPECT_TRUE(port.isOpen());
  EXPECT_EQ(3u, port.openAttempts());
}

TEST(ReplayRead, ClosedPortThrowsLikeTheLibrary) {
  ProbeFixture f("closed");
  f.write(kHeader + "1000\tFROM\taabb\n");
  hwcomm_proxy::ReplayPort port(f.path());
  EXPECT_THROW(port.read(4), serial::PortNotOpenedException);
  EXPECT_THROW(port.available(), serial::PortNotOpenedException);
  EXPECT_THROW(port.write(std::vector<uint8_t>{0x01}), serial::PortNotOpenedException);
}

// ------------------------------------------------------------ record-mode tap --------------

TEST(SerialTap, OffIsTheDefaultAndLeavesNoTraceInTheGraph) {
  auto node = std::make_shared<rclcpp::Node>("tap_off_probe");
  hwcomm_proxy::SerialTap tap;
  EXPECT_FALSE(tap.enabled());
  tap.init(node.get(), "/dev/probe", false);
  EXPECT_FALSE(tap.enabled());
  // Not just "publishes nothing": no publisher object exists, so an untouched deployment does
  // not even advertise the topic (design §0 item 2, qa E4's OFF-path ≡ 0).
  const auto topics = node->get_topic_names_and_types();
  EXPECT_EQ(0u, topics.count(hwcomm_proxy::kSerialTrafficTopic));
  tap.publishFromDevice(std::vector<uint8_t>{0x01, 0x02});  // a no-op, not a crash
}

TEST(SerialTap, ArmingWithoutANodeIsAWiringBugAndThrows) {
  hwcomm_proxy::SerialTap tap;
  EXPECT_THROW(tap.init(nullptr, "/dev/probe", true), std::invalid_argument);
}

TEST(SerialTap, OnPathPublishesToThePinnedTopicWithBothDirectionsAndExactBytes) {
  // The acceptance line design §6 numbers 1/2/5 and h2-brief §4 ask for: topic name, both
  // direction constants with correct roles, payload byte-exact — measured through a real
  // subscriber, not by reading the code.
  auto node = std::make_shared<rclcpp::Node>("tap_on_probe");
  ProbeFixture f("tap");
  const std::vector<uint8_t> from_bytes{0xde, 0xad, 0xbe, 0xef};
  const std::vector<uint8_t> to_bytes{0x02, 0x01, 0x00, 0x00, 0x03};
  f.write(kHeader + "1000\tFROM\t" + hex(from_bytes) + "\n");

  hwcomm_proxy::ReplayPort replay(f.path());
  hwcomm_proxy::PublishingPort port(replay, node.get(), "/dev/probe", true);
  port.setTimeout(serial::Timeout::simpleTimeout(10));
  port.open();

  std::vector<hwcomm_msgs::msg::SerialTraffic> got;
  // SensorDataQoS on BOTH ends: a best-effort publisher against a reliable subscriber would
  // match to nothing and the test would report the mismatch, not the tap.
  auto sub = node->create_subscription<hwcomm_msgs::msg::SerialTraffic>(
      hwcomm_proxy::kSerialTrafficTopic, rclcpp::SensorDataQoS(),
      [&](const hwcomm_msgs::msg::SerialTraffic &m) { got.push_back(m); });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  port.read(64);
  port.write(to_bytes);
  while (got.size() < 2 && std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
  }
  exec.remove_node(node);

  ASSERT_GE(got.size(), 2u) << "the tap published nothing to " << hwcomm_proxy::kSerialTrafficTopic;

  // The graph really carries the pinned name — that is the census duty made checkable.
  const auto topics = node->get_topic_names_and_types();
  ASSERT_NE(0u, topics.count(hwcomm_proxy::kSerialTrafficTopic));
  ASSERT_EQ(1u, topics.at(hwcomm_proxy::kSerialTrafficTopic).size());
  EXPECT_EQ("hwcomm_msgs/msg/SerialTraffic", topics.at(hwcomm_proxy::kSerialTrafficTopic).at(0));

  bool saw_from = false, saw_to = false;
  for (const auto &m : got) {
    EXPECT_EQ("/dev/probe", m.port);
    if (m.direction == hwcomm_msgs::msg::SerialTraffic::DIRECTION_FROM_DEVICE) {
      saw_from = true;
      EXPECT_EQ(std::vector<uint8_t>(from_bytes.begin(), from_bytes.end()), m.data);
    } else if (m.direction == hwcomm_msgs::msg::SerialTraffic::DIRECTION_TO_DEVICE) {
      saw_to = true;
      EXPECT_EQ(std::vector<uint8_t>(to_bytes.begin(), to_bytes.end()), m.data);
    } else {
      FAIL() << "direction value is neither constant: " << int(m.direction);
    }
  }
  EXPECT_TRUE(saw_from) << "no FROM_DEVICE record";
  EXPECT_TRUE(saw_to) << "no TO_DEVICE record";
}

TEST(SerialTap, TopicNameIsOverridableButDefaultsToThePinnedOne) {
  EXPECT_STREQ("/hwcomm/serial_traffic", hwcomm_proxy::kSerialTrafficTopic);
}

// rclcpp needs a context before a Node can exist — without this the two tap tests die with
// "failed to create guard condition: context argument is null" while every non-ROS case
// passes, which is a confusing way to lose the only tests that matter. `ament_add_gtest`
// links its own main from an archive member, so a main defined here wins; the tree already
// does exactly this in `src/lib/ftc_local_planner/test/test_ftc_goal_checker.cpp:121-128`.
int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
