// L-C unit suite: the FROZEN seam as mower_comms' LL loop uses it (h5-brief §4, brief
// :710-713 send-guard leg; precedent src/lib/xbot_driver_gps/test/driver_parse_test.cpp:42,120).
// The monolithic main is never linked here — this suite pins the seam contract the node's
// guards rest on: per-byte read(1) granularity (§0.3 ruling), the isOpen()/refuseOpen()
// signal truth, write-side record capture, and silent-position reads returning empty rather
// than throwing.
#include "gtest/gtest.h"

#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

#include <hwcomm_proxy/replay_port.h>

#include "boost/crc.hpp"
#include "COBS.h"
#include "ll_datatypes.h"

#ifndef MOWER_TEST_DATA_DIR
#error "MOWER_TEST_DATA_DIR must be defined by CMake (absolute path of test/data)"
#endif

namespace {
std::string fixture(const char *name) {
  return std::string(MOWER_TEST_DATA_DIR) + "/" + name;
}
}  // namespace

TEST(ReplaySeam, NominalHeaderIsTheScenarioItClaims) {
  hwcomm_proxy::ReplayPort port(fixture("mower__nominal__auth.uartlog"));
  EXPECT_EQ(port.iface(), "mower_ll");
  EXPECT_EQ(port.protocol(), "mower_ll");
  EXPECT_EQ(port.fromRecords(), 120u);   // the author helper's count — fixture self-proof
  EXPECT_EQ(port.fixtureToRecords(), 0u);  // TX discipline: nothing authored TO, capture-only
}

TEST(ReplaySeam, PerByteReadReassemblesTheFirstStatusFrame) {
  hwcomm_proxy::ReplayPort port(fixture("mower__nominal__auth.uartlog"));
  port.setPort("/irrelevant/for/replay");
  port.setBaudrate(115200);
  port.setTimeout(serial::Timeout::simpleTimeout(100));
  port.open();
  ASSERT_TRUE(port.isOpen());

  std::vector<uint8_t> frame;
  // the node's exact loop shape: read(1) per iteration, split on 0x00
  for (size_t guard = 0; guard < 4096; ++guard) {
    const std::vector<uint8_t> chunk = port.read(1);
    if (chunk.empty()) continue;  // silent position, same as the library
    ASSERT_EQ(chunk.size(), 1u) << "the seam must answer read(1) with AT MOST one byte";
    if (chunk[0] == 0x00) break;
    frame.push_back(chunk[0]);
  }
  ASSERT_FALSE(frame.empty());
  std::vector<uint8_t> decoded(frame.size());
  const size_t n = COBS::decode(frame.data(), frame.size(), decoded.data());
  ASSERT_EQ(n, sizeof(struct ll_status));
  boost::crc_ccitt_type crc;
  crc.process_bytes(decoded.data(), n - 2);
  EXPECT_EQ(crc.checksum(), *(uint16_t *)(decoded.data() + n - 2));
  EXPECT_EQ(decoded[0], PACKET_ID_LL_STATUS);
}

TEST(ReplaySeam, RefuseOpenKeepsIsOpenFalseAndThrowsTheLibraryError) {
  // the node's open-block catch (:1274-1297) and the send guard both read isOpen(); pin that
  // a refused open leaves the guard's precondition false and throws serial::IOException.
  hwcomm_proxy::ReplayPort port(fixture("mower__nominal__auth.uartlog"));
  port.refuseOpen(1);
  EXPECT_FALSE(port.isOpen());
  EXPECT_THROW(port.open(), serial::IOException);
  EXPECT_FALSE(port.isOpen());
  EXPECT_EQ(port.openAttempts(), 1u);
  port.open();  // second attempt succeeds — the 5 s retry loop shape depends on this
  EXPECT_TRUE(port.isOpen());
}

TEST(ReplaySeam, SendGuardPreconditionWritesOneRecordPerCall) {
  // Mirror of configTracker executeUpdate's guard (:710-713 pre-port): the guarded send only
  // happens when isOpen() && allow_send; ReplayPort's written() then shows exactly one entry
  // per write() call — frame-level write, the node's sendLLMessage(:176) spelling.
  hwcomm_proxy::ReplayPort port(fixture("mower__nominal__auth.uartlog"));
  bool allow_send = false;
  auto guardedSend = [&](const std::vector<uint8_t> &frame) -> bool {
    if (!(port.isOpen() && allow_send)) return false;
    port.write(frame);
    return true;
  };
  const std::vector<uint8_t> frame{0xAA, 0x00};
  EXPECT_FALSE(guardedSend(frame));           // closed port
  port.open();
  EXPECT_FALSE(guardedSend(frame));           // open but allow_send false (boot window)
  EXPECT_TRUE(port.written().empty());
  allow_send = true;
  EXPECT_TRUE(guardedSend(frame));
  ASSERT_EQ(port.written().size(), 1u);
  EXPECT_EQ(port.written()[0], frame);
  port.close();
  EXPECT_FALSE(port.isOpen());                // close() truth after open
}

TEST(ReplaySeam, SilentBoardFixtureReadsEmptyNotThrowing) {
  // board_silence: zero FROM records. A quiet position must answer empty (the loop's
  // `if (bytes_read)` branch), not throw — the same posture as serial::Serial on a quiet port.
  hwcomm_proxy::ReplayPort port(fixture("mower__board_silence__auth.uartlog"));
  port.open();
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_TRUE(port.read(1).empty());
  const auto dt = std::chrono::steady_clock::now() - t0;
  EXPECT_LT(dt, std::chrono::seconds(2));  // timeout-bounded, never a hang
  EXPECT_EQ(port.fromRecords(), 0u);
}

TEST(ReplaySeam, ConfigBootFixtureAnswersAreReadableThroughTheSeam) {
  hwcomm_proxy::ReplayPort port(fixture("mower__config_boot__auth.uartlog"),
                                hwcomm_proxy::ReplayPort::Speed::ASAP);
  port.open();
  size_t status_frames = 0, cfg_frames = 0;
  std::vector<uint8_t> frame;
  for (size_t guard = 0; guard < 200000 && (status_frames < 3 || cfg_frames < 1); ++guard) {
    const std::vector<uint8_t> chunk = port.read(1);
    if (chunk.empty()) break;
    if (chunk[0] == 0x00) {
      std::vector<uint8_t> decoded(frame.size());
      const size_t n = COBS::decode(frame.data(), frame.size(), decoded.data());
      if (n == sizeof(struct ll_status)) ++status_frames;
      if (n == sizeof(struct ll_high_level_config)) ++cfg_frames;
      frame.clear();
    } else {
      frame.push_back(chunk[0]);
    }
  }
  EXPECT_GE(status_frames, 3u);
  EXPECT_GE(cfg_frames, 1u);
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
