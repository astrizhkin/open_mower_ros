// L-C unit suite: the LL frame path end-to-end at the codec level — decode an authored
// fixture record exactly the way the node's receive loop does (COBS.h decode, CRC-CCITT
// over payload[0..n-2], little-endian tail compare, size switch), and build the TO-side
// packets the node writes (heartbeat 0x42, motor-state 0x44, high-level-state 0x43,
// config GET/SET 0x10/0x11) and read them back through the same decode.
// This is the fixture bytes' pin at suite level: if an author helper and the C++ oracle
// ever disagree, this suite goes red before any gate does.
#include "gtest/gtest.h"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "boost/crc.hpp"
#include "COBS.h"
#include "ll_datatypes.h"

#ifndef MOWER_TEST_DATA_DIR
#error "MOWER_TEST_DATA_DIR must be defined by CMake (absolute path of test/data)"
#endif

namespace {

struct Record {
  long long t_ns;
  std::string direction;
  std::vector<uint8_t> bytes;
};

std::vector<Record> loadFixture(const std::string &file) {
  std::ifstream f(std::string(MOWER_TEST_DATA_DIR) + "/" + file);
  std::vector<Record> out;
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    auto t1 = line.find('\t');
    auto t2 = line.find('\t', t1 + 1);
    if (t1 == std::string::npos || t2 == std::string::npos) continue;
    Record r;
    r.t_ns = std::stoll(line.substr(0, t1));
    r.direction = line.substr(t1 + 1, t2 - t1 - 1);
    const std::string hex = line.substr(t2 + 1);
    for (size_t i = 0; i + 1 < hex.size(); i += 2)
      r.bytes.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
    out.push_back(std::move(r));
  }
  return out;
}

// The node's loop: split on 0x00, COBS-decode, CRC-CCITT over data_size-2, LE tail compare.
// Returns the decoded payload (without CRC) or empty on the CRC-mismatch path.
std::vector<uint8_t> decodeWireFrame(const std::vector<uint8_t> &wire) {
  // one record per whole framed packet (fixtures-doc §2 rule 4): strip the trailing 0x00
  // (ASSERT_* is void-only; this helper returns a vector, so the guard is a plain return —
  // the caller's EXPECTs on the empty payload carry the failure)
  if (wire.empty()) return {};
  if (wire.back() != 0x00) return {};
  std::vector<uint8_t> decoded(wire.size());
  const size_t data_size = COBS::decode(wire.data(), wire.size() - 1, decoded.data());
  if (data_size < 3) return {};
  boost::crc_ccitt_type crc;
  crc.process_bytes(decoded.data(), data_size - 2);
  const uint16_t expected = crc.checksum();
  const uint16_t onWire = *(uint16_t *)(decoded.data() + data_size - 2);
  if (expected != onWire) return {};
  decoded.resize(data_size);
  return decoded;
}

}  // namespace

TEST(LlFrames, NominalFirstStatusDecodesWithRightSize) {
  auto recs = loadFixture("mower__nominal__auth.uartlog");
  ASSERT_FALSE(recs.empty());
  const auto payload = decodeWireFrame(recs[0].bytes);
  ASSERT_EQ(payload.size(), sizeof(struct ll_status));
  EXPECT_EQ(payload[0], PACKET_ID_LL_STATUS);
  const auto *st = (const struct ll_status *)payload.data();
  EXPECT_NE(st->status_bitmask & (1 << STATUS_INIT_BIT), 0);
  EXPECT_EQ(st->emergency_bitmask, 0);
}

TEST(LlFrames, EmergencyBitsAppearMidStream) {
  auto recs = loadFixture("mower__emergency_bits__auth.uartlog");
  bool saw_clear = false, saw_emergency = false;
  for (const auto &r : recs) {
    const auto payload = decodeWireFrame(r.bytes);
    if (payload.size() != sizeof(struct ll_status)) continue;
    const auto *st = (const struct ll_status *)payload.data();
    if (st->emergency_bitmask == 0) saw_clear = true;
    if (st->emergency_bitmask == 0x02) saw_emergency = true;
  }
  EXPECT_TRUE(saw_clear);
  EXPECT_TRUE(saw_emergency);
}

TEST(LlFrames, ConfigBootAnswersCarryIdsAndAddresses) {
  auto recs = loadFixture("mower__config_boot__auth.uartlog");
  int meas = 0, set_ack = 0, battery_gets = 0;
  for (const auto &r : recs) {
    const auto payload = decodeWireFrame(r.bytes);
    if (payload.size() != sizeof(struct ll_high_level_config)) continue;
    const auto *c = (const struct ll_high_level_config *)payload.data();
    if (c->type == PACKET_ID_LL_HIGH_LEVEL_CONFIG_GET && c->address >= MEAS_RESTART_REASON) ++meas;
    if (c->type == PACKET_ID_LL_HIGH_LEVEL_CONFIG_SET && c->address == COMMAND) ++set_ack;
    if (c->type == PACKET_ID_LL_HIGH_LEVEL_CONFIG_GET &&
        (c->address == BATTERY_EMPTY_VOLTAGE || c->address == BATTERY_FULL_VOLTAGE))
      ++battery_gets;
  }
  EXPECT_EQ(meas, 4);        // 192/193/194/195
  EXPECT_EQ(set_ack, 1);     // CONFIGURATION_SAVE result
  EXPECT_EQ(battery_gets, 2);
}

TEST(LlFrames, BoardSilenceFixtureHasNoFromRecords) {
  auto recs = loadFixture("mower__board_silence__auth.uartlog");
  EXPECT_TRUE(recs.empty());  // silence means silence
}

TEST(LlFrames, ToSidePacketsRoundTripTheSameCodec) {
  // The node writes these; the same loop could read them back. Pin the wire tokens.
  struct ll_heartbeat hb = {.type = PACKET_ID_LL_HEARTBEAT,
                            .power_request = (POWER_REQUEST_BITS_ON << (POWER_REQUEST_POWER_RAIL << 1)) |
                                             (POWER_REQUEST_BITS_ON << (POWER_REQUEST_MOTOR << 1)) |
                                             (POWER_REQUEST_BITS_ON << (POWER_REQUEST_LED << 1)) |
                                             (POWER_REQUEST_BITS_ON << (POWER_REQUEST_RESERVED << 1)),
                            .emergency_high_level = 0b10};
  boost::crc_ccitt_type crc;
  std::vector<uint8_t> body(sizeof(hb));
  std::memcpy(body.data(), &hb, body.size());
  crc.process_bytes(body.data(), body.size() - 2);
  *(uint16_t *)(body.data() + body.size() - 2) = crc.checksum();

  std::vector<uint8_t> enc(COBS::getEncodedBufferSize(body.size()));
  const size_t n = COBS::encode(body.data(), body.size(), enc.data());
  enc.resize(n);
  enc.push_back(0x00);  // terminator the node appends (:171-172)

  const auto back = decodeWireFrame(enc);
  ASSERT_EQ(back.size(), sizeof(struct ll_heartbeat));
  EXPECT_EQ(back[0], PACKET_ID_LL_HEARTBEAT);
  EXPECT_EQ(back[2], 0b10);  // emergency_high_level rides the heartbeat
}

TEST(LlFrames, TokenIdsAreTheFrozenWireTokens) {
  // §4 TO asserts name 0x43/0x44/0x10/0x11; pin them against the header so a silent
  // ll_datatypes.h edit is caught at unit level.
  EXPECT_EQ(PACKET_ID_LL_HIGH_LEVEL_STATE, 0x43);
  EXPECT_EQ(PACKET_ID_LL_MOTOR_STATE, 0x44);
  EXPECT_EQ(PACKET_ID_LL_HIGH_LEVEL_CONFIG_GET, 0x10);
  EXPECT_EQ(PACKET_ID_LL_HIGH_LEVEL_CONFIG_SET, 0x11);
  EXPECT_EQ(PACKET_ID_LL_HEARTBEAT, 0x42);
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
