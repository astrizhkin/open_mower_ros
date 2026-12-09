// L-C unit suite: the wire primitives of the LL link — COBS (src/COBS.h) and the CRC
// (boost::crc_ccitt_type as stamped by sendLLMessage :154-158). Header-only sources; the
// monolithic main is never linked here (h5-brief §4).
#include "gtest/gtest.h"

#include <cstring>
#include <string>
#include <vector>

#include "boost/crc.hpp"
#include "COBS.h"

namespace {
std::vector<uint8_t> scratch(size_t n) {
  return std::vector<uint8_t>(n, 0);
}
}  // namespace

TEST(CobsRoundTrip, NoZeros) {
  const std::string in = "abcdefghij";
  auto enc = scratch(64);
  size_t n = COBS::encode((const uint8_t *)in.data(), in.size(), enc.data());
  ASSERT_GT(n, 0u);
  // no zeros on the wire
  for (size_t i = 0; i < n; ++i) EXPECT_NE(enc[i], 0);
  auto dec = scratch(64);
  size_t m = COBS::decode(enc.data(), n, dec.data());
  ASSERT_EQ(m, in.size());
  EXPECT_EQ(std::memcmp(dec.data(), in.data(), m), 0);
}

TEST(CobsRoundTrip, AllZero) {
  std::vector<uint8_t> in(10, 0);
  uint8_t enc[64];
  size_t n = COBS::encode(in.data(), in.size(), enc);
  for (size_t i = 0; i < n; ++i) EXPECT_NE(enc[i], 0);  // COBS never emits a zero
  uint8_t dec[64];
  size_t m = COBS::decode(enc, n, dec);
  ASSERT_EQ(m, in.size());
  EXPECT_EQ(std::vector<uint8_t>(dec, dec + m), in);
}

TEST(CobsRoundTrip, EmbeddedZerosStructShaped) {
  // A struct-shaped payload: floats carry zeros; the decode must restore them
  float f = 1.5f;  // 0x3FC00000 -> two zero bytes
  std::vector<uint8_t> in;
  for (int i = 0; i < 4; ++i) in.push_back(((const uint8_t *)&f)[i]);
  in.push_back(0x00);
  in.push_back(0x42);
  uint8_t enc[64], dec[64];
  size_t n = COBS::encode(in.data(), in.size(), enc);
  for (size_t i = 0; i < n; ++i) EXPECT_NE(enc[i], 0);
  size_t m = COBS::decode(enc, n, dec);
  ASSERT_EQ(m, in.size());
  EXPECT_EQ(std::vector<uint8_t>(dec, dec + m), in);
}

TEST(CobsRoundTrip, LongRunSplitAtMaxCode) {
  // 300 nonzero bytes exceed one COBS code window; the reader's window logic must survive
  std::vector<uint8_t> in(300, 0xAB);
  auto enc = scratch(COBS::getEncodedBufferSize(in.size()));
  auto dec = scratch(in.size());
  size_t n = COBS::encode(in.data(), in.size(), enc.data());
  size_t m = COBS::decode(enc.data(), n, dec.data());
  ASSERT_EQ(m, in.size());
  EXPECT_EQ(std::vector<uint8_t>(dec.begin(), dec.begin() + m), in);
}

TEST(CrcCcittOracle, CheckValue) {
  // boost::crc_ccitt_type is CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, xorout 0,
  // no reflections. Its catalogue check value for "123456789" is 0x29B1 — measured, not
  // remembered: the first run of this test failed expecting 0x31C3 (that constant belongs
  // to the init-0x0000 variant, CRC-16/KERMIT), recorded at acceptance/H5/raw/29. The
  // author helper (team/tools/fixtures/mower_ll_author.py) implements init 0xFFFF — the
  // same value — and the fixture frames pass the node's own decoder at the G7 legs; this
  // test is the fixture bytes' anchor to the C++ oracle.
  boost::crc_ccitt_type crc;
  const std::string msg = "123456789";
  crc.process_bytes(msg.data(), msg.size());
  EXPECT_EQ(crc.checksum(), 0x29B1u);
}

TEST(CrcCcittOracle, EndiannessAtTheWire) {
  // sendLLMessage writes crcVal>>8 to msg[size-1] and crcVal&0xFF to msg[size-2]:
  // the two CRC bytes are little-endian at the tail (the reader compares with a raw
  // uint16_t load at :1331). Pin that spelling here.
  boost::crc_ccitt_type crc;
  const uint8_t payload[3] = {0x01, 0x02, 0x03};
  crc.process_bytes(payload, 3);
  const unsigned short v = crc.checksum();
  uint8_t stamped[5] = {0x01, 0x02, 0x03, 0, 0};
  stamped[4] = (v >> 8) & 0xFF;
  stamped[3] = v & 0xFF;
  const uint16_t loaded = *(uint16_t *)(stamped + 3);
  EXPECT_EQ(loaded, v);
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
