// radio_test — h4-brief §4 (task-69). The radio node's own framing scanner (the real
// rtcmparser.cpp, registered as the product registers it: `parser.init({0xD3, 0xE3}, cb)`),
// fed from the authored fixtures through the frozen ReplayPort seam. No pty at unit level;
// the pty + byte-equal-on-the-wire leg is the named gate under acceptance/H4/.
//
// `ament_add_gtest` links the gtest main; this file deliberately defines none.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include <sys/wait.h>

#include <e3_lib/e3parser.h>
#include <hwcomm_proxy/replay_port.h>

#include "../src/radio/rtcmparser.h"

#ifndef RADIO_BINARY
#error "RADIO_BINARY must be defined by CMake (the built radio_node, for the refusal leg)"
#endif
#ifndef RADIO_TEST_DATA_DIR
#error "RADIO_TEST_DATA_DIR must be defined by CMake (absolute path of test/data)"
#endif

namespace {

using hwcomm_proxy::ReplayPort;

std::string fixture(const char *name) {
  return std::string(RADIO_TEST_DATA_DIR) + "/" + name;
}

std::vector<uint8_t> unhex(const std::string &s) {
  std::vector<uint8_t> out;
  for (size_t i = 0; i + 1 < s.size(); i += 2) {
    out.push_back(static_cast<uint8_t>(std::stoi(s.substr(i, 2), nullptr, 16)));
  }
  return out;
}

// The FROM records of a fixture, one entry per frame — so "byte-equal" compares the scanner's
// frame against the file, not against a transcription of it.
std::vector<std::vector<uint8_t>> fixture_records(const std::string &path) {
  std::vector<std::vector<uint8_t>> recs;
  std::FILE *f = std::fopen(path.c_str(), "r");
  EXPECT_NE(f, nullptr) << "cannot open fixture " << path;
  if (!f) return recs;
  char line[65536];
  while (std::fgets(line, sizeof(line), f)) {
    const std::string s(line);
    if (s.empty() || s[0] == '#') continue;
    const auto t1 = s.find('\t');
    const auto t2 = s.find('\t', t1 + 1);
    if (t1 == std::string::npos || t2 == std::string::npos) continue;
    if (s.substr(t1 + 1, t2 - t1 - 1) == "FROM") recs.push_back(unhex(s.substr(t2 + 1)));
  }
  std::fclose(f);
  return recs;
}

// What the scanner called back, copied out (the callback's frame pointer is only valid for
// the duration of the callback — rtcmparser.h says so).
struct Captured {
  struct One {
    uint8_t preamble = 0;
    std::vector<uint8_t> frame;
    uint16_t msg_type = 0;
  };
  std::vector<One> frames;
  void operator()(uint8_t preamble, const uint8_t *frame, size_t length, uint16_t msg_type) {
    frames.push_back({preamble, std::vector<uint8_t>(frame, frame + length), msg_type});
  }
};

// The parser as the product configures it — same preamble set, same single callback
// (radio_node.cpp:491 `parser.init({0xD3, 0xE3}, on_packet)`).
void feed_all(RTCMParser &parser, const std::vector<std::vector<uint8_t>> &records) {
  for (const auto &rec : records) parser.feed(rec.data(), rec.size());
}

// ── 1. two valid RTCM3 frames: counts, msg types, byte-exact frames ───────────
TEST(Radio, rtcm_in_fixture_yields_both_frames_byte_equal_to_the_file) {
  const std::string path = fixture("radio__rtcm_in__auth.uartlog");
  const auto records = fixture_records(path);
  ASSERT_EQ(records.size(), 2u);

  RTCMParser parser;
  Captured cap;
  parser.init({0xD3, 0xE3}, [&cap](uint8_t p, const uint8_t *f, size_t n, uint16_t t) { cap(p, f, n, t); });
  feed_all(parser, records);

  EXPECT_EQ(parser.valid_count(), 2u);
  EXPECT_EQ(parser.invalid_count(), 0u);
  EXPECT_TRUE(parser.is_idle()) << "the parser must end between frames, not inside one";
  ASSERT_EQ(cap.frames.size(), 2u);

  EXPECT_EQ(cap.frames[0].frame, records[0]) << "frame 1 is not byte-identical to the fixture record";
  EXPECT_EQ(cap.frames[1].frame, records[1]) << "frame 2 is not byte-identical to the fixture record";
  EXPECT_EQ(cap.frames[0].preamble, 0xD3);
  EXPECT_EQ(cap.frames[0].msg_type, 1005) << "the authored 1005 (station ARP) did not decode as 1005";
  EXPECT_EQ(cap.frames[1].msg_type, 1077) << "the authored 1077 filler did not decode as 1077";
  EXPECT_EQ(cap.frames[0].frame.size(), records[0].size());

  // The station id the node's own 1005 reader would see (12 bits after the 12-bit type):
  // proves the payload is laid out as driver_gps_node.cpp's parse_rtcm1005 expects.
  const auto &p = cap.frames[0].frame;
  // payload starts at frame[3]; type = payload[0]<<4 | payload[1]>>4 (rtcmparser.cpp:172-175),
  // station id = the next 12 bits = payload[1] low nibble + payload[2].
  const uint16_t station = static_cast<uint16_t>(((p[4] & 0x0F) << 8) | p[5]);
  EXPECT_EQ(station, 1234u);
}

// ── 2. one flipped payload bit: the frame is dropped, the count says so ───────
TEST(Radio, crc_corrupt_frame_is_dropped_and_only_the_good_frame_reaches_the_callback) {
  const std::string path = fixture("radio__crc_corrupt__auth.uartlog");
  const auto records = fixture_records(path);
  ASSERT_EQ(records.size(), 2u);

  RTCMParser parser;
  Captured cap;
  parser.init({0xD3, 0xE3}, [&cap](uint8_t p, const uint8_t *f, size_t n, uint16_t t) { cap(p, f, n, t); });
  feed_all(parser, records);

  EXPECT_EQ(parser.valid_count(), 1u);
  EXPECT_EQ(parser.invalid_count(), 1u) << "a corrupt CRC must be counted, not silently skipped";
  ASSERT_EQ(cap.frames.size(), 1u) << "a frame with a bad CRC reached the callback";
  EXPECT_EQ(cap.frames[0].frame, records[0]);
  EXPECT_NE(cap.frames[0].frame, records[1]) << "the corrupt record was accepted as if it were the good one";
  // Independent confirmation of which one is corrupt, using the E3 library's own CRC (the
  // same polynomial, computed independently of the scanner's table):
  EXPECT_FALSE(e3::validate_e3_crc(records[1].data(), records[1].size()));
  EXPECT_TRUE(e3::validate_e3_crc(records[0].data(), records[0].size()));
}

// ── 3. silence: reads are empty and bounded, the scanner never enters a frame ─
TEST(Radio, silence_gives_empty_bounded_reads_and_leaves_the_parser_idle) {
  // The radio node holds the seam directly (`g_port = std::make_unique<ProxySerial>(…)`),
  // so this leg drives the seam itself — no GPS device class is in that node's path.
  auto replay = std::make_unique<ReplayPort>(fixture("radio__silence__auth.uartlog"));
  ReplayPort *raw = replay.get();
  raw->setPort("/dev/ttyAMA0");
  raw->setBaudrate(115200);
  raw->setTimeout(serial::Timeout::simpleTimeout(100));  // the same timeout the product sets
  ASSERT_NO_THROW(raw->open());
  ASSERT_TRUE(raw->isOpen());
  ASSERT_EQ(raw->fromRecords(), 0u) << "the silence scenario must contain no FROM bytes";

  RTCMParser parser;
  Captured cap;
  parser.init({0xD3, 0xE3}, [&cap](uint8_t p, const uint8_t *f, size_t n, uint16_t t) { cap(p, f, n, t); });

  std::vector<uint8_t> buf;
  for (int i = 0; i < 5; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    const std::vector<uint8_t> chunk = raw->read(100);  // the seam returns the chunk
    const size_t n = chunk.size();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - t0).count();
    EXPECT_EQ(n, 0u);
    EXPECT_GE(ms, 90) << "a quiet port must block for the timeout, not spin the loop";
    EXPECT_TRUE(raw->isOpen());
    if (n) parser.feed(chunk.data(), n);
  }
  EXPECT_TRUE(parser.is_idle());
  EXPECT_EQ(parser.valid_count(), 0u);
  EXPECT_EQ(parser.invalid_count(), 0u);
  EXPECT_TRUE(cap.frames.empty());
}

// ── 4. E3 frame round-trips the node's own scanner and its own CRC helper ─────
TEST(Radio, e3_frame_from_the_fixture_parses_with_sender_and_payload_where_the_node_reads_them) {
  const std::string path = fixture("radio__tx_e3_roundtrip__auth.uartlog");
  const auto records = fixture_records(path);
  ASSERT_EQ(records.size(), 1u);

  RTCMParser parser;
  Captured cap;
  parser.init({0xD3, 0xE3}, [&cap](uint8_t p, const uint8_t *f, size_t n, uint16_t t) { cap(p, f, n, t); });
  feed_all(parser, records);

  EXPECT_EQ(parser.valid_count(), 1u);
  EXPECT_EQ(parser.invalid_count(), 0u);
  ASSERT_EQ(cap.frames.size(), 1u);
  const auto &frame = cap.frames[0].frame;
  EXPECT_EQ(frame, records[0]) << "the E3 frame is not byte-identical to the fixture record";
  EXPECT_EQ(cap.frames[0].preamble, 0xE3);
  ASSERT_GE(frame.size(), 8u);
  // E3 layout as the scanner's own states define it: preamble, 10-bit length (PAYLOAD only,
  // sender excluded), 2 sender bytes big-endian, payload, CRC-24Q. The sender bytes sit at
  // [3..4]; the payload starts at [5].
  EXPECT_EQ(frame[0], 0xE3);
  EXPECT_EQ((frame[3] << 8) | frame[4], 0x0001) << "sender id is not where the node reads it";
  EXPECT_EQ(frame[5], 0x09) << "first KV key high byte";
  EXPECT_EQ(frame[6], 0x00) << "first KV key low byte (0x0900 = RTR SET)";
  // total = preamble(1) + length(2) + sender(2) + payload(N) + CRC(3)  ->  N = size - 8
  EXPECT_EQ(static_cast<size_t>((frame[1] & 0x03) * 256 + frame[2]), frame.size() - 8u)
      << "the length field counts payload only — sender and CRC are outside it";
  // rtcmparser.cpp:207 hands the CALLER the E3 sender id in the msg_type slot for 0xE3
  // frames (that is what radio_node's on_packet receives), so this is the sender, not a type.
  EXPECT_EQ(cap.frames[0].msg_type, 0x0001);

  // The CRC the node links, not the one this test wrote: `e3::crc24q` from the e3_lib header
  // radio_node.cpp includes. It must reproduce the trailer, and the scanner must have agreed.
  const uint32_t computed = e3::crc24q(frame.data(), frame.size() - 3);
  const uint32_t trailer = (frame[frame.size() - 3] << 16) | (frame[frame.size() - 2] << 8)
                           | frame[frame.size() - 1];
  EXPECT_EQ(computed, trailer);
  EXPECT_TRUE(e3::validate_e3_crc(frame.data(), frame.size()));
}

// ── 5. the product binary refuses a missing port/baud by name with rc 1 ───────
// C11, radio_node.cpp:497-502 at this tip (preserved from :449-452 pre-port). Defaults make
// this reachable: `serial_port` is declared with an empty default, so "nobody configured the
// radio" is the ordinary case and the refusal — not a throw — is what the supervisor sees.
TEST(Radio, product_binary_refuses_an_unset_port_with_the_named_line_and_rc1) {
  const std::string cmd = std::string("timeout 25 ") + RADIO_BINARY + " 2>&1";
  int code = -1;
  std::string out;
  std::FILE *pipe = ::popen(cmd.c_str(), "r");
  ASSERT_NE(pipe, nullptr);
  char line[4096];
  while (std::fgets(line, sizeof(line), pipe)) out += line;
  const int status = ::pclose(pipe);
  code = WIFEXITED(status) ? WEXITSTATUS(status) : (128 + WTERMSIG(status));

  EXPECT_EQ(code, 1) << "output was:\n" << out;
  EXPECT_NE(out.find("[radio] serial_port and baudrate must be set"), std::string::npos)
      << "output was:\n" << out;
  EXPECT_EQ(out.find("ParameterNotDeclared"), std::string::npos)
      << "a parameter throw escaped main — the C11 shape; output was:\n" << out;
}

// ── 6. frames split across the driver's read sizes still frame ───────────────
// The rx loop reads what the parser says it needs (5-byte header first), so a 59-byte frame
// arrives over several reads. Feeding in 5-byte chunks is that cadence.
TEST(Radio, rtcm_frames_split_across_small_reads_still_frame) {
  const auto records = fixture_records(fixture("radio__rtcm_in__auth.uartlog"));
  ASSERT_EQ(records.size(), 2u);

  RTCMParser parser;
  Captured cap;
  parser.init({0xD3, 0xE3}, [&cap](uint8_t p, const uint8_t *f, size_t n, uint16_t t) { cap(p, f, n, t); });

  std::vector<uint8_t> stream;
  for (const auto &rec : records) stream.insert(stream.end(), rec.begin(), rec.end());
  for (size_t off = 0; off < stream.size(); off += 5) {
    const size_t n = std::min<size_t>(5, stream.size() - off);
    parser.feed(stream.data() + off, n);
  }

  EXPECT_EQ(parser.valid_count(), 2u);
  EXPECT_EQ(parser.invalid_count(), 0u);
  ASSERT_EQ(cap.frames.size(), 2u);
  EXPECT_EQ(cap.frames[0].frame, records[0]);
  EXPECT_EQ(cap.frames[1].frame, records[1]);
}

}  // namespace
