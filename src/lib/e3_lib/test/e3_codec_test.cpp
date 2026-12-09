// e3_codec_test — L-C suite for the header-only E3 codec (e3parser.h), authored at H6
// (task-79) per h6-brief §4 and the scenarios named in synthetic-fixtures §H6 (:180-184):
// KV round-trip incl. the 0x3FF packet split, the CRC-corrupt scenario at codec level, the
// truncation bound, and the oversized-KV throw.
//
// Fixtures are AUTHORED (D1 refused — no recorded E3 corpus exists yet); verdicts are
// "passes against protocol-as-specified", the caveat recorded in synthetic-fixtures-2026-12-08.md.
// The codec itself is FROZEN at this rung (wire-freeze, brief §7) — this suite pins today's
// behaviour, including the truncation shape, and does NOT fix it (brief §4 leg 3).
//
// Note: the bridge never sees frame CRC — framing is radio_node's (H4-tested). The CRC leg
// here is the codec-level scenario, as the brief scopes it.

#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "e3_lib/e3parser.h"

namespace {

e3::E3KVEntry kv(uint16_t key, e3::CmdType c, e3::DataUnit d, std::vector<uint8_t> p) {
    e3::E3KVEntry e;
    e.key = key;
    e.cmd_type = c;
    e.data_unit = d;
    e.payload = std::move(p);
    return e;
}

bool entries_equal(const e3::E3KVEntry& a, const e3::E3KVEntry& b) {
    return a.key == b.key && a.cmd_type == b.cmd_type && a.data_unit == b.data_unit &&
           a.payload == b.payload;
}

}  // namespace

// (1) KV round-trip byte-identity through split_into_payloads → parse_e3_payload, including
// a split exactly at the 0x3FF limit: two KVs of wire size 0x200 each cannot share one packet
// (0x200+0x200 = 0x400 > 0x3FF), so the split must land between them, and each parse must
// reproduce its entry field-for-field.
TEST(e3_codec_test, roundtrip_byte_identity_with_split_at_0x3FF) {
    std::vector<uint8_t> big1(0x200 - 4, 0xA5), big2(0x200 - 4, 0x5A);
    std::vector<e3::E3KVEntry> entries = {
        kv(0x0200, e3::SET, e3::BYTE, big1),
        kv(0x0201, e3::SET, e3::BYTE, big2),
        kv(0x00FF, e3::GET, e3::BOOL, {0x01}),
    };
    auto payloads = e3::split_into_payloads(entries);
    ASSERT_EQ(payloads.size(), 2u);           // the big pair cannot cohabit one packet
    for (const auto& p : payloads)
        EXPECT_LE(p.size(), 0x3FFu);          // every packet within the cap

    // Concatenated parse of every packet reproduces every entry, fields byte-identical.
    std::vector<e3::E3KVEntry> out;
    for (const auto& p : payloads) {
        auto got = e3::parse_e3_payload(p.data(), p.size());
        out.insert(out.end(), got.begin(), got.end());
    }
    ASSERT_EQ(out.size(), entries.size());
    for (size_t i = 0; i < entries.size(); i++)
        EXPECT_TRUE(entries_equal(entries[i], out[i])) << "entry " << i;

    // And the single-packet case is byte-stable: build_e3_payload == the one payload when it fits.
    auto single = e3::build_e3_payload({entries[2]});
    ASSERT_EQ(single.size(), e3::kv_wire_size(entries[2]));
}

// (2) crc24q / validate_e3_crc / parse_e3_frame: a frame builds, validates, parses; one
// flipped byte yields a failed CRC AND an empty parse (the CRC-corrupt scenario at codec level).
TEST(e3_codec_test, crc_frame_build_flip_empty_parse) {
    std::vector<e3::E3KVEntry> entries = {
        kv(0x0120, e3::SET, e3::INT16, {0x01, 0x02}),
        kv(0x0901, e3::GET, e3::BYTE, {0x2A}),
    };
    auto frame = e3::build_e3_frame(entries, 0xBEEF);
    ASSERT_GE(frame.size(), 8u);
    EXPECT_TRUE(e3::validate_e3_crc(frame.data(), frame.size()));

    auto parsed = e3::parse_e3_frame(frame.data(), frame.size());
    ASSERT_EQ(parsed.size(), entries.size());
    for (size_t i = 0; i < entries.size(); i++)
        EXPECT_TRUE(entries_equal(entries[i], parsed[i]));

    // v2 spelling carries the sender id through.
    auto v2 = e3::parse_e3_frame_v2(frame.data(), frame.size());
    EXPECT_EQ(v2.sender_id, 0xBEEF);
    EXPECT_EQ(v2.entries.size(), entries.size());

    auto corrupted = frame;
    corrupted[6] ^= 0x01;  // a KV byte, not the CRC tail
    EXPECT_FALSE(e3::validate_e3_crc(corrupted.data(), corrupted.size()));
    EXPECT_TRUE(e3::parse_e3_frame(corrupted.data(), corrupted.size()).empty());
}

// (3) Truncation bound: a KV whose declared payload overruns the buffer yields the entry with
// an EMPTY payload and a clean stop (e3parser.h:96-107 — `plen` advances `pos` past the end,
// so the loop exits; the entry was already pushed without assigning a payload). Pinning
// today's behaviour, NOT fixing it — brief §4 leg 3.
TEST(e3_codec_test, truncation_declared_overrun_empty_payload_clean_stop) {
    // header: key 0x0200, meta = cmd SET(0)<<6 | unit BYTE(0)<<3 | lenHi(0x0A) → declared
    // payload 0x0A = 10 bytes, but only 4 follow.
    std::vector<uint8_t> buf = {0x02, 0x00, 0x0A, 0x04, 0xDE, 0xAD, 0xBE, 0xEF};
    auto out = e3::parse_e3_payload(buf.data(), buf.size());
    ASSERT_EQ(out.size(), 1u);                // clean stop: no second phantom entry
    EXPECT_EQ(out[0].key, 0x0200);
    EXPECT_TRUE(out[0].payload.empty());      // the pinned truncation shape
}

// (4a) Oversized single KV → std::invalid_argument with the named message (:67/:73), which is
// the exact throw the bridge preserves in its handler and timer (hazard §0.9).
TEST(e3_codec_test, oversized_single_kv_throws_named) {
    std::vector<e3::E3KVEntry> entries = {kv(0x0200, e3::SET, e3::BYTE, std::vector<uint8_t>(0x400, 0x00))};
    bool threw = false;
    try {
        (void)e3::split_into_payloads(entries);
    } catch (const std::invalid_argument& e) {
        threw = true;
        EXPECT_STREQ(e.what(), "Single KV wire size exceeds 0x3FF");
    }
    EXPECT_TRUE(threw);
}

// (4b) The sibling bound: a >0x3FF payload through build_e3_frame throws its own named
// message (:132) — three guards, three texts; pinning each so a future "cleanup" cannot
// silently merge them.
TEST(e3_codec_test, build_e3_frame_rejects_oversized_payload_named) {
    std::vector<uint8_t> payload(0x400, 0x01);
    bool threw = false;
    try {
        (void)e3::build_e3_frame(payload, 0x0001);
    } catch (const std::invalid_argument& e) {
        threw = true;
        EXPECT_STREQ(e.what(), "E3 payload length >0x3FF");
    }
    EXPECT_TRUE(threw);
}

// (5) crc24q is deterministic and bit-sensitive: same bytes same value, one flipped input bit
// changes it (the property the radio-side framing depends on; no external vector is asserted —
// the codec defines the polynomial, it is not ours to rename).
TEST(e3_codec_test, crc24q_deterministic_and_bit_sensitive) {
    const std::string s = "e3 bridge codec leg";
    auto a = e3::crc24q(reinterpret_cast<const uint8_t*>(s.data()), s.size());
    auto b = e3::crc24q(reinterpret_cast<const uint8_t*>(s.data()), s.size());
    EXPECT_EQ(a, b);
    auto t = s;
    t[0] ^= 0x01;
    auto c = e3::crc24q(reinterpret_cast<const uint8_t*>(t.data()), t.size());
    EXPECT_NE(a, c);
    EXPECT_LE(a, 0xFFFFFFu);
}
