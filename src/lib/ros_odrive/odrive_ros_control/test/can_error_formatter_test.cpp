// L-C gate for the CAN error-frame decoder of the transport (H3, brief
// h3-brief-2026-12-08.md §3.2: an error frame has to be logged in a form a human can act on).
//
// This is a second test target on purpose: `can_error_formatter.hpp` *defines*
// `can_utils::format_can_error_frame` in the header without `inline`, so the translation unit
// that includes it owns the symbol. The hardware-interface TU already includes it, and a test
// that linked the plugin library and included the header here would fail to link with a
// duplicate definition. Recorded as a finding for H3; splitting the definition into a .cpp is
// the fix and it is outside the two-file transport this package compiles by path.
//
// The strings below are pinned exactly, because this output is what the operator sees in the log
// when a bus drops out — and because the formatter has two quirks worth locking in: an error
// frame with no sub-error bits prints a leading space, and an unset TRX byte prints `UNSPEC`.

#include "can_error_formatter.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <string>

namespace {

can_frame error_frame(uint32_t error_bits) {
    can_frame frame = {};
    frame.can_id = CAN_ERR_FLAG | error_bits;
    frame.can_dlc = 8;
    return frame;
}

}  // namespace

TEST(CanErrorFormatter, BusOffIsNamedAndTheErrorCountersFollow) {
    can_frame frame = error_frame(CAN_ERR_BUSOFF);
    frame.data[6] = 200;  // tx error counter
    frame.data[7] = 32;   // rx error counter
    EXPECT_EQ(can_utils::format_can_error_frame(frame), "BUSOFF tx_err=200 rx_err=32");
}

TEST(CanErrorFormatter, ControllerDebugByteNamesThePassiveState) {
    can_frame frame = error_frame(CAN_ERR_CRTL);
    frame.data[1] = CAN_ERR_CRTL_RX_PASSIVE;
    EXPECT_EQ(can_utils::format_can_error_frame(frame), "CTRL[RX_PASSIVE] tx_err=0 rx_err=0");
}

TEST(CanErrorFormatter, ProtocolErrorIncludesTheLocationByte) {
    can_frame frame = error_frame(CAN_ERR_PROT);
    frame.data[2] = CAN_ERR_PROT_BIT | CAN_ERR_PROT_TX;
    frame.data[3] = 0x0A;
    EXPECT_EQ(can_utils::format_can_error_frame(frame), "PROT[BIT TX] loc=0xa tx_err=0 rx_err=0");
}

TEST(CanErrorFormatter, TransceiverFaultDecodesTheWiringDiagnosis) {
    can_frame frame = error_frame(CAN_ERR_TRX);
    frame.data[4] = CAN_ERR_TRX_CANH_NO_WIRE | CAN_ERR_TRX_CANL_SHORT_TO_GND;
    EXPECT_EQ(can_utils::format_can_error_frame(frame),
        "TRX[CANH_NO_WIRE CANL_SHORT_TO_GND] tx_err=0 rx_err=0");
}

TEST(CanErrorFormatter, TheLocationFieldLeavesTheStreamInHex) {
    // Pinned as inherited behaviour. The location byte is emitted with `std::hex`
    // (can_error_formatter.hpp, the PROT branch) and the stream is never put back to decimal, so
    // the two error counters that follow are printed in hex once a PROT frame carried a location.
    // The same frame decoded by the tier-3 rig prints `tx_err=62 rx_err=c` for bytes 0x62/0x0c,
    // which is why the counters look different between log lines in one run. Not asserted as
    // correct — recorded so the fix (an explicit std::dec) is visible when it lands.
    can_frame frame = error_frame(CAN_ERR_PROT);
    frame.data[2] = CAN_ERR_PROT_BIT;
    frame.data[3] = 0x0A;
    frame.data[6] = 0x62;
    frame.data[7] = 0x0C;
    EXPECT_EQ(can_utils::format_can_error_frame(frame), "PROT[BIT] loc=0xa tx_err=62 rx_err=c");
}

TEST(CanErrorFormatter, CombinationFramesConcatenateInFixedOrder) {
    can_frame frame = error_frame(CAN_ERR_ACK | CAN_ERR_BUSERROR | CAN_ERR_RESTARTED);
    EXPECT_EQ(can_utils::format_can_error_frame(frame), "ACK BUSERROR RESTARTED tx_err=0 rx_err=0");
}

TEST(CanErrorFormatter, ErrorFlagWithNoSubBitsStillReportsTheCounters) {
    const can_frame frame = error_frame(CAN_ERR_FLAG);
    // The quirk, pinned: no tag was emitted, so the counter text keeps its leading space.
    EXPECT_EQ(can_utils::format_can_error_frame(frame), " tx_err=0 rx_err=0");
}

TEST(CanErrorFormatter, OnlyTheErrorBitsOfTheIdAreRead) {
    // A frame that also carries the 11-bit-id bits below CAN_ERR_MASK must still be read as an
    // error frame — the driver's own filter is `CAN_RAW_ERR_FILTER`, but the formatter is what
    // turns the result into a log line, and it masks the id the same way.
    can_frame frame = error_frame(CAN_ERR_BUSOFF);
    frame.can_id |= 0x40000000u;  // above CAN_ERR_MASK (0x3FFFFFFF): an extended-id bit
    EXPECT_EQ(can_utils::format_can_error_frame(frame), "BUSOFF tx_err=0 rx_err=0");
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
