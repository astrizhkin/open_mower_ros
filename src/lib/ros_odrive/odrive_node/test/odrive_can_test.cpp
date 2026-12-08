// L-C gate for H3 (brief h3-brief-2026-12-08.md §4, row "odrive_can L-C"): in-process only.
// No CAN link, no device, no ROS graph, no fixture. Two claims:
//   1. the little-endian helpers in byte_swap.hpp pack and unpack what the ODrive 0.5.x wire
//      format says they must — every field of every frame both nodes exchange goes through them,
//      and the field order is what the deployed firmware (0.5.7, striga-container/striga.env:91)
//      puts on the bus;
//   2. the three messages and the one service survived rosidl generation with the field names and
//      types the consumers use — `odrive_ros_control` publishes two of the three, and
//      mower_comms' ODriveDrive.hpp (unported) names the two status topics, so a dropped field is
//      a wire-contract break that a build alone does not catch.
//
// The expected byte orders below are written out by hand (not computed from the helper) so a
// regression in the helper cannot be "verified" by the same code it tests.

#include "byte_swap.hpp"

#include "odrive_can/msg/control_message.hpp"
#include "odrive_can/msg/controller_status.hpp"
#include "odrive_can/msg/o_drive_status.hpp"
#include "odrive_can/srv/axis_state.hpp"

#include <gtest/gtest.h>

#include <std_msgs/msg/header.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <type_traits>

namespace {

// A buffer that is large enough for every frame field and whose contents the tests control.
std::array<uint8_t, 8> le_buffer(std::initializer_list<uint8_t> bytes) {
    std::array<uint8_t, 8> buf{};
    std::size_t i = 0;
    for (uint8_t b : bytes) {
        buf[i++] = b;
    }
    return buf;
}

}  // namespace

TEST(ByteSwap, ReadsLittleEndianUnsignedIntegers) {
    auto buf = le_buffer({0x78, 0x56, 0x34, 0x12});
    EXPECT_EQ(read_le<uint32_t>(buf.data()), 0x12345678u);

    auto buf16 = le_buffer({0x34, 0x12});
    EXPECT_EQ(read_le<uint16_t>(buf16.data()), 0x1234u);

    auto buf8 = le_buffer({0x08});
    EXPECT_EQ(read_le<uint8_t>(buf8.data()), 0x08u);
}

TEST(ByteSwap, WritesBytesInLittleEndianOrder) {
    // The other direction, asserted on the bytes rather than on a read-back: 0x1234 must occupy
    // the buffer as 34 12, which is what ODrive's `Set_Input_*` frames put on the wire.
    std::array<uint8_t, 8> buf{};
    write_le<uint16_t>(0x1234, buf.data());
    EXPECT_EQ(buf[0], 0x34);
    EXPECT_EQ(buf[1], 0x12);

    write_le<uint32_t>(0xAABBCCDDu, buf.data());
    EXPECT_EQ(buf[0], 0xDD);
    EXPECT_EQ(buf[1], 0xCC);
    EXPECT_EQ(buf[2], 0xBB);
    EXPECT_EQ(buf[3], 0xAA);
}

TEST(ByteSwap, FloatFieldsRoundTripThroughKnownEncodings) {
    // IEEE-754 little-endian encodings written out by hand: 12.5f = 0x41480000,
    // -3.0f = 0xC0400000. These are the shapes of `Set_Input_Vel` / `Get_Encoder_Estimates`.
    auto positive = le_buffer({0x00, 0x00, 0x48, 0x41});
    EXPECT_FLOAT_EQ(read_le<float>(positive.data()), 12.5f);

    auto negative = le_buffer({0x00, 0x00, 0x40, 0xC0});
    EXPECT_FLOAT_EQ(read_le<float>(negative.data()), -3.0f);

    std::array<uint8_t, 8> buf{};
    write_le<float>(12.5f, buf.data());
    EXPECT_EQ(read_le<float>(buf.data()), 12.5f);
}

TEST(ByteSwap, SignedFieldsKeepTheirSign) {
    // The position-command frame packs the two feed-forward terms as int8 (`input_* * 1000`),
    // so a negative value must not come back as a large positive one.
    auto buf = le_buffer({0x9C});  // -100 as int8
    EXPECT_EQ(read_le<int8_t>(buf.data()), -100);

    std::array<uint8_t, 8> out{};
    write_le<int8_t>(-100, out.data());
    EXPECT_EQ(out[0], 0x9C);
}

TEST(ByteSwap, WriteDoesNotTouchAdjacentBytes) {
    // Frame fields are packed side by side in one 8-byte payload; a width error in the helper
    // shows up as its neighbour changing.
    std::array<uint8_t, 8> buf{0xAA, 0xBB, 0x00, 0x00, 0xCC, 0xDD, 0xEE, 0xFF};
    write_le<uint16_t>(0x1234, buf.data() + 2);
    EXPECT_EQ(buf[0], 0xAA);
    EXPECT_EQ(buf[1], 0xBB);
    EXPECT_EQ(buf[2], 0x34);
    EXPECT_EQ(buf[3], 0x12);
    EXPECT_EQ(buf[4], 0xCC);
    EXPECT_EQ(buf[5], 0xDD);
}

TEST(ByteSwap, HeartbeatFlagByteReadsAsBool) {
    // `trajectory_done_flag` is read with read_le<bool> at the payload's 7th byte in both nodes.
    auto low = le_buffer({0x00});
    auto high = le_buffer({0x01});
    static_assert(sizeof(bool) == 1, "the heartbeat flag is one payload byte");
    EXPECT_FALSE(read_le<bool>(low.data()));
    EXPECT_TRUE(read_le<bool>(high.data()));
}

TEST(GeneratedMessages, ControlMessageCarriesItsFiveCommandFields) {
    odrive_can::msg::ControlMessage msg;
    EXPECT_EQ(msg.control_mode, 0u);
    EXPECT_EQ(msg.input_mode, 0u);
    EXPECT_FLOAT_EQ(msg.input_pos, 0.0f);
    EXPECT_FLOAT_EQ(msg.input_vel, 0.0f);
    EXPECT_FLOAT_EQ(msg.input_torque, 0.0f);

    msg.control_mode = 3;
    msg.input_mode = 0;
    msg.input_pos = 1.5f;
    msg.input_vel = -2.5f;
    msg.input_torque = 0.25f;
    EXPECT_EQ(msg.control_mode, 3u);
    EXPECT_EQ(msg.input_mode, 0u);
    EXPECT_FLOAT_EQ(msg.input_pos, 1.5f);
    EXPECT_FLOAT_EQ(msg.input_vel, -2.5f);
    EXPECT_FLOAT_EQ(msg.input_torque, 0.25f);
}

TEST(GeneratedMessages, StatusMessagesKeepTheirFieldsAndHeaders) {
    odrive_can::msg::ControllerStatus ctrl;
    ctrl.header.stamp.sec = 1;
    ctrl.header.stamp.nanosec = 2u;
    ctrl.header.frame_id = "front_left_wheel";
    ctrl.connected = true;
    ctrl.pos_estimate = 1.0f;
    ctrl.vel_estimate = 2.0f;
    ctrl.torque_target = 3.0f;
    ctrl.torque_estimate = 4.0f;
    ctrl.iq_setpoint = 5.0f;
    ctrl.iq_measured = 6.0f;
    ctrl.active_errors = 0x10u;
    ctrl.axis_state = 8;
    ctrl.procedure_result = 0;
    ctrl.trajectory_done_flag = true;
    EXPECT_EQ(ctrl.header.frame_id, "front_left_wheel");
    EXPECT_EQ(ctrl.axis_state, static_cast<uint8_t>(8));
    EXPECT_EQ(ctrl.active_errors, 0x10u);

    odrive_can::msg::ODriveStatus odrv;
    odrv.connected = true;
    odrv.bus_voltage = 48.0f;
    odrv.bus_current = 1.5f;
    odrv.fet_temperature = 40.0f;
    odrv.motor_temperature = 45.0f;
    odrv.active_errors = 0u;
    odrv.disarm_reason = 0u;
    EXPECT_FLOAT_EQ(odrv.bus_voltage, 48.0f);
    // The Header is the two-part std_msgs form; a one-part spelling is what rosidl_adapter
    // refuses (H1 erratum), so its presence here is also that rule holding on this package.
    static_assert(std::is_same<decltype(odrv.header), std_msgs::msg::Header>::value,
                  "status messages carry a std_msgs Header");
}

TEST(GeneratedServices, AxisStateRequestAndResponseFields) {
    odrive_can::srv::AxisState::Request request;
    request.axis_requested_state = 8u;
    EXPECT_EQ(request.axis_requested_state, 8u);

    odrive_can::srv::AxisState::Response response;
    response.active_errors = 0x02u;
    response.axis_state = 8;
    response.procedure_result = 1;
    EXPECT_EQ(response.active_errors, 0x02u);
    EXPECT_EQ(response.axis_state, static_cast<uint8_t>(8));
    EXPECT_EQ(response.procedure_result, static_cast<uint8_t>(1));
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
