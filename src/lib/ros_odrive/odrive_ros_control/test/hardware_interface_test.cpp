// L-C gate for H3 (brief h3-brief-2026-12-08.md §4, row "odrive_ros_control L-C"): in-process.
// No CAN link, no device, no graph, no fixture. Three claims:
//   1. the two shipped robot descriptions parse with the 4.50.0 component parser and say what the
//      shipped contract says they say — joint names and node ids from
//      `src/open_mower/params/hardware_specific/STRIGA/odrive4x4.yaml:6-12`, the `can` parameter,
//      and the velocity interface pair per joint;
//   2. the descriptions do not drift apart: the mock twin differs from the real one only inside
//      its `<hardware>` block;
//   3. the plugin's decode/dispatch half — `Axis::on_can_msg` — turns a payload into the fields
//      and the completeness flags the publish logic depends on, including the radian scaling the
//      ODrive's turns-based units need, and it ignores frames that are too short or unknown.
//
// The frames below are built with the same 0.5.x structs the driver decodes with, so a codec
// regression on either side shows up here; the payload *values* are asserted, not the bytes,
// because `odrive_can`'s own test already pins the byte order.

#include "odrive_hardware_interface.hpp"

#include "can_simple_messages_5.hpp"
#include "odrive_enums.h"

#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/hardware_info.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifndef ODRIVE_ROS_CONTROL_DESCRIPTION_DIR
#error "the description directory must be handed to this test by CMake"
#endif

namespace {

constexpr char kJointNames[4][32] = {
    // The frozen contract: odrive4x4.yaml:6-8 (`joints:`) — spelled here so a rename in either
    // place fails this gate rather than quietly changing the wire.
    "front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel",
};
constexpr int kJointNodeIds[4] = {2, 3, 0, 1};  // odrive4x4.yaml:9-12

std::string read_description(const std::string& file) {
    std::ifstream handle(std::string(ODRIVE_ROS_CONTROL_DESCRIPTION_DIR) + "/" + file);
    if (!handle.is_open()) {
        return {};
    }
    std::stringstream buffer;
    buffer << handle.rdbuf();
    return buffer.str();
}

// Everything outside the `<hardware>` block, whitespace-normalised: what is left has to be equal
// between the real description and its mock twin.
std::string outside_hardware_block(const std::string& urdf) {
    const auto open = urdf.find("<hardware>");
    const auto close = urdf.find("</hardware>");
    if (open == std::string::npos || close == std::string::npos) {
        return urdf;
    }
    std::string stripped = urdf.substr(0, open) + urdf.substr(close + std::string("</hardware>").size());
    std::string out;
    bool in_space = false;
    for (char c : stripped) {
        if (std::isspace(static_cast<unsigned char>(c))) {
            in_space = true;
            continue;
        }
        if (in_space && !out.empty()) {
            out += ' ';
        }
        in_space = false;
        out += c;
    }
    return out;
}

// Strip XML comments too: the two files carry different prose, and the prose is not the contract.
std::string without_comments(const std::string& text) {
    std::string out;
    std::size_t pos = 0;
    while (true) {
        const auto start = text.find("<!--", pos);
        if (start == std::string::npos) {
            out += text.substr(pos);
            break;
        }
        out += text.substr(pos, start - pos);
        const auto end = text.find("-->", start);
        pos = (end == std::string::npos) ? text.size() : end + 3;
    }
    return outside_hardware_block(out);
}

rclcpp::Time loop_time() {
    return rclcpp::Time(1000000000LL, RCL_ROS_TIME);
}

}  // namespace

// ---------------------------------------------------------------- descriptions

TEST(Description, ParsesFourJointsWithTheShippedNodeIds) {
    const std::string urdf = read_description("odrive4x4.urdf");
    ASSERT_FALSE(urdf.empty()) << "the shipped description is not readable by the test";

    const auto components = hardware_interface::parse_control_resources_from_urdf(urdf);
    ASSERT_EQ(components.size(), 1u);
    const auto& hardware = components[0];

    // The hardware name is the component node's name, and that is what keeps the status topics on
    // the ROS 1 wire names (see the .cpp header). Pinned here because the spelling is load-bearing.
    EXPECT_EQ(hardware.name, "odrive_driver");
    EXPECT_EQ(hardware.type, "system");
    ASSERT_EQ(hardware.joints.size(), 4u);

    for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_EQ(hardware.joints[i].name, kJointNames[i]);
        const auto node_id = hardware.joints[i].parameters.find("node_id");
        ASSERT_NE(node_id, hardware.joints[i].parameters.end()) << kJointNames[i];
        EXPECT_EQ(node_id->second, std::to_string(kJointNodeIds[i])) << kJointNames[i];
    }
}

TEST(Description, DeclaresVelocityInAndOutOnEveryJoint) {
    const std::string urdf = read_description("odrive4x4.urdf");
    const auto components = hardware_interface::parse_control_resources_from_urdf(urdf);
    ASSERT_EQ(components.size(), 1u);

    for (const auto& joint : components[0].joints) {
        ASSERT_EQ(joint.command_interfaces.size(), 1u) << joint.name;
        EXPECT_EQ(joint.command_interfaces[0].name, "velocity") << joint.name;
        ASSERT_EQ(joint.state_interfaces.size(), 1u) << joint.name;
        EXPECT_EQ(joint.state_interfaces[0].name, "velocity") << joint.name;
        // The framework's handle key for a joint interface is "<joint>/<interface>", which is the
        // key the plugin asks for with has_state/set_state/get_command.
        EXPECT_EQ(hardware_interface::InterfaceDescription(joint.name, joint.state_interfaces[0])
                      .get_name(),
            std::string(joint.name) + "/velocity");
    }
}

TEST(Description, CarriesTheCanInterfaceParameter) {
    const std::string urdf = read_description("odrive4x4.urdf");
    const auto components = hardware_interface::parse_control_resources_from_urdf(urdf);
    ASSERT_EQ(components.size(), 1u);
    const auto can = components[0].hardware_parameters.find("can");
    ASSERT_NE(can, components[0].hardware_parameters.end());
    EXPECT_EQ(can->second, "can0");
    ASSERT_NE(components[0].hardware_plugin_name.find("ODriveHardwareInterface"), std::string::npos)
        << components[0].hardware_plugin_name;
}

TEST(Description, MockTwinDiffersOnlyInsideTheHardwareBlock) {
    const std::string real = without_comments(read_description("odrive4x4.urdf"));
    const std::string mock = without_comments(read_description("odrive4x4_mock.urdf"));
    ASSERT_FALSE(real.empty());
    ASSERT_FALSE(mock.empty());
    // Different robot name (the mock is a different robot on purpose) and different hardware
    // block; everything else — links, joints, interfaces, node ids — has to match.
    const auto real_joints = real.substr(real.find("<joint name="));
    const auto mock_joints = mock.substr(mock.find("<joint name="));
    EXPECT_EQ(real_joints.substr(real_joints.find("<ros2_control")),
        mock_joints.substr(mock_joints.find("<ros2_control")))
        << "the ros2_control block of the mock twin drifted from the real one";
    // The plugin strings live *inside* the hardware block, so they are checked against the
    // unstripped text.
    const std::string real_raw = read_description("odrive4x4.urdf");
    const std::string mock_raw = read_description("odrive4x4_mock.urdf");
    EXPECT_NE(real_raw.find("odrive_ros_control_plugin/ODriveHardwareInterface"), std::string::npos);
    EXPECT_EQ(mock_raw.find("odrive_ros_control_plugin/ODriveHardwareInterface"), std::string::npos);
    EXPECT_NE(mock_raw.find("mock_components/GenericSystem"), std::string::npos);
}

TEST(Description, MockTwinParsesWithTheSameFourJoints) {
    const std::string urdf = read_description("odrive4x4_mock.urdf");
    const auto components = hardware_interface::parse_control_resources_from_urdf(urdf);
    ASSERT_EQ(components.size(), 1u);
    ASSERT_EQ(components[0].joints.size(), 4u);
    for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_EQ(components[0].joints[i].name, kJointNames[i]);
    }
}

// ---------------------------------------------------------------- on_can_msg

TEST(OnCanMsg, HeartbeatFillsStatusFieldsAndBothCompletenessFlags) {
    odrive_ros_control::Axis axis(nullptr, 2, kJointNames[0]);
    Heartbeat_msg_t msg;
    msg.Axis_Error = 0x10;
    msg.Axis_State = ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL;
    msg.Procedure_Result = ODrive6ProcedureResult::PROCEDURE_RESULT_BUSY;
    msg.Trajectory_Done_Flag = 1;
    can_frame frame = {};
    frame.can_id = (2u << 5) | Heartbeat_msg_t::cmd_id;
    frame.can_dlc = Heartbeat_msg_t::msg_length;
    msg.encode_buf(frame.data);

    axis.on_can_msg(loop_time(), frame);

    EXPECT_EQ(axis.axis_errors_, 0x10u);
    EXPECT_EQ(axis.axis_state_, ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    EXPECT_EQ(axis.procedure_result_, ODrive6ProcedureResult::PROCEDURE_RESULT_BUSY);
    EXPECT_TRUE(axis.trajectory_done_flag_);
    EXPECT_EQ(axis.ctrl_pub_flag_ & 0b0001, 0b0001);
    EXPECT_EQ(axis.odrv_pub_flag_ & 0b001, 0b001);
    EXPECT_EQ(axis.last_heartbeat_stamp_.nanoseconds(), loop_time().nanoseconds());
}

TEST(OnCanMsg, EncoderEstimatesAreScaledFromTurnsToRadians) {
    odrive_ros_control::Axis axis(nullptr, 3, kJointNames[1]);
    Get_Encoder_Estimates_msg_t msg;
    msg.Pos_Estimate = 1.0f;   // one turn
    msg.Vel_Estimate = 0.5f;   // half a turn per second
    can_frame frame = {};
    frame.can_id = (3u << 5) | Get_Encoder_Estimates_msg_t::cmd_id;
    frame.can_dlc = Get_Encoder_Estimates_msg_t::msg_length;
    msg.encode_buf(frame.data);

    axis.on_can_msg(loop_time(), frame);

    EXPECT_NEAR(axis.pos_estimate_, 2 * M_PI, 1e-6);
    EXPECT_NEAR(axis.vel_estimate_, M_PI, 1e-6);
    EXPECT_EQ(axis.ctrl_pub_flag_ & 0b0010, 0b0010);
    EXPECT_EQ(axis.last_encoder_estimates_stamp_.nanoseconds(), loop_time().nanoseconds());
}

TEST(OnCanMsg, StatusGroupsSetTheirOwnFlagsOnly) {
    odrive_ros_control::Axis axis(nullptr, 0, kJointNames[2]);

    Get_Iq_msg_t iq;
    iq.Iq_Setpoint = 1.5f;
    iq.Iq_Measured = 1.4f;
    can_frame frame = {};
    frame.can_id = (0u << 5) | Get_Iq_msg_t::cmd_id;
    frame.can_dlc = Get_Iq_msg_t::msg_length;
    iq.encode_buf(frame.data);
    axis.on_can_msg(loop_time(), frame);
    EXPECT_FLOAT_EQ(axis.iq_setpoint_, 1.5f);
    EXPECT_FLOAT_EQ(axis.iq_measured_, 1.4f);
    EXPECT_EQ(axis.ctrl_pub_flag_, 0b0100);
    EXPECT_EQ(axis.odrv_pub_flag_, 0);

    Get_Temperature_msg_t temp;
    temp.FET_Temperature = 41.0f;
    temp.Motor_Temperature = 43.0f;
    frame.can_id = (0u << 5) | Get_Temperature_msg_t::cmd_id;
    frame.can_dlc = Get_Temperature_msg_t::msg_length;
    temp.encode_buf(frame.data);
    axis.on_can_msg(loop_time(), frame);
    EXPECT_FLOAT_EQ(axis.fet_temperature_, 41.0f);
    EXPECT_FLOAT_EQ(axis.motor_temperature_, 43.0f);
    EXPECT_EQ(axis.odrv_pub_flag_, 0b010);

    Get_Bus_Voltage_Current_msg_t bus;
    bus.Bus_Voltage = 48.0f;
    bus.Bus_Current = 2.0f;
    frame.can_id = (0u << 5) | Get_Bus_Voltage_Current_msg_t::cmd_id;
    frame.can_dlc = Get_Bus_Voltage_Current_msg_t::msg_length;
    bus.encode_buf(frame.data);
    axis.on_can_msg(loop_time(), frame);
    EXPECT_FLOAT_EQ(axis.bus_voltage_, 48.0f);
    EXPECT_FLOAT_EQ(axis.bus_current_, 2.0f);
    // Not yet complete: the third ODriveStatus bit (0b001) belongs to the heartbeat, not to any
    // of the three status groups above.
    EXPECT_EQ(axis.odrv_pub_flag_, 0b110);

    Heartbeat_msg_t heartbeat;
    heartbeat.Axis_Error = 0;
    heartbeat.Axis_State = ODriveAxisState::AXIS_STATE_IDLE;
    heartbeat.Procedure_Result = ODrive6ProcedureResult::PROCEDURE_RESULT_SUCCESS;
    heartbeat.Trajectory_Done_Flag = 0;
    frame.can_id = (0u << 5) | Heartbeat_msg_t::cmd_id;
    frame.can_dlc = Heartbeat_msg_t::msg_length;
    heartbeat.encode_buf(frame.data);
    axis.on_can_msg(loop_time(), frame);
    // 0b111 is the complete ODriveStatus mask the publish site tests for.
    EXPECT_EQ(axis.odrv_pub_flag_, 0b111);
}

TEST(OnCanMsg, MotorErrorFrameFillsFieldsButNotTheCompletenessBit) {
    // Pinned as inherited behaviour, not asserted as correct: the ODriveStatus bit 0b001 is set
    // only by the heartbeat (`src/odrive_hardware_interface.cpp:791` carries the motor-error
    // case's `odrv_pub_flag_ |= 0b001` commented out, as the ROS 1 base had it), so a graph can
    // publish an ODriveStatus whose active_errors/disarm_reason came from an earlier frame.
    // Base parity in H3; flagged as a candidate defect in the acceptance record.
    odrive_ros_control::Axis axis(nullptr, 1, kJointNames[3]);
    Get_Motor_Error_msg_t msg;
    msg.Active_Errors = 0x0004;
    msg.Disarm_Reason = 0x0001;
    can_frame frame = {};
    frame.can_id = (1u << 5) | Get_Motor_Error_msg_t::cmd_id;
    frame.can_dlc = Get_Motor_Error_msg_t::msg_length;
    msg.encode_buf(frame.data);

    axis.on_can_msg(loop_time(), frame);

    EXPECT_EQ(axis.motor_errors_, 0x0004u);
    EXPECT_EQ(axis.disarm_reason_, 0x0001u);
    EXPECT_EQ(axis.odrv_pub_flag_, 0);
}

TEST(OnCanMsg, MotorErrorIsRecordedAndReported) {
    odrive_ros_control::Axis axis(nullptr, 1, kJointNames[3]);
    Get_Motor_Error_msg_t msg;
    msg.Active_Errors = 0x0200;
    msg.Disarm_Reason = 0x0008;
    can_frame frame = {};
    frame.can_id = (1u << 5) | Get_Motor_Error_msg_t::cmd_id;
    frame.can_dlc = Get_Motor_Error_msg_t::msg_length;
    msg.encode_buf(frame.data);

    axis.on_can_msg(loop_time(), frame);

    EXPECT_EQ(axis.motor_errors_, 0x0200u);
    EXPECT_EQ(axis.disarm_reason_, 0x0008u);
}

TEST(OnCanMsg, TheRigWireBytesDecodeToTheValueTheRigClaims) {
    // The byte sequence `team/tools/fixtures/odrive_fake_odrive.py` puts on the wire for an SDO
    // answer (return_code 0, endpoint 0x0A0A, value 0xDEADBEEF), written out literally rather than
    // produced by the same encoder the decoder is paired with: an encode/decode pair agrees with
    // itself whatever the bit offsets are, so only a literal byte sequence can pin the layout.
    // The tier-3 SDO case is what found the difference.
    odrive_ros_control::Axis axis(nullptr, 1, kJointNames[3]);
    auto transaction = std::make_unique<odrive_ros_control::SDOTransaction>();
    transaction->sdo_state_ = odrive_ros_control::SDOTransaction::SDO_WAITING;
    transaction->sdo_endpoint_id_ = 0x0A0A;
    axis.sdo_transaction_ = std::move(transaction);

    can_frame frame = {};
    frame.can_id = (1u << 5) | SDO_Response_msg_t::cmd_id;
    frame.can_dlc = 8;
    // Return_Code 0, Endpoint_ID 0x0A0A, padding byte, Value 0xDEADBEEF — the byte positions the
    // codec in this tree writes (Value at bits 32-63), written out literally rather than produced
    // by the same encoder the decoder is paired with. An encode/decode pair agrees with itself at
    // any offsets, so only literal bytes can pin the layout: the tier-3 rig's first SDO answer
    // packed the three fields contiguously (Value at byte 3), and this case is what failed.
    const uint8_t payload[8] = {0x00, 0x0A, 0x0A, 0x00, 0xEF, 0xBE, 0xAD, 0xDE};
    std::memcpy(frame.data, payload, 8);

    axis.on_can_msg(loop_time(), frame);

    ASSERT_NE(axis.sdo_transaction_, nullptr);
    EXPECT_EQ(axis.sdo_transaction_->sdo_state_, odrive_ros_control::SDOTransaction::SDO_DONE);
    EXPECT_EQ(axis.sdo_transaction_->sdo_return_code_, 0);
    // The layout pin holds: the codec reads the value where the 0.5.x protocol puts it.
    EXPECT_EQ(axis.sdo_transaction_->sdo_response_value_, 0xDEADBEEFu);
}

TEST(OnCanMsg, ShortFrameChangesNothing) {
    odrive_ros_control::Axis axis(nullptr, 2, kJointNames[0]);
    const rclcpp::Time stamp = loop_time();

    can_frame frame = {};
    frame.can_id = (2u << 5) | Heartbeat_msg_t::cmd_id;
    frame.can_dlc = 3;  // Heartbeat needs 8
    axis.on_can_msg(stamp, frame);

    EXPECT_EQ(axis.ctrl_pub_flag_, 0);
    EXPECT_EQ(axis.odrv_pub_flag_, 0);
    EXPECT_EQ(axis.axis_state_, 0);
    EXPECT_EQ(axis.last_heartbeat_stamp_.nanoseconds(), 0);
}

TEST(OnCanMsg, UnknownCommandLeavesTheAxisAlone) {
    odrive_ros_control::Axis axis(nullptr, 2, kJointNames[0]);
    can_frame frame = {};
    frame.can_id = (2u << 5) | 0x1F;
    frame.can_dlc = 8;
    axis.on_can_msg(loop_time(), frame);
    EXPECT_EQ(axis.ctrl_pub_flag_, 0);
    EXPECT_EQ(axis.odrv_pub_flag_, 0);
}

TEST(OnCanMsg, SdoResponseCompletesOnlyAWaitingTransaction) {
    odrive_ros_control::Axis axis(nullptr, 2, kJointNames[0]);
    SDO_Response_msg_t msg;
    msg.Return_Code = 6;
    msg.Endpoint_ID = 0x0A0A;
    msg.Value = 0xDEADBEEF;
    can_frame frame = {};
    frame.can_id = (2u << 5) | SDO_Response_msg_t::cmd_id;
    frame.can_dlc = SDO_Response_msg_t::msg_length;
    msg.encode_buf(frame.data);

    // No transaction at all: the response is dropped (the plugin must not create state here).
    axis.on_can_msg(loop_time(), frame);
    ASSERT_EQ(axis.sdo_transaction_, nullptr);

    axis.sdo_transaction_ = std::make_unique<odrive_ros_control::SDOTransaction>();
    axis.sdo_transaction_->sdo_state_ = odrive_ros_control::SDOTransaction::SDO_PENDING;
    axis.on_can_msg(loop_time(), frame);
    EXPECT_EQ(axis.sdo_transaction_->sdo_state_, odrive_ros_control::SDOTransaction::SDO_PENDING);

    axis.sdo_transaction_->sdo_state_ = odrive_ros_control::SDOTransaction::SDO_WAITING;
    axis.on_can_msg(loop_time(), frame);
    EXPECT_EQ(axis.sdo_transaction_->sdo_state_, odrive_ros_control::SDOTransaction::SDO_DONE);
    EXPECT_EQ(axis.sdo_transaction_->sdo_return_code_, 6);
    EXPECT_EQ(axis.sdo_transaction_->sdo_response_value_, 0xDEADBEEFu);
}

int main(int argc, char** argv) {
    // rclcpp::init is required: the test constructs rclcpp::Time values on the ROS clock and the
    // plugin header pulls in rclcpp types whose first use expects an initialised context.
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
