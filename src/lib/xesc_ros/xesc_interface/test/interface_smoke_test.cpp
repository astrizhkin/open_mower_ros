// H1 L-C gate (brief §4): an in-process test of the two things H2 and H5 compile against.
// No device, no graph, no topic, no fixture — H1 performs no device I/O at all, and the
// owner's ruling of 2026-12-08 (no real-hardware communication data, synthetic at most) is
// satisfied by construction rather than by care: there is nothing here to synthesise.
//
// What it is for:
//  1. the generated message type is usable and its FIELD NAMES survive — those names are the
//     wire contract (`hardware-ladder` §1 rule 2) that H2's driver fills and H5's
//     `mower_comms` reads; and the `std_msgs/msg/Header` qualification of
//     XescStateStamped.msg is exercised by writing through `header.stamp`;
//  2. the fault/state CONSTANTS survive generation with their values. They are the safety
//     vocabulary: H2's firmware gate compares `fault_code` against these and H5's emergency
//     path branches on them, so a silently different value is an emergency-path change. The
//     whole set is pinned at compile time, not just the two the brief names;
//  3. the four-virtual contract is constructible and callable through a base pointer — the
//     exact shape H2's driver is built in, proven before H2 exists.

#include <gtest/gtest.h>

#include <xesc_interface/xesc_interface.h>

#include <xesc_msgs/msg/xesc_state.hpp>
#include <xesc_msgs/msg/xesc_state_stamped.hpp>

#include <type_traits>

namespace {

// The recording implementation of the contract. Defining it at file scope is deliberate: it
// is the earliest possible proof that `xesc_interface::XescInterface` is includable
// standalone and implementable without touching a driver.
class FakeXesc : public xesc_interface::XescInterface {
 public:
  void getStatus(xesc_msgs::msg::XescStateStamped &state) override {
    ++get_status_calls;
    state = last_state;
  }

  void getStatusBlocking(xesc_msgs::msg::XescStateStamped &state) override {
    ++get_status_blocking_calls;
    state = last_state;
  }

  void setDutyCycle(float duty_cycle) override {
    ++set_duty_cycle_calls;
    last_duty_cycle = duty_cycle;
  }

  void stop() override {
    ++stop_calls;
    last_duty_cycle = 0.0f;
  }

  int get_status_calls = 0;
  int get_status_blocking_calls = 0;
  int set_duty_cycle_calls = 0;
  int stop_calls = 0;
  float last_duty_cycle = -1.0f;
  xesc_msgs::msg::XescStateStamped last_state{};
};

}  // namespace

// Every field of XescState, written and read back through the generated type. The names are
// asserted by compiling against them: if rosidl renamed or dropped one, this test stops
// building rather than passing quietly.
TEST(XescMsgs, StateFieldsRoundTrip) {
  xesc_msgs::msg::XescState state{};
  state.connection_state = 3;
  state.fw_major = 5;
  state.fw_minor = 3;
  state.voltage_input = 57.4;
  state.temperature_pcb = 41.25;
  state.temperature_motor = 62.5;
  state.current_input = 12.75;
  state.duty_cycle = 0.75;
  state.direction = 1;
  state.tacho = 123456u;
  state.tacho_absolute = 987654u;
  state.rpm = -4321;
  state.fault_code = 2048;

  EXPECT_EQ(state.connection_state, 3);
  EXPECT_EQ(state.fw_major, 5);
  EXPECT_EQ(state.fw_minor, 3);
  EXPECT_DOUBLE_EQ(state.voltage_input, 57.4);
  EXPECT_DOUBLE_EQ(state.temperature_pcb, 41.25);
  EXPECT_DOUBLE_EQ(state.temperature_motor, 62.5);
  EXPECT_DOUBLE_EQ(state.current_input, 12.75);
  EXPECT_DOUBLE_EQ(state.duty_cycle, 0.75);
  EXPECT_EQ(state.direction, 1);
  EXPECT_EQ(state.tacho, 123456u);
  EXPECT_EQ(state.tacho_absolute, 987654u);
  EXPECT_EQ(state.rpm, -4321);
  EXPECT_EQ(state.fault_code, 2048);

  // The signed field really is signed: `rpm` carries reverse, and an unsigned widening here
  // would silently turn a negative rpm into a large positive one downstream.
  static_assert(std::is_signed<decltype(state.rpm)>::value, "rpm must stay signed");
}

// The qualified Header is the one content edit §3 makes, and it is exercised rather than
// assumed: writing through `header.stamp` only compiles and works if
// `std_msgs/msg/Header` resolved to the generated std_msgs type.
TEST(XescMsgs, StampedHeaderIsQualifiedAndUsable) {
  xesc_msgs::msg::XescStateStamped stamped{};
  stamped.header.stamp.sec = 1701;
  stamped.header.stamp.nanosec = 250000000u;
  stamped.header.frame_id = "base_link";
  stamped.state.fault_code = xesc_msgs::msg::XescState::XESC_FAULT_OVERCURRENT;

  EXPECT_EQ(stamped.header.stamp.sec, 1701);
  EXPECT_EQ(stamped.header.stamp.nanosec, 250000000u);
  EXPECT_EQ(stamped.header.frame_id, "base_link");
  EXPECT_EQ(stamped.state.fault_code, 16);
}

// Compile-time proof that the constants survived generation with their values — every one of
// them, from `msg/XescState.msg`. `EXPECT_EQ` would also pass if a constant drifted into an
// unrelated int; `static_assert` cannot, and it fails the build at the line that moved.
TEST(XescMsgs, FaultAndConnectionConstantsKeepTheirValues) {
  using State = xesc_msgs::msg::XescState;

  static_assert(State::XESC_FAULT_UNINITIALIZED == 1, "");
  static_assert(State::XESC_FAULT_WATCHDOG == 2, "");
  static_assert(State::XESC_FAULT_UNDERVOLTAGE == 4, "");
  static_assert(State::XESC_FAULT_OVERVOLTAGE == 8, "");
  static_assert(State::XESC_FAULT_OVERCURRENT == 16, "");
  static_assert(State::XESC_FAULT_OVERTEMP_MOTOR == 32, "");
  static_assert(State::XESC_FAULT_OVERTEMP_PCB == 64, "");
  static_assert(State::XESC_FAULT_INVALID_HALL == 128, "");
  static_assert(State::XESC_FAULT_INTERNAL_ERROR == 256, "");
  static_assert(State::XESC_FAULT_OPEN_LOAD == 512, "");
  static_assert(State::XESC_FAULT_TEMP_WARNING_MOTOR == 1024, "");
  static_assert(State::XESC_FAULT_TEMP_WARNING_PCB == 2048, "");

  static_assert(State::XESC_CONNECTION_STATE_DISCONNECTED == 0, "");
  static_assert(State::XESC_CONNECTION_STATE_WAITING_FOR_FW == 1, "");
  static_assert(State::XESC_CONNECTION_STATE_CONNECTED_INCOMPATIBLE_FW == 2, "");
  static_assert(State::XESC_CONNECTION_STATE_CONNECTED == 3, "");

  // The two the brief names, also checked at run time so they appear in the result counts
  // rather than only in a build that succeeded.
  EXPECT_EQ(State::XESC_FAULT_WATCHDOG, 2);
  EXPECT_EQ(State::XESC_CONNECTION_STATE_CONNECTED, 3);

  // The fault set is a bitmask, so overlap would be a silent ambiguity in every
  // "which fault is this" comparison downstream.
  EXPECT_EQ(State::XESC_FAULT_UNINITIALIZED | State::XESC_FAULT_WATCHDOG, 3);
}

// H2's compile-time dependency, proven early: the interface is implementable and every call
// reaches the implementation through a base pointer.
TEST(XescInterfaceContract, FourVirtualsAreCallableThroughABasePointer) {
  FakeXesc fake;
  xesc_interface::XescInterface *iface = &fake;

  xesc_msgs::msg::XescStateStamped reply{};
  reply.state.fw_major = 5;
  fake.last_state = reply;

  iface->setDutyCycle(0.4f);
  EXPECT_FLOAT_EQ(fake.last_duty_cycle, 0.4f);

  iface->getStatus(reply);
  iface->getStatusBlocking(reply);
  EXPECT_EQ(fake.get_status_calls, 1);
  EXPECT_EQ(fake.get_status_blocking_calls, 1);
  EXPECT_EQ(reply.state.fw_major, 5);

  iface->stop();
  EXPECT_EQ(fake.stop_calls, 1);
  EXPECT_FLOAT_EQ(fake.last_duty_cycle, 0.0f);

  // No extra virtuals crept in and nothing here owns memory: the contract is still exactly
  // four pure virtuals reached through a base pointer, and the interface stays polymorphic
  // (which is what makes the base-pointer call above a virtual dispatch, not a slice).
  static_assert(std::is_polymorphic<xesc_interface::XescInterface>::value,
                "XescInterface must stay polymorphic — the base-pointer calls above are "
                "virtual dispatch only while it is");
}
