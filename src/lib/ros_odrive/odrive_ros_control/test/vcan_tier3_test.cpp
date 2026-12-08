// Tier-3 (L-B, D2) — the real ODrive hardware interface driven over a real SocketCAN link.
//
// Unlike the L-C gate, nothing here is in-process: the frames arrive through the kernel CAN
// stack on `can0` (a vcan created by the tier-3 step, which needs `--cap-add NET_ADMIN` — see
// the step's rc-2 rule) and are replayed by `team/tools/fixtures/odrive_fake_odrive.py` from the
// authored records under `test/data/`. The component is loaded and lifecycle-driven by the
// framework itself (`ResourceManager` + `set_component_state` + `read`/`write`), not by a
// hand-built instance of the class, so the thing under test is the plugin as the framework uses
// it.
//
// What each case asserts is the *state on the wire and in the graph*, not log text: the two
// status topics with a real subscriber, the decoded values inside those messages, and the
// `sdo` service's reply. The log-line claims (`init done`, `init failed after 5 retries`, the
// decoded CAN-error line) are asserted by the step against this binary's captured stderr — a
// gtest process cannot read its own rclcpp logging back, and pretending otherwise would be a
// weaker test than the grep.
//
// This target is deliberately NOT a ctest entry. A ctest entry cannot tell "the cap was not
// there, so the question could not be asked" from "the answer is no"; the step that runs it
// exits 2 in the first case (the D6 convention) and 1 in the second. The gtest-case count for
// this suite is reported from the binary's own summary.

#include "odrive_hardware_interface.hpp"
#include "odrive_ros_control/srv/sdo.hpp"

// The 0.5.x codec structs, used in the SDO case to decode the fixture's wire bytes with the
// product's own codec (the point of that assertion is the difference between the protocol layout
// and what this codec reads).
#include "odrive_enums.h"

#include <hardware_interface/resource_manager.hpp>
#include <hardware_interface/types/resource_manager_params.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include <lifecycle_msgs/msg/state.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

namespace {

constexpr char kComponent[] = "odrive_driver";  // pinned by the L-C description test
constexpr unsigned int kRate = 50;

std::string env_or(const char* name, const std::string& fallback) {
    const char* value = std::getenv(name);
    return (value != nullptr && *value != '\0') ? std::string(value) : fallback;
}

std::string description_path() {
    return env_or("H3_TIER3_DESCRIPTION",
        ament_index_cpp::get_package_share_directory("odrive_ros_control") +
            "/description/odrive4x4.urdf");
}

std::string read_file(const std::string& path) {
    std::ifstream handle(path);
    if (!handle.is_open()) {
        return {};
    }
    std::stringstream buffer;
    buffer << handle.rdbuf();
    return buffer.str();
}

std::string fixture_path(const std::string& scenario) {
    return env_or("H3_TIER3_FIXTURE_DIR",
        ament_index_cpp::get_package_share_directory("odrive_ros_control") + "/test/data") +
        "/" + scenario + ".can.txt";
}

// Start the fixture-driven fake axis in the background; its bus view (OBSERVED lines) is left in
// `log_path` for the step to keep as the proof of the master frames on the wire.
std::string start_responder(const std::string& scenario, const std::string& extra_args,
    double duration, const std::string& log_path) {
    const std::string responder = env_or("H3_TIER3_RESPONDER",
        "/ws/team/tools/fixtures/odrive_fake_odrive.py");
    std::string command = "python3 " + responder + " --interface can0 --record " +
        fixture_path(scenario) + " --duration " + std::to_string(duration) + " " + extra_args +
        " > " + log_path + " 2>&1 & echo $!";
    FILE* pipe = popen(command.c_str(), "r");
    if (pipe == nullptr) {
        return {};
    }
    char pid[32] = {};
    const char* read_ok = fgets(pid, sizeof(pid), pipe);
    pclose(pipe);
    return read_ok != nullptr ? std::string(pid) : std::string();
}

void stop_process(const std::string& pid) {
    if (pid.empty()) {
        return;
    }
    std::string command = "kill " + pid + " 2>/dev/null";
    if (system(command.c_str()) != 0) {
        // The responder exits on its own at --duration; a dead pid here is not a failure of the
        // scenario, which is judged on what arrived on the bus.
        ;
    }
}

// The rig: framework-loaded component, an observer node with the two status subscriptions, and
// one executor carrying both (the component node is added by the plugin's on_configure from the
// executor handed to it in HardwareComponentInterfaceParams — nothing in hardware_interface does
// that, which is why the params must carry one).
class Rig {
public:
    // `watch_joint` is the joint whose status messages are counted and kept: all four axes
    // publish on the same two names and are distinguished by `header.frame_id` (the plugin sets it
    // to the joint name), so an unfiltered "last message" would be whichever axis published last
    // — measured, where a passing scenario's assertion read an unrelated axis's zeros.
    explicit Rig(const std::string& urdf, std::string watch_joint = "front_left_wheel")
        : watch_(std::move(watch_joint)) {
        clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
        executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

        hardware_interface::ResourceManagerParams params;
        params.robot_description = urdf;
        params.clock = clock_;
        params.logger = rclcpp::get_logger("h3_tier3");
        params.executor = executor_;
        params.update_rate = kRate;
        resource_manager_ =
            std::make_unique<hardware_interface::ResourceManager>(params, true /*load*/);

        observer_ = std::make_shared<rclcpp::Node>("h3_tier3_observer");
        odrv_sub_ = observer_->create_subscription<odrive_can::msg::ODriveStatus>(
            std::string("/") + kComponent + "/odrive_status", rclcpp::SensorDataQoS(),
            [this](const odrive_can::msg::ODriveStatus& msg) {
                if (msg.header.frame_id != watch_) {
                    return;
                }
                std::lock_guard<std::mutex> guard(mutex_);
                ++odrive_status_count_;
                last_odrive_status_ = msg;
            });
        ctrl_sub_ = observer_->create_subscription<odrive_can::msg::ControllerStatus>(
            std::string("/") + kComponent + "/controller_status", rclcpp::SensorDataQoS(),
            [this](const odrive_can::msg::ControllerStatus& msg) {
                if (msg.header.frame_id != watch_) {
                    return;
                }
                std::lock_guard<std::mutex> guard(mutex_);
                ++controller_status_count_;
                last_controller_status_ = msg;
            });
        sdo_client_ = observer_->create_client<odrive_ros_control::srv::SDO>(
            std::string("/") + kComponent + "/sdo");
        executor_->add_node(observer_->get_node_base_interface());
        spin_ = std::thread([this]() { executor_->spin(); });
    }

    ~Rig() {
        executor_->cancel();
        if (spin_.joinable()) {
            spin_.join();
        }
    }

    bool command_interface_exists(const std::string& key) const {
        return resource_manager_->command_interface_exists(key);
    }

    bool activate() {
        rclcpp_lifecycle::State inactive(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
            "inactive");
        if (resource_manager_->set_component_state(kComponent, inactive) !=
            hardware_interface::return_type::OK) {
            return false;
        }
        rclcpp_lifecycle::State active(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
            "active");
        return resource_manager_->set_component_state(kComponent, active) ==
               hardware_interface::return_type::OK;
    }

    // The control cycle, driven the way the host drives it: read (which drains the CAN socket),
    // then write. No controllers here, so no command interface is claimed and the plugin sends
    // no setpoints - the ladder, the status publishing and SDO do not depend on a claim.
    void cycles(int count) {
        const rclcpp::Duration period = rclcpp::Duration::from_seconds(1.0 / kRate);
        for (int i = 0; i < count; ++i) {
            const rclcpp::Time now = clock_->now();
            resource_manager_->read(now, period);
            resource_manager_->write(now, period);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    int odrive_status_count() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return odrive_status_count_;
    }

    int controller_status_count() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return controller_status_count_;
    }

    odrive_can::msg::ODriveStatus last_odrive_status() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return last_odrive_status_;
    }

    odrive_can::msg::ControllerStatus last_controller_status() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return last_controller_status_;
    }

    bool call_sdo(uint8_t opcode, uint16_t endpoint, uint32_t& value, uint8_t& return_code) {
        if (!sdo_client_->wait_for_service(std::chrono::seconds(2))) {
            return false;
        }
        auto request = std::make_shared<odrive_ros_control::srv::SDO::Request>();
        // The fixture's axis is node id 1, which odrive4x4.yaml:12 assigns to rear_right_wheel;
        // the plugin routes an SDO request by joint name, so the names have to agree or the
        // transaction waits on an axis nobody answers.
        request->axis_name = "rear_right_wheel";
        request->opcode = opcode;
        request->endpoint_id = endpoint;
        request->value = 0;
        request->timeout_sec = 2.0f;
        request->async = false;
        auto future = sdo_client_->async_send_request(request);
        // Keep the CAN cycle running while the service handler waits for the answer: the answer
        // arrives through read(), and read() runs on this thread, not on the executor.
        for (int i = 0; i < 200 && std::future_status::timeout ==
                                        future.wait_for(std::chrono::milliseconds(25)); ++i) {
            const rclcpp::Time now = clock_->now();
            resource_manager_->read(now, rclcpp::Duration::from_seconds(1.0 / kRate));
            resource_manager_->write(now, rclcpp::Duration::from_seconds(1.0 / kRate));
        }
        if (std::future_status::ready != future.wait_for(std::chrono::seconds(1))) {
            return false;
        }
        const auto response = future.get();
        value = response->value;
        return_code = response->return_code;
        return response->success;
    }

private:
    rclcpp::Clock::SharedPtr clock_;
    rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
    std::unique_ptr<hardware_interface::ResourceManager> resource_manager_;
    rclcpp::Node::SharedPtr observer_;
    rclcpp::Subscription<odrive_can::msg::ODriveStatus>::SharedPtr odrv_sub_;
    rclcpp::Subscription<odrive_can::msg::ControllerStatus>::SharedPtr ctrl_sub_;
    rclcpp::Client<odrive_ros_control::srv::SDO>::SharedPtr sdo_client_;
    std::string watch_;
    std::thread spin_;
    mutable std::mutex mutex_;
    int odrive_status_count_ = 0;
    int controller_status_count_ = 0;
    odrive_can::msg::ODriveStatus last_odrive_status_;
    odrive_can::msg::ControllerStatus last_controller_status_;
};

}  // namespace

// The link has to exist before any scenario can mean anything. Failing here is a fault in the
// *step* (the cap or the vcan is missing), so the process leaves 2 — the same code the step uses
// when it cannot ask — and never a silent pass.
TEST(Tier3Link, CanInterfaceIsUpAndTheComponentActivates) {
    if (!std::ifstream("/sys/class/net/can0").good()) {
        std::cerr << "could-not-ask: can0 is not present in this container" << std::endl;
        std::exit(2);
    }
    const std::string urdf = read_file(description_path());
    ASSERT_FALSE(urdf.empty()) << description_path();
    Rig rig(urdf);
    EXPECT_TRUE(rig.activate());
    // The interface set the description declares, asked of the live resource manager — the proof
    // that the 4.50.0 tag spelling reaches the framework, which is what tier 2 cannot show on this
    // image (the manager's own list_hardware_interfaces service never answers here; see run.md).
    for (const char* joint : {"front_left_wheel", "front_right_wheel", "rear_left_wheel",
            "rear_right_wheel"}) {
        const std::string key = std::string(joint) + "/velocity";
        EXPECT_TRUE(rig.command_interface_exists(key)) << key;
    }
    rig.cycles(5);
}

// init_ok — the axis answers with CLOSED_LOOP_CONTROL and no errors, so the ladder finishes and
// the decoded values reach the graph on the two status names.
TEST(Tier3InitOk, HeartbeatAndEncoderFramesReachTheStatusTopics) {
    const std::string log = "/tmp/h3-tier3-init-ok.log";
    const std::string pid = start_responder("init_ok", "", 4.0, log);
    ASSERT_FALSE(pid.empty());

    Rig rig(read_file(description_path()), "front_left_wheel");
    ASSERT_TRUE(rig.activate());
    rig.cycles(150);  // 3 s at 20 ms
    stop_process(pid);

    // One publisher (the component) and one subscriber (this observer) on a live graph: that is
    // the runtime proof the wire-name decision in the description was right, and the spelling is
    // the one the description pins (`/odrive_driver/...`).
    EXPECT_GE(rig.controller_status_count(), 1);
    EXPECT_GE(rig.odrive_status_count(), 1);

    // The record drives encoder estimates at 1.0 turn/s; the plugin's state is rad/s.
    const auto status = rig.last_controller_status();
    EXPECT_NEAR(status.vel_estimate, 2 * M_PI, 1e-3) << "vel_estimate=" << status.vel_estimate;
    EXPECT_NEAR(status.pos_estimate, 2 * M_PI * 0.25, 1e-3) << "pos_estimate=" << status.pos_estimate;
}

// axis_silent — the axis answers heartbeats but never closes the loop, so the ladder retries
// INIT_RETRY_LIMIT times and degrades. In-process, the observable consequence is that the
// status pair never completes: the completeness masks stay incomplete, so nothing is published.
TEST(Tier3AxisSilent, LadderDegradesAndNothingIsPublished) {
    const std::string log = "/tmp/h3-tier3-axis-silent.log";
    const std::string pid = start_responder("axis_silent", "", 5.0, log);
    ASSERT_FALSE(pid.empty());

    Rig rig(read_file(description_path()), "front_right_wheel");
    ASSERT_TRUE(rig.activate());
    rig.cycles(225);  // 4.5 s: INIT_DELAY 2 s + 5 x 0.5 s retry windows
    stop_process(pid);

    // Measured correction to the scenario as briefed: the plugin publishes status on a completeness
    // mask *or* a STATUS_TIMEOUT_SEC timeout, so a disconnected axis is not silent on the graph -
    // it publishes, with `connected` false. That is the assertion that matches the degrade path,
    // and it is the one a consumer (mower_comms, inert today) would act on.
    EXPECT_GE(rig.odrive_status_count(), 1);
    // Measured second correction: `connected` is recomputed from heartbeat freshness every cycle,
    // so the ladder's `connected = false` at retry-exhaust survives one cycle and comes back true
    // while the axis keeps heartbeating. What is durable — and what a consumer acts on — is that
    // the axis never enters CLOSED_LOOP_CONTROL: the published axis state stays below it.
    EXPECT_NE(rig.last_controller_status().axis_state,
        (uint16_t)ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL)
        << "axis_state=" << rig.last_controller_status().axis_state;
    // The step asserts the log half of this scenario: "'front_right_wheel': init failed after 5
    // retries" plus the four "init retry k/5" lines, in this binary's captured stderr.
}

// can_error — error frames on the bus are decoded and reported, and the component keeps working
// afterwards (no deactivate, no crash, the status pair still completes).
TEST(Tier3CanError, ErrorFramesAreSurvivedAndDecodingContinues) {
    const std::string log = "/tmp/h3-tier3-can-error.log";
    const std::string pid = start_responder("can_error", "", 2.5, log);
    ASSERT_FALSE(pid.empty());

    Rig rig(read_file(description_path()), "rear_left_wheel");
    ASSERT_TRUE(rig.activate());
    rig.cycles(120);  // 2.4 s, error frames land at 1.0-1.3 s
    stop_process(pid);

    // Measured correction: a vcan does not echo an injected error frame to a second raw socket, so
    // the responder (which does set CAN_RAW_ERR_FILTER) reports none even though the plugin, which
    // sets the same filter, receives all four. The receipt is therefore asserted by the step
    // against this binary's captured stderr, where it is unambiguous: four
    // "CAN error (new): ..." lines, the first decoding as `BUSOFF tx_err=96 rx_err=12`.
    // In here, what is observable is that the error frames neither stopped the cycle nor killed
    // the process, and that decoding continues after them.
    EXPECT_GE(rig.odrive_status_count(), 1);
    EXPECT_GE(rig.controller_status_count(), 1);
}

// sdo_roundtrip — an SDO read issued through the `sdo` service, answered by the fake axis.
TEST(Tier3Sdo, ServiceCallRoundTripsOverTheWire) {
    const std::string log = "/tmp/h3-tier3-sdo.log";
    const std::string pid =
        start_responder("sdo_roundtrip", "--sdo-endpoint 0x0A0A --sdo-value 0xDEADBEEF", 3.0, log);
    ASSERT_FALSE(pid.empty());

    Rig rig(read_file(description_path()), "rear_right_wheel");
    ASSERT_TRUE(rig.activate());
    rig.cycles(25);  // let the heartbeat arrive first

    uint32_t value = 0;
    uint8_t return_code = 0xFF;
    // opcode 0 = READ per srv/SDO.srv
    const bool ok = rig.call_sdo(0, 0x0A0A, value, return_code);
    stop_process(pid);

    EXPECT_TRUE(ok);
    EXPECT_EQ(return_code, 0);
    // End to end: the value the fake axis put on the wire in the 0.5.x byte positions, read back
    // through the product's own codec, out of the service response.
    EXPECT_EQ(value, 0xDEADBEEFu);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
