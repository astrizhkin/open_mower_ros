// bridge_bringup_test — L-B topic leg for the H6 bridge (task-79), the ctest sibling of the
// named bring-up gates under acceptance/H6/ (the H4 datum_service_test precedent: the subject
// is a running product node + endpoint pair, where a ctest failure is already loud).
//
// The built radio_bridge_node runs as a subprocess (fork/execv — the datum_service_test
// shape), started with the FOUR launch remaps passed verbatim as `-r` args, so every endpoint
// in this leg joins at the PRODUCTION wire name:
//     /xbot_radio/tx_e3_payload   /xbot_radio/rx_e3_payload
//     /xbot_radio/rx_e3kv         /radio_bridge/schedule_e3kv
// That makes the remap set itself part of the proven join (ruling Ⓥ1's fourth name included),
// while the node's own literals stay relative (brief §0.3).
//
// Timings are shrunk through the node's own declared params (batch_interval / retry_interval /
// max_retries) — never through edits to the node. Windows are generous: ctest TIMEOUT 300
// covers DDS discovery, not arithmetic (H4 precedent note).
//
// Fixtures AUTHORED (D1 refused); verdicts are "passes against protocol-as-specified"
// (synthetic-fixtures-2026-12-08.md caveat). The oversized-KV leg pins the PRESERVED throw
// hazard (brief §0.9 as amended, Ⓥ2, lead ruling 2026-12-09) at its MEASURED shape: the throw
// reaches std::terminate and the node process dies by SIGABRT — the body asserts exactly that
// (WIFSIGNALED + SIGABRT, the terminate text in the persisted child log, a bounded follow-up
// call that goes unanswered). Nothing here assumes survival; the fix-vs-keep question is
// task-80's, not this branch's.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "e3_lib/e3parser.h"
#include "e3_lib/msg/e3_kv_input.hpp"
#include "e3_lib/srv/schedule_e3_kv.hpp"

#ifndef BRIDGE_BINARY
#error "BRIDGE_BINARY must be defined by CMake (the built radio_bridge_node)"
#endif

namespace {

using namespace std::chrono_literals;

// This suite's OWN ROS_DOMAIN_ID, pinned at process start before any rclcpp::init — the
// comms_gates_pty_test pattern (H5 §4 isolation; the forked node inherits the env, so parent
// and child share this domain and no other run's graph can leak into the capture).
constexpr int kDomainId = 88;

// The four production remaps, byte-identical to the launch block under test.
const std::vector<std::string> kRemaps = {
    "-r", "tx_e3_payload:=/xbot_radio/tx_e3_payload",
    "-r", "rx_e3_payload:=/xbot_radio/rx_e3_payload",
    "-r", "rx_e3kv:=/xbot_radio/rx_e3kv",
    "-r", "schedule_e3kv:=/radio_bridge/schedule_e3kv",
};

struct BridgeProc {
    pid_t pid = -1;
    std::string log_path;

    // RAII: an ASSERT_* early-return must not leak a live second radio_bridge into the
    // next test (measured at H6 raw/13: leaked nodes polluted every later leg).
    ~BridgeProc() { stop(); }

    bool start(const std::string& tag, const std::vector<std::string>& params) {
        // Child stdout/stderr lands next to the test binary (build dir, bind-mounted and
        // host-readable after the run) — /tmp inside a --rm container is evidence that dies
        // with the container.
        log_path = std::string(TEST_LOG_DIR) + "/bridge_bringup_test_" + tag + ".log";
        ::mkdir(TEST_LOG_DIR, 0755);   // one level under the (existing) build dir
        pid = ::fork();
        if (pid < 0) return false;
        if (pid == 0) {
            int lfd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
            if (lfd < 0) _exit(127);
            ::dup2(lfd, 1);
            ::dup2(lfd, 2);
            ::setenv("ROS_HOME", "/tmp/ros", 1);   // container logs stay in /tmp (TEAM.md §4.5)
            std::vector<std::string> argv = {BRIDGE_BINARY, "--ros-args"};
            for (const auto& r : kRemaps) argv.push_back(r);
            for (const auto& p : params) argv.push_back(p);
            std::vector<char*> cargv;
            for (auto& a : argv) cargv.push_back(const_cast<char*>(a.c_str()));
            cargv.push_back(nullptr);
            ::execv(BRIDGE_BINARY, cargv.data());
            _exit(127);
        }
        return true;
    }

    void stop() {
        if (pid > 0) {
            ::kill(pid, SIGINT);
            int status = 0;
            ::waitpid(pid, &status, 0);
            pid = -1;
        }
    }

    // Ruled leg (6) helper (lead ruling 2026-12-09, option a): wait for the child to die
    // by itself (the preserved throw hazard) and report the wait status.
    bool wait_exit(int& status_out, std::chrono::milliseconds timeout) {
        if (pid <= 0) return false;
        auto end = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < end) {
            int st = 0;
            pid_t r = ::waitpid(pid, &st, WNOHANG);
            if (r == pid) { pid = -1; status_out = st; return true; }
            if (r < 0) return false;
            std::this_thread::sleep_for(50ms);
        }
        return false;
    }

    std::string log() {
        std::string out;
        int fd = ::open(log_path.c_str(), O_RDONLY);
        if (fd < 0) return out;
        char buf[4096];
        ssize_t n;
        while ((n = ::read(fd, buf, sizeof buf)) > 0) out.append(buf, n);
        ::close(fd);
        return out;
    }
};

// In-process participant: subscribers on the production names + service client.
class Probe {
public:
    explicit Probe(rclcpp::NodeOptions o = rclcpp::NodeOptions{})
        : node_(std::make_shared<rclcpp::Node>("h6_bridge_probe", o)) {
        tx_sub_ = node_->create_subscription<std_msgs::msg::UInt8MultiArray>(
            "/xbot_radio/tx_e3_payload", 10,
            [this](std_msgs::msg::UInt8MultiArray::SharedPtr m) {
                std::lock_guard<std::mutex> lk(m_);
                tx_.msgs.push_back(*m);
            });
        kv_sub_ = node_->create_subscription<e3_lib::msg::E3KVInput>(
            "/xbot_radio/rx_e3kv", 10,
            [this](e3_lib::msg::E3KVInput::SharedPtr m) {
                std::lock_guard<std::mutex> lk(m_);
                kv_.msgs.push_back(*m);
            });
        cli_ = node_->create_client<e3_lib::srv::ScheduleE3KV>("/radio_bridge/schedule_e3kv");
        pub_ = node_->create_publisher<std_msgs::msg::UInt8MultiArray>(
            "/xbot_radio/rx_e3_payload", 10);
    }

    // Spin the probe until `pred` holds or the deadline passes. Returns whether it held.
    template <typename Pred>
    bool until(Pred pred, std::chrono::milliseconds timeout) {
        auto end = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < end) {
            rclcpp::spin_some(node_);
            if (pred()) return true;
            std::this_thread::sleep_for(20ms);
        }
        return pred();
    }

    bool wait_service(std::chrono::milliseconds timeout) {
        auto end = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < end) {
            if (cli_->service_is_ready()) return true;
            std::this_thread::sleep_for(50ms);
            rclcpp::spin_some(node_);
        }
        return false;
    }

    e3_lib::srv::ScheduleE3KV::Response::SharedPtr call(
        const std::vector<e3_lib::msg::E3KVInput>& kvs, std::chrono::milliseconds timeout) {
        auto req = std::make_shared<e3_lib::srv::ScheduleE3KV::Request>();
        req->kvs = kvs;
        if (!cli_->service_is_ready()) return nullptr;
        auto f = cli_->async_send_request(req);
        // The response is only PROCESSED while the node spins (measured at H6 raw/13:
        // f.wait_for() without spinning the client node = guaranteed timeout even though
        // the live node answers correctly — the manual CLI join in raw/14e proves it).
        if (rclcpp::spin_until_future_complete(node_, f, timeout) !=
            rclcpp::FutureReturnCode::SUCCESS)
            return nullptr;
        return f.get();
    }

    void publish_payload(const std::vector<uint8_t>& bytes) {
        std_msgs::msg::UInt8MultiArray m;
        m.data = bytes;
        pub_->publish(m);
    }

    // DIAG (rx flake hunt): self-echo of what the bridge actually receives.
    void start_self_echo() {
        echo_sub_ = node_->create_subscription<std_msgs::msg::UInt8MultiArray>(
            "/xbot_radio/rx_e3_payload", 10,
            [this](std_msgs::msg::UInt8MultiArray::SharedPtr m) {
                std::lock_guard<std::mutex> lk(m_);
                echo_.msgs.push_back(*m);
            });
    }
    std::vector<std_msgs::msg::UInt8MultiArray> echo_msgs() {
        std::lock_guard<std::mutex> lk(m_); return echo_.msgs;
    }

    size_t tx_count()  { std::lock_guard<std::mutex> lk(m_); return tx_.msgs.size(); }
    std::vector<std_msgs::msg::UInt8MultiArray> tx_msgs() {
        std::lock_guard<std::mutex> lk(m_); return tx_.msgs;
    }
    std::vector<e3_lib::msg::E3KVInput> kv_msgs() {
        std::lock_guard<std::mutex> lk(m_); return kv_.msgs;
    }

    rclcpp::Node::SharedPtr node_;
private:
    struct Bucket { std::vector<std_msgs::msg::UInt8MultiArray> msgs; };
    struct KVBucket { std::vector<e3_lib::msg::E3KVInput> msgs; };
    Bucket tx_;
    KVBucket kv_;
    Bucket echo_;
    rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr echo_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr tx_sub_;
    rclcpp::Subscription<e3_lib::msg::E3KVInput>::SharedPtr kv_sub_;
    rclcpp::Client<e3_lib::srv::ScheduleE3KV>::SharedPtr cli_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr pub_;
    std::mutex m_;
};

e3_lib::msg::E3KVInput mk(uint16_t key, uint8_t cmd, uint8_t unit, std::vector<uint8_t> p) {
    e3_lib::msg::E3KVInput kv;
    kv.key = key;
    kv.cmd_type = cmd;
    kv.data_unit = unit;
    kv.payload = std::move(p);
    return kv;
}

// All KV entries carried by every tx message seen so far.
std::vector<e3::E3KVEntry> all_tx_entries(Probe& p) {
    std::vector<e3::E3KVEntry> out;
    for (const auto& m : p.tx_msgs()) {
        auto es = e3::parse_e3_payload(m.data.data(), m.data.size());
        out.insert(out.end(), es.begin(), es.end());
    }
    return out;
}

}  // namespace

// (1) Empty request → named refusal: success=false, message "empty request" — the ROS 1
// values byte-for-byte, including that the service still ANSWERS (the dead `return false`
// channel lesson from H4/raw/45a applies to the request side too).
TEST(bridge_bringup_test, empty_request_named_refusal) {
    BridgeProc b;
    ASSERT_TRUE(b.start("empty", {}));
    Probe p;
    ASSERT_TRUE(p.wait_service(30s)) << "service never came up at /radio_bridge/schedule_e3kv";
    auto res = p.call({}, 5s);
    ASSERT_NE(res, nullptr);
    EXPECT_FALSE(res->success);
    EXPECT_EQ(res->message, "empty request");
    b.stop();
}

// (2) Immediate key → KV bytes out on the production name, field-level payload assertion.
TEST(bridge_bringup_test, immediate_key_tx_bytes) {
    BridgeProc b;
    ASSERT_TRUE(b.start("immediate", {}));
    Probe p;
    ASSERT_TRUE(p.wait_service(30s));
    auto res = p.call({mk(0x0200, e3::SET, e3::BOOL, {0x01})}, 5s);
    ASSERT_NE(res, nullptr);
    EXPECT_TRUE(res->success);
    EXPECT_EQ(res->message, "1 immediate, 0 batched");
    ASSERT_TRUE(p.until([&]{ return p.tx_count() >= 1; }, 10s));
    auto entries = all_tx_entries(p);
    ASSERT_GE(entries.size(), 1u);
    const auto& e = entries[0];
    EXPECT_EQ(e.key, 0x0200);
    EXPECT_EQ(e.cmd_type, e3::SET);
    EXPECT_EQ(e.data_unit, e3::BOOL);
    EXPECT_EQ(e.payload, (std::vector<uint8_t>{0x01}));
    b.stop();
}

// (3) Batch key (>0x03FF): silent at first, then a flush inside the SHRUNK batch window —
// the silence is the batch semantics, the flush proves the timer is on the node clock.
TEST(bridge_bringup_test, batch_key_silent_then_flush) {
    BridgeProc b;
    ASSERT_TRUE(b.start("batch", {"-p", "batch_interval:=0.5"}));
    Probe p;
    ASSERT_TRUE(p.wait_service(30s));
    auto res = p.call({mk(0x0400, e3::SET, e3::BYTE, {0x2A})}, 5s);
    ASSERT_NE(res, nullptr);
    EXPECT_TRUE(res->success);
    EXPECT_EQ(res->message, "0 immediate, 1 batched");
    // Silence window: well past any immediate path, well inside 0.5 s × slack.
    p.until([]{ return false; }, 200ms);
    EXPECT_EQ(p.tx_count(), 0u) << "batch key must not send immediately";
    ASSERT_TRUE(p.until([&]{ return p.tx_count() >= 1; }, 5s));
    bool found = false;
    for (const auto& e : all_tx_entries(p))
        if (e.key == 0x0400 && e.payload == std::vector<uint8_t>{0x2A}) found = true;
    EXPECT_TRUE(found);
    b.stop();
}

// (4) rx_e3_payload in → rx_e3kv out field-equal, plus the ACK KV back out on tx — the full
// inbound join across the fourth-name remap set.
TEST(bridge_bringup_test, rx_forward_and_ack) {
    BridgeProc b;
    ASSERT_TRUE(b.start("rx", {}));
    Probe p;
    p.start_self_echo();   // DIAG (rx hunt): what bytes does the bridge side actually see?
    // Warm first: the node prints its Started line; wait for discovery by waiting on the
    // service pair (same graph), then publish.
    ASSERT_TRUE(p.wait_service(30s));
    e3::E3KVEntry inbound;
    inbound.key = 0x0123;                       // immediate range → ACK owed
    inbound.cmd_type = e3::SET;
    inbound.data_unit = e3::INT16;
    inbound.payload = {0x11, 0x22};
    auto payload = e3::split_into_payloads({inbound});
    ASSERT_EQ(payload.size(), 1u);
    auto self_expect = payload[0];
    p.publish_payload(payload[0]);
    ASSERT_TRUE(p.until([&]{ return !p.kv_msgs().empty(); }, 10s));
    std::string hexb;
    for (const auto& e : p.echo_msgs())
        for (auto by : e.data) { char buf[8]; std::snprintf(buf, sizeof buf, "%02X ", by); hexb += buf; }
    std::string want;
    for (auto by : self_expect) { char buf[8]; std::snprintf(buf, sizeof buf, "%02X ", by); want += buf; }
    EXPECT_EQ(p.echo_msgs().size(), 1u);
    EXPECT_EQ(hexb, want) << "bridge-side view of my publish (self-echo)";
    // COPY, not `const auto&`: kv_msgs() returns a temporary vector — binding a reference
    // to its element leaves it dangling at the end of the statement. That is the measured
    // root cause of the raw/18-19 "garbage fields + empty payload" failures (the bridge
    // parsed correctly all along: its ACK leg fired and the self-echo bytes were exact).
    const auto fwd = p.kv_msgs()[0];
    EXPECT_EQ(fwd.key, 0x0123);
    EXPECT_EQ(fwd.cmd_type, uint8_t(e3::SET));
    EXPECT_EQ(fwd.data_unit, uint8_t(e3::INT16));
    EXPECT_EQ(fwd.payload, (std::vector<uint8_t>{0x11, 0x22}));
    // The ACK for 0x0123 must come back out on tx_e3_payload.
    ASSERT_TRUE(p.until([&]{
        for (const auto& e : all_tx_entries(p))
            if (e.key == 0x0123 && e.cmd_type == e3::ACK) return true;
        return false;
    }, 10s));
    b.stop();
}

// (5) Retry frequency + eviction at max_retries, pinned by OBSERVABLE publishes (no log
// scraping for the count): with retry_interval 0.3 s and max_retries 2 the node sends the
// initial flush plus exactly (max_retries-1) retries, then goes silent — eviction happened.
TEST(bridge_bringup_test, retry_then_evict_at_max_retries) {
    BridgeProc b;
    ASSERT_TRUE(b.start("retry", {"-p", "retry_interval:=0.3", "-p", "max_retries:=2"}));
    Probe p;
    ASSERT_TRUE(p.wait_service(30s));
    auto res = p.call({mk(0x0210, e3::SET, e3::BOOL, {0x01})}, 5s);
    ASSERT_NE(res, nullptr);
    // 1 initial (retransmit_count=1) + one retry at count 1→2 = 2 tx messages for this key.
    ASSERT_TRUE(p.until([&]{ return p.tx_count() >= 2u; }, 10s));
    auto n_at_2 = p.tx_count();
    p.until([]{ return false; }, 2500ms);       // several retry windows pass
    EXPECT_EQ(p.tx_count(), n_at_2) << "node must go silent after eviction (max_retries reached)";
    const std::string log = b.log();
    EXPECT_NE(log.find("[e3_bridge] Retry #1 for key=0x0210"), std::string::npos) << log;
    EXPECT_NE(log.find("max retries (2) exceeded for key=0x0210"), std::string::npos) << log;
    b.stop();
}

// (6) The PRESERVED throw hazard, pinned at its MEASURED shape (lead ruling 2026-12-09,
// option (a), superseding the brief's unverified "survives" sentence — §0.9/§4 leg 6):
// an oversized KV through the service handler makes split_into_payloads throw; Jazzy rclcpp
// does NOT catch user service-handler throws (audited: the only catch in service.hpp wraps
// the on-new-request middleware hook, any_service_callback.hpp has none), so it propagates
// through rclcpp::spin → std::terminate → SIGABRT: the node process DIES and the service
// stops answering. This is faithful to ROS 1 (roscpp does not catch them either) — Ⓥ2
// stands: no guard added; the hazard and its audit signature go to task-80. Pre-ruling
// reds kept as evidence: raw/15/17; child signature: build/e3_lib/bridge_logs/.
TEST(bridge_bringup_test, oversized_kv_handler_throw_aborts_node) {
    BridgeProc b;
    ASSERT_TRUE(b.start("oversize", {}));
    Probe p;
    ASSERT_TRUE(p.wait_service(30s));
    p.call({mk(0x0200, e3::SET, e3::BYTE, std::vector<uint8_t>(0x400, 0x00))}, 3s);
    // The measured consequence: the process aborts.
    int status = 0;
    ASSERT_TRUE(b.wait_exit(status, 10s)) << "child did not die — expectation moved again; re-measure";
    EXPECT_TRUE(WIFSIGNALED(status)) << "raw status " << status;
    if (WIFSIGNALED(status))
        EXPECT_EQ(WTERMSIG(status), SIGABRT) << "terminate must reach abort()";
    const std::string log = b.log();
    EXPECT_NE(log.find("terminate called after throwing an instance of 'std::invalid_argument'"),
              std::string::npos) << log;
    EXPECT_NE(log.find("Single KV wire size exceeds 0x3FF"), std::string::npos) << log;
    // Bounded, not forever: the service never answers again.
    auto res = p.call({}, 3s);
    EXPECT_EQ(res, nullptr) << "dead node answering is impossible; if it answers the hazard moved";
}

// Own-main pattern (comms_gates_pty_test, H5): pin the suite's own ROS_DOMAIN_ID at process
// start — before any rclcpp::init and before the forked node inherits it — init the default
// context once, tear down at the end. gtest's own main is not linked here.
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    ::setenv("ROS_DOMAIN_ID", std::to_string(kDomainId).c_str(), 1);  // before rclcpp::init
    rclcpp::init(argc, argv);
    const int rc = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return rc;
}
