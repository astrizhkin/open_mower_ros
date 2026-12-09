// radio_bridge_node — the E3KV bridge (ROS 2 / Jazzy port of the ROS 1 node).
//
// Ported at H6 (task-79, ladder hardware-ladder §5.H6) per the per-file table in
// team/epic/epic-1-ros2/h6-brief-2026-12-09.md §3. The port is mechanical and value-preserving:
// names, params, timers, ordering, log text and the wire semantics of the ROS 1 node
// (git <base>:src/lib/e3_lib/src/radio_bridge_node.cpp) are reproduced one-to-one.
//
// Wire names (the private-handle class, AGENTS.md root table): the ROS 1 node advertised
// everything on `pnh("~")` — the `/radio_bridge/…` prefix was a property of the NODE NAME, never
// a literal. The literals here stay RELATIVE (the branch ruling carried from H4: "literals in the
// node stay relative"); the crossing names are re-derived by the launch remaps of the re-added
// action in _gps.launch.py — three from the removed block plus the fourth,
// ("schedule_e3kv", "/radio_bridge/schedule_e3kv"), re-creating the service prefix the single
// in-tree consumer reads (xbot_monitoring.cpp create_client literal, brief §0.3, ruling Ⓥ1).
//
// Zero serial usage — the bridge has no port; framing and the device are `radio_node`'s (H4).
// No hwcomm hook this rung (brief §0.6).
//
// Hazards PRESERVED deliberately (brief §0.9 as amended, ruling Ⓥ2; task-71/78 class — recorded,
// not hot-fixed): e3::split_into_payloads throws std::invalid_argument for an oversized KV, called
// from the service handler and from the batch timer. MEASURED at H6 (lead ruling 2026-12-09, the
// amendment to §0.9's earlier "catch-and-print" carry — that sentence was false for BOTH eras):
// neither roscpp nor rclcpp catches a user service-handler throw; it propagates through spin to
// std::terminate → SIGABRT and the process dies. That death is the preserved behaviour — no
// guard, no try/catch redesign, no validation invented at the throw sites. Audit signature and
// the batch-timer same-class note: acceptance/H6/run.md deviation 4 + task-80's pile; the leg
// pinning it: bridge_bringup_test leg (6) (oversized_kv_handler_throw_aborts_node).
//
// Executor shape: ROS 1 used `ros::spin()` — single-threaded. Kept: `rclcpp::spin`, one thread.
// The two std::map buffers are unguarded BECAUSE callbacks are serialized; do not add threads.

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "e3_lib/e3parser.h"
#include "e3_lib/msg/e3_kv_input.hpp"
#include "e3_lib/srv/schedule_e3_kv.hpp"

namespace {

using e3_lib::msg::E3KVInput;
using e3_lib::srv::ScheduleE3KV;

bool is_immediate_key(uint16_t key) {
    return (key >= 0x0000 && key <= 0x03FF);
}

e3::E3KVEntry to_entry(const E3KVInput& kv) {
    e3::E3KVEntry e;
    e.key            = kv.key;
    e.cmd_type       = static_cast<e3::CmdType>(kv.cmd_type);
    e.data_unit      = static_cast<e3::DataUnit>(kv.data_unit);
    e.payload        = kv.payload;
    return e;
}

// File-static handles assigned in main() before spin (the H4 `g_serial` lifetime lesson:
// ownership bound before callbacks run).
rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr g_tx_e3_payload_pub;
rclcpp::Publisher<E3KVInput>::SharedPtr                      g_rx_e3kv_pub;
rclcpp::Node::SharedPtr                                      gnode;   // clock + logger owner

struct BufferedEntry {
    e3::E3KVEntry entry;
    rclcpp::Time last_updated;
    rclcpp::Time last_sent;
    uint8_t retransmit_count;
};

std::map<uint16_t, BufferedEntry>  batch_buffer;
std::map<uint16_t, BufferedEntry>  immediate_pending;

double g_batch_interval  = 20.0;
double g_retry_interval  = 5.0;
int g_max_retries        = 6;
int g_batch_max          = 100;

// rclcpp::Time default-constructs INVALID (ROS 1 `ros::Time()` was the zero sentinel). The
// arithmetic sites below compare against the epoch, so pin the sentinel to the epoch like ROS 1.
rclcpp::Time epoch_time() { return rclcpp::Time(0, 0, RCL_ROS_TIME); }

// ── Flush helpers ───────────────────────────────────────────────────────────

void send_payload(const std::vector<uint8_t>& payload_bytes) {
    // Send raw KV bytes to tx_e3_payload — radio_node builds the E3 frame (H4)
    std_msgs::msg::UInt8MultiArray msg;
    msg.data = payload_bytes;
    g_tx_e3_payload_pub->publish(msg);
}

void flush_immediate(const std::vector<E3KVInput>& kvs) {
    if (kvs.empty()) return;

    // Build entries and split into packets that fit 0x3FF payload limit
    std::vector<e3::E3KVEntry> entries;
    entries.reserve(kvs.size());
    for (const auto& kv : kvs)
        entries.push_back(to_entry(kv));

    auto payloads = e3::split_into_payloads(entries);   // throw hazard preserved (§0.9)

    auto now = gnode->get_clock()->now();
    for (const auto& kv : kvs) {
        auto it = immediate_pending.find(kv.key);
        if (it != immediate_pending.end()) {
            it->second.entry.payload = kv.payload;
            it->second.last_sent     = now;
            it->second.retransmit_count++;
        } else {
            e3::E3KVEntry e = to_entry(kv);
            immediate_pending[kv.key] = {
                e, now, now, 1
            };
        }
    }

    // Send each packet as raw KV bytes (radio_node builds E3 frame)
    for (size_t i = 0; i < payloads.size(); i++) {
        send_payload(payloads[i]);
    }

    RCLCPP_INFO(gnode->get_logger(), "[e3_bridge] Send immediate: %zu keys in %zu packet(s)",
                kvs.size(), payloads.size());
}

void queue_batch(const E3KVInput& kv) {
    auto now = gnode->get_clock()->now();
    e3::E3KVEntry e = to_entry(kv);
    batch_buffer[kv.key] = {
        e, now, epoch_time(), 0
    };
    RCLCPP_DEBUG(gnode->get_logger(), "[e3_bridge] Batch queued: key=0x%04X range=%s",
                 kv.key, e3::key_range_name(kv.key).c_str());
}

void flush_batch() {
    if (batch_buffer.empty()) return;

    if (static_cast<int>(batch_buffer.size()) > g_batch_max) {
        RCLCPP_WARN(gnode->get_logger(),
                    "[e3_bridge] batch buffer has %zu entries (threshold: %d), dropping oldest",
                    batch_buffer.size(), g_batch_max);
        // The map is key-ordered; erase() from begin() drops the LOWEST keys — the log's
        // "oldest" is key-order, and log text + drop order stay together (brief §2.2).
        int to_drop = static_cast<int>(batch_buffer.size()) - g_batch_max;
        auto drop_it = batch_buffer.begin();
        std::advance(drop_it, to_drop);
        batch_buffer.erase(batch_buffer.begin(), drop_it);
    }

    // Build entries from buffer
    std::vector<e3::E3KVEntry> entries;
    entries.reserve(batch_buffer.size());
    for (const auto& [key, be] : batch_buffer) {
        entries.push_back(be.entry);
    }

    // Split into packets that fit 0x3FF payload limit
    auto payloads = e3::split_into_payloads(entries);   // throw hazard preserved (§0.9)

    for (size_t i = 0; i < payloads.size(); i++) {
        send_payload(payloads[i]);
    }

    RCLCPP_INFO(gnode->get_logger(), "[e3_bridge] Batch flush: %zu keys in %zu packet(s)",
                entries.size(), payloads.size());
    batch_buffer.clear();
}

void retry_immediate() {
    auto now = gnode->get_clock()->now();

    // Collect all entries due for retry or expiration
    std::vector<E3KVInput> retry_kvs;
    auto it = immediate_pending.begin();
    while (it != immediate_pending.end()) {
        double elapsed = (now - it->second.last_sent).seconds();
        if (elapsed >= g_retry_interval && it->second.retransmit_count < g_max_retries) {
            E3KVInput kv;
            kv.key            = it->second.entry.key;
            kv.cmd_type       = static_cast<uint8_t>(it->second.entry.cmd_type);
            kv.data_unit      = static_cast<uint8_t>(it->second.entry.data_unit);
            kv.payload        = it->second.entry.payload;
            retry_kvs.push_back(kv);
            it++;
        } else if (it->second.retransmit_count >= g_max_retries) {
            RCLCPP_ERROR(gnode->get_logger(),
                         "[e3_bridge] ERROR: max retries (%d) exceeded for key=0x%04X",
                         g_max_retries, it->second.entry.key);
            it = immediate_pending.erase(it);
        } else {
            it++;
        }
    }

    if (retry_kvs.empty()) return;

    // Log before flush (flush updates last_sent)
    for (const auto& kv : retry_kvs) {
        auto rit = immediate_pending.find(kv.key);
        if (rit != immediate_pending.end()) {
            double elapsed = (now - rit->second.last_sent).seconds();
            RCLCPP_WARN(gnode->get_logger(),
                        "[e3_bridge] Retry #%u for key=0x%04X (no ACK after %.1fs)",
                        static_cast<unsigned>(rit->second.retransmit_count),
                        rit->second.entry.key, elapsed);
        }
    }

    // Flush all retries together as batched packets
    flush_immediate(retry_kvs);
}

// ── Service handler ─────────────────────────────────────────────────────────
// ROS 1 `return true` mapped onto "always respond" (brief §0.8): rclcpp service callbacks
// always answer; the success/message semantics are byte-for-byte the ROS 1 values, including
// the empty-request refusal while the ROS 1 callback still returned true.

void schedule_e3kv(const std::shared_ptr<ScheduleE3KV::Request> req,
                   std::shared_ptr<ScheduleE3KV::Response> res) {
    if (req->kvs.empty()) {
        res->success = false;
        res->message = "empty request";
        return;
    }

    // Separate immediate and batch keys
    std::vector<E3KVInput> immediate_kvs;
    size_t batched = 0;
    for (const auto& kv : req->kvs) {
        if (is_immediate_key(kv.key)) {
            immediate_kvs.push_back(kv);
        } else {
            queue_batch(kv);
            batched++;
        }
    }

    // Flush all immediate KVs together in one (or more if overflow) packet(s)
    if (!immediate_kvs.empty())
        flush_immediate(immediate_kvs);

    res->success = true;
    res->message = std::to_string(immediate_kvs.size()) + " immediate, " + std::to_string(batched) + " batched";
}

// ── Callbacks ───────────────────────────────────────────────────────────────

// SharedPtr BY VALUE — the spelling H4 measured as the one rclcpp accepts
// (radio_node.cpp on_serial_write/on_tx_e3_payload).
void rx_e3_payload(std_msgs::msg::UInt8MultiArray::SharedPtr msg) {
    if (msg->data.empty()) return;

    auto entries = e3::parse_e3_payload(msg->data.data(), msg->data.size());
    if (entries.empty()) return;

    // Collect ACK responses for immediate keys
    std::vector<e3::E3KVEntry> ack_entries;

    for (const auto& entry : entries) {
        // Handle ACK/NACK from our own outgoing messages
        if (entry.cmd_type == e3::ACK || entry.cmd_type == e3::NACK) {
            auto it = immediate_pending.find(entry.key);
            if (it != immediate_pending.end()) {
                double pending = (gnode->get_clock()->now() - it->second.last_sent).seconds();
                RCLCPP_INFO(gnode->get_logger(),
                            "[e3_bridge] %s received: key=0x%04X (pending %.1fs)",
                            e3::cmd_type_name(entry.cmd_type).c_str(), entry.key, pending);
                immediate_pending.erase(it);
            } else {
                RCLCPP_WARN(gnode->get_logger(), "[e3_bridge] %s for unknown key=0x%04X",
                            e3::cmd_type_name(entry.cmd_type).c_str(), entry.key);
            }
            continue;
        }

        // ACK immediate keys back to sender
        if (is_immediate_key(entry.key)) {
            e3::E3KVEntry ack;
            ack.key = entry.key;
            ack.cmd_type = e3::ACK;
            ack.data_unit = entry.data_unit;
            ack_entries.push_back(ack);
        }

        // Forward to rx_e3kv
        E3KVInput kv_msg;
        kv_msg.key = entry.key;
        kv_msg.cmd_type = static_cast<uint8_t>(entry.cmd_type);
        kv_msg.data_unit = static_cast<uint8_t>(entry.data_unit);
        kv_msg.payload = entry.payload;
        g_rx_e3kv_pub->publish(kv_msg);
    }

    // Send ACK responses
    if (!ack_entries.empty()) {
        auto payloads = e3::split_into_payloads(ack_entries);
        for (const auto& payload : payloads) {
            send_payload(payload);
        }
        RCLCPP_INFO(gnode->get_logger(), "[e3_bridge] ACK sent: %zu keys", ack_entries.size());
    }
}

void on_batch_timer() {
    flush_batch();
}

void on_retry_timer() {
    retry_immediate();
}

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    // Node name `radio_bridge` — the ROS 1 prefix `/radio_bridge/` for the crossing names is
    // re-created by the launch remaps (Ⓥ1), not by a namespace here; a namespace would change
    // every endpoint name at once (brief §0.3 rejects the alternatives).
    gnode = std::make_shared<rclcpp::Node>("radio_bridge");

    // Params: typed declares, value-preserving defaults (the ROS 1 pnh.param reads, brief §2.3);
    // declare, then read back — the brief's prescribed spelling (§3 table row 3).
    // No param file is passed by launch — the ROS 1 action passed none (remaps only).
    gnode->declare_parameter<double>("batch_interval", 20.0);
    gnode->declare_parameter<double>("retry_interval", 5.0);
    gnode->declare_parameter<int>("max_retries", 6);
    gnode->declare_parameter<int>("batch_max_entries", 100);
    g_batch_interval = gnode->get_parameter("batch_interval").as_double();
    g_retry_interval = gnode->get_parameter("retry_interval").as_double();
    g_max_retries    = gnode->get_parameter("max_retries").as_int();
    g_batch_max      = gnode->get_parameter("batch_max_entries").as_int();

    // Relative literals (the ~-handle class; the wire prefix comes from the launch remaps).
    // QoS 10 — the ROS 1 queue sizes, one-to-one.
    g_tx_e3_payload_pub = gnode->create_publisher<std_msgs::msg::UInt8MultiArray>("tx_e3_payload", 10);
    g_rx_e3kv_pub       = gnode->create_publisher<e3_lib::msg::E3KVInput>("rx_e3kv", 10);

    auto schedule_srv = gnode->create_service<e3_lib::srv::ScheduleE3KV>("schedule_e3kv", schedule_e3kv);
    auto rx_e3_payload_sub = gnode->create_subscription<std_msgs::msg::UInt8MultiArray>(
        "rx_e3_payload", 10, rx_e3_payload);

    // Node clock timers (ROS 1 ros::Timer followed the time source; use_sim_time applies the
    // same way — no wall timers).
    // Jazzy create_timer takes a std::chrono::duration (measured: an rclcpp::Duration argument
    // fails template deduction at node.hpp:255 — compile error, raw/12). duration<double> then
    // cast preserves the ROS 1 ros::Duration(double) period semantics.
    auto batch_timer = gnode->create_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(g_batch_interval)),
        on_batch_timer);
    auto retry_timer = gnode->create_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(g_retry_interval)),
        on_retry_timer);

    (void)schedule_srv; (void)rx_e3_payload_sub;   // handles live for the process, like ROS 1

    RCLCPP_INFO(gnode->get_logger(), "[e3_bridge] Started: batch=%.0fs retry=%.0fs max_retries=%d",
                g_batch_interval, g_retry_interval, g_max_retries);

    rclcpp::spin(gnode);   // single-threaded, the ros::spin equivalent
    rclcpp::shutdown();
    return 0;
}
