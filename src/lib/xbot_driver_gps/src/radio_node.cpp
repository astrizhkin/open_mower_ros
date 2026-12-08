// ROS 2 (rclcpp) port — hardware-ladder step H4, h4-brief §3. Radio (E22/E3) serial node.
//
// Design §4 site 4: the file-static handle that was `static serial::Serial          g_serial;`
// (multi-space, :48 at the pre-port tip) becomes the seam handle below — a `unique_ptr`
// owning an `hwcomm_proxy::ISerialPort`, bound in main BEFORE the rx/tx threads start
// (the brief's note: a reference member cannot bind a factory choice, a static unique_ptr
// can). Record mode is armed ONCE in main from the cached `hwcomm_publish` bool (design
// §0 item 2); the threads never read any switch.
//
// Wire names: every pub/sub here sat on the ROS 1 private handle `pnh("~")` — the
// `/xbot_radio/` prefix was a property of the node name, never a literal (AGENTS.md
// private-handle case). The literals stay relative; `_gps.launch.py` carries per-node
// remaps onto the pinned wire names — the consumer literals already expect them
// (mower_logic monitoring.cpp:699 subscribes the relative `xbot_radio/rssi`;
// `_gps.launch.py:80` remaps the driver's `rtcm` sub to `/xbot_radio/rtcm`).
//
// Param names and defaults are the pre-port `pnh.param` block verbatim, INCLUDING the
// upstream typo `rx_noactivity_timout_ms` — the deployment yaml may carry that spelling.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rtcm_msgs/msg/message.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <hwcomm_proxy/i_serial_port.h>
#include <hwcomm_proxy/proxy_serial.h>

#include "e3_lib/e3parser.h"
#include "radio/rtcmparser.h"

// ── Constants ──────────────────────────────────────────────────────────────
static constexpr size_t  READ_CHUNK      = 512;   ///< bytes per seam read call
static constexpr int     READ_TIMEOUT_MS = 100;   ///< serial read timeout (ms)
static constexpr int     RECONNECT_DELAY_S = 1;   ///< pause between reconnect attempts

static rclcpp::Node::SharedPtr gnode;


// RSSI query command: C0 C1 C2 C3 + start_addr(0x00) + read_length(0x02)
// reads two registers: 0x00 = ambient noise RSSI, 0x01 = last-packet RSSI
//static constexpr uint8_t RSSI_CMD[] = { 0xC0, 0xC1, 0xC2, 0xC3, 0x00, 0x02 };
static std::vector<uint8_t> RSSI_CMD_VEC = { 0xC0, 0xC1, 0xC2, 0xC3, 0x00, 0x02 };

// Response preamble from the radio for register-read replies
static constexpr uint8_t RSSI_RESPONSE_PREAMBLE = 0xC1;

// dBm conversion per spec: dBm = -(256 - RSSI)
static inline int rssi_to_dbm(uint8_t rssi) { return -(256 - static_cast<int>(rssi)); }

static double g_rssi_period;
// Wall stamps kept as raw nanoseconds: all duration arithmetic below is integer math,
// which removes every rclcpp Time/Duration clock-type trap (the ROS 1 code used
// ros::Time, i.e. wall time here — unchanged semantics).
static int64_t g_rssi_sent_at_ns { 0 };          // written/read on main thread only

static uint32_t g_rx_noactivity_timout_ms;
static uint32_t g_rx_tx_delay_ms;
static uint32_t g_tx_window_ms;
static uint32_t g_tx_air_baudrate;

// ── Globals (node-scoped) ──────────────────────────────────────────────────
static rclcpp::Publisher<rtcm_msgs::msg::Message>::SharedPtr        g_rtcm_pub;
static rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr g_e3_payload_pub;
static rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr         g_rssi_pub;

// Release the rclcpp objects the context owns before the context is finalized. The node is a
// file-scope shared_ptr (the shape this file came with); left alive past rclcpp::shutdown(), it
// is destroyed during static destruction and its destructor throws std::system_error("Invalid
// argument") — a throw from a destructor is std::terminate, so the named refusal's preserved
// rc 1 arrived as SIGABRT (rc 134). Measured both ways at this tip:
// acceptance/H4/raw/08 (probe E rc 134 / probe F, identical plus the reset, rc 2).
void releaseNodeAndEndpoints() {
  g_rtcm_pub.reset();
  g_e3_payload_pub.reset();
  g_rssi_pub.reset();
  gnode.reset();
}

// Design §4 site 4. Pre-port form: `static serial::Serial          g_serial;` (:48,
// multi-space). The seam type carries the optional tap; the vendored library stays
// byte-identical behind ProxySerial (H0 blob gate, design §0 item 12).
static std::unique_ptr<hwcomm_proxy::ISerialPort> g_port;
static std::atomic<bool>       g_stopped { false };

// TX queue
struct TxPacket {
    std::vector<uint8_t> data;
    enum Mode { RSSI, E3 } mode;
    // RSSI = raw E22 radio commands, transmit immediately (no RX quiet wait)
    // E3   = E3 frames, TX window depends on rtr_mode
};

static std::list<TxPacket>                g_tx_packet_buf;
static std::mutex                         g_tx_mutex;
static std::condition_variable            g_tx_cv;

// E3 sender ID (derived from the robot_id param, itself from ROBOT_ID — see main)
static uint16_t g_e3_sender_id { 0 };

// RTR window — g_rtr_window_open_at_ns set by on_packet when RTR (key 0x0900) received
static int64_t              g_rtr_window_open_at_ns { 0 };
static bool                 g_rtr_mode { true };  // configurable via param

// ── Forward declarations ───────────────────────────────────────────────────
void rx_thread_fn(const std::string& port, uint32_t baudrate);
void tx_thread_fn();
void on_serial_write(std_msgs::msg::UInt8MultiArray::SharedPtr msg);
void on_tx_e3_payload(std_msgs::msg::UInt8MultiArray::SharedPtr msg);
void on_packet(uint8_t preamble, const uint8_t* frame, size_t length, uint16_t msg_type);
void scheduleRSSI();

RTCMParser parser;

static size_t tx_buf_size() {
  size_t buf_size = 0;
  for(auto &p : g_tx_packet_buf) {
    buf_size += p.data.size();
  }
  return buf_size;
}

// ── TX helper — enqueue bytes and wake tx_thread ───────────────────────────
static void enqueue_tx(const std::vector<uint8_t> packet, TxPacket::Mode mode = TxPacket::E3)
{
  {
    std::lock_guard<std::mutex> lk(g_tx_mutex);
    if (mode == TxPacket::RSSI)
      g_tx_packet_buf.push_front({ std::move(packet), mode });
    else
      g_tx_packet_buf.push_back({ std::move(packet), mode });
    size_t buf_size = tx_buf_size();
    if (buf_size > 1000) {
      RCLCPP_WARN_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 5000,
                           "[radio] TX buffer overflow (size=%zu), dropping oldest packet", buf_size);
      g_tx_packet_buf.pop_front();
    }
  }
  g_tx_cv.notify_one();
}

static void enqueue_tx(const uint8_t* data, size_t len, TxPacket::Mode mode = TxPacket::E3) {
    std::vector<uint8_t> packet(data, data + len);
    enqueue_tx(packet, mode);
}

// ── E3 frame builder — wraps payload with preamble/length/sender/CRC ──────
static void enqueue_e3_frame(const uint8_t* payload, size_t payload_len) {
  std::vector<uint8_t> kv_bytes(payload, payload + payload_len);

  std::vector<uint8_t> raw;
  raw.push_back(0xE3);
  uint16_t total_len = static_cast<uint16_t>(kv_bytes.size());
  raw.push_back((total_len >> 8) & 0xFF);
  raw.push_back(total_len & 0xFF);
  raw.push_back((g_e3_sender_id >> 8) & 0xFF);
  raw.push_back(g_e3_sender_id & 0xFF);
  raw.insert(raw.end(), kv_bytes.begin(), kv_bytes.end());

  uint32_t crc = e3::crc24q(raw.data(), raw.size());
  raw.push_back((crc >> 16) & 0xFF);
  raw.push_back((crc >> 8) & 0xFF);
  raw.push_back((crc & 0xFF));

  enqueue_tx(raw.data(), raw.size(), TxPacket::E3);
}

// ── Packet callback (called from rx_thread) ────────────────────────────────
void on_packet(uint8_t preamble, const uint8_t* frame, size_t length, uint16_t msg_type) {
  if (preamble == RSSI_RESPONSE_PREAMBLE) {
    parser.await_e22_rssi(false);
    if(length!=5) {
      RCLCPP_WARN(gnode->get_logger(), "[radio] Got RSSI packet len=%zu, expected 5", length);
      return;
    }
    const uint8_t addr     = frame[1];   // expect 0x00
    const uint8_t data_len = frame[2];   // expect 0x02

    if (addr != 0x00 || data_len !=0x02) {
      RCLCPP_WARN(gnode->get_logger(), "[radio] Unexpected RSSI response addr=0x%02X read_len=%u", addr, data_len);
      return;
    }

    const int ambient_dbm     = rssi_to_dbm(frame[3]);  // reg 0x00
    const int last_packet_dbm = rssi_to_dbm(frame[4]);  // reg 0x01
    //absolute minimum for signal -131dBm (E22-Txxx22S)
    //strength = last_packet_dbm + 131;

    RCLCPP_INFO(gnode->get_logger(), "[radio] RSSI ambient: %d dBm, last packet: %d dBm, RTCM3/CMD invalid: %d, valid: %d", ambient_dbm, last_packet_dbm,parser.invalid_count(),parser.valid_count());

    if (g_rssi_pub->get_subscription_count() > 0) {
      std_msgs::msg::Float32 msg;
      msg.data = static_cast<float>(last_packet_dbm);
      g_rssi_pub->publish(msg);
    }
    return;
  }
  if (preamble == 0xD3) {
    // Standard RTCM3 — publish as rtcm_msgs/Message
    rtcm_msgs::msg::Message msg;
    msg.header.stamp = gnode->get_clock()->now();
    msg.header.frame_id = std::to_string(msg_type);
    msg.message.assign(frame, frame + length);
    g_rtcm_pub->publish(msg);
    scheduleRSSI();
    return;
  }
  if (preamble == 0xE3) {
    if (length >= 8) {
      uint16_t sender_id = (uint16_t(frame[3]) << 8) | frame[4];
      uint16_t total_len = (uint16_t(frame[1]) << 8) | frame[2];
      uint16_t first_key = (uint16_t(frame[5]) << 8) | frame[6];
      uint8_t cmd_type = (frame[7] >> 6) & 0x03;

      // Any non-ACK E3 from base station opens TX window for robot response.
      if (g_rtr_mode && cmd_type != 2 && cmd_type != 3) {
        g_rtr_window_open_at_ns = gnode->get_clock()->now().nanoseconds();
        RCLCPP_INFO(gnode->get_logger(), "[radio] E3 RX first_key=0x%04X cmd=%s sender=0x%04X plen=%u -> RTR window open",
                 first_key, cmd_type == 0 ? "SET" : cmd_type == 1 ? "GET" : "UNK",
                 sender_id, total_len);
        g_tx_cv.notify_all();
      } else {
        RCLCPP_INFO(gnode->get_logger(), "[radio] E3 RX first_key=0x%04X cmd=%s sender=0x%04X plen=%u",
                 first_key, cmd_type == 2 ? "ACK" : cmd_type == 3 ? "NACK" : "UNK",
                 sender_id, total_len);
      }

      std_msgs::msg::UInt8MultiArray msg;
      msg.data.assign(frame + 5, frame + 5 + total_len);
      g_e3_payload_pub->publish(msg);
    }
    scheduleRSSI();
    return;
  }
}

void scheduleRSSI() {
  int64_t now_ns = gnode->get_clock()->now().nanoseconds();
  // The pre-port guard was `(now - g_rssi_sent_at).toSec() < g_rssi_period` with a
  // default-constructed (zero) `g_rssi_sent_at`: on wall time that difference is huge,
  // so the first packet always polls. Same behaviour, spelled out with the zero test.
  if (g_rssi_sent_at_ns != 0 && static_cast<double>(now_ns - g_rssi_sent_at_ns) / 1e9 < g_rssi_period) {
    return;
  }

  if(parser.is_await_e22_rssi()){
    RCLCPP_WARN(gnode->get_logger(), "[radio] RSSI response timeout (sent %.2f s ago)",
             static_cast<double>(gnode->get_clock()->now().nanoseconds() - g_rssi_sent_at_ns) / 1e9);
  }

  g_rssi_sent_at_ns = now_ns;
  enqueue_tx(RSSI_CMD_VEC, TxPacket::RSSI);
}

// ── RX thread ──────────────────────────────────────────────────────────────
void rx_thread_fn(const std::string& port, uint32_t baudrate) {

  while (!g_stopped) {
    // ── (Re)connect ─────────────────────────────────────────────────────
    if (!g_port->isOpen()) {
      RCLCPP_INFO(gnode->get_logger(), "[radio] Opening serial port %s @ %u baud", port.c_str(), baudrate);
      try {
        // Exact pre-port reconnect-call order (brief §3.1 discipline):
        // setPort -> setBaudrate -> setTimeout -> open; lvalue `to` idiom preserved (C10).
        g_port->setPort(port);
        g_port->setBaudrate(baudrate);
        auto to = serial::Timeout::simpleTimeout(READ_TIMEOUT_MS);
        g_port->setTimeout(to);
        g_port->open();
        RCLCPP_INFO(gnode->get_logger(), "[radio] Serial port opened successfully");

        // Unblock TX thread so it can start writing if queued data exists
        g_tx_cv.notify_all();
      }
      catch (const std::exception& e) {
        RCLCPP_WARN(gnode->get_logger(), "[radio] Failed to open serial port: %s — retrying in %ds", e.what(), RECONNECT_DELAY_S);
        std::this_thread::sleep_for(std::chrono::seconds(RECONNECT_DELAY_S));
        continue;
      }
    }

    // ── Read ────────────────────────────────────────────────────────────
    try {
      auto arrived = g_port->read(READ_CHUNK);
      size_t n = arrived.size();
      if (n > 0) {
        parser.feed(arrived.data(), n);
      }
      // n == 0 is a normal read timeout — loop and try again
    } catch (const std::exception& e) {
      RCLCPP_WARN(gnode->get_logger(), "[radio] Serial read error: %s — closing port, will reconnect", e.what());
      try { g_port->close(); } catch (...) {}
      parser.await_e22_rssi(false);   // cancel any pending RSSI wait on disconnect
    }
  }

  // Shutdown: close the port cleanly
  if (g_port->isOpen()) {
    try { g_port->close(); } catch (...) {}
  }
}

// ── TX thread ──────────────────────────────────────────────────────────────
static bool wait_for_rx_quiet() {
  uint32_t wait_time = 2000;
  while (!g_stopped &&
    !(
      parser.in_idle_ms() > g_rx_noactivity_timout_ms
      || (parser.in_idle_ms() > g_rx_tx_delay_ms && parser.in_idle_ms() < (g_rx_tx_delay_ms + g_tx_window_ms))
    )
    && wait_time > 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    wait_time -= 5;
  }
  if (parser.in_idle_ms() < g_rx_tx_delay_ms) {
    RCLCPP_WARN(gnode->get_logger(), "[radio] TX: RX channel still busy after 2000ms");
  }
  return true;
}

static bool is_rtr_window() {
  // RTR window: g_tx_window_ms after last E3 RX or E3 TX
  if (g_rtr_window_open_at_ns != 0) {
    double elapsed = static_cast<double>(gnode->get_clock()->now().nanoseconds() - g_rtr_window_open_at_ns) / 1e6;
    if (elapsed < g_tx_window_ms)
      return true;
  }

  // Fallback: RX idle for full timeout
  if (parser.in_idle_ms() > g_rx_noactivity_timout_ms)
    return true;

  return false;
}

void tx_thread_fn() {
  while (!g_stopped) {
    std::unique_lock<std::mutex> lk(g_tx_mutex);

    // Block until data is queued or we are asked to stop
    g_tx_cv.wait_for(lk, std::chrono::seconds(1),
                     [] { return !g_tx_packet_buf.empty() || g_stopped.load(); });

    if (g_tx_packet_buf.empty()) continue;

    if (!g_port->isOpen()) {
      RCLCPP_WARN_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 5000, "[radio] TX: serial port not open, dropping %zu packets", g_tx_packet_buf.size());
      g_tx_packet_buf.clear();
      continue;
    }

    // ── Peek: if front is E3 and RTR mode is on, check if TX window is ready
    // If not, go back to waiting so RSSI packets can arrive and be processed.
    if (g_rtr_mode && g_tx_packet_buf.front().mode == TxPacket::E3) {
      bool rtr_ready = is_rtr_window();
      if (!rtr_ready) {
        RCLCPP_DEBUG(gnode->get_logger(), "[radio] TX: E3 waiting for RTR window, sleeping until new packet or RTR");
        g_tx_cv.wait_for(lk, std::chrono::milliseconds(500));
        continue;
      }
    }

    // Take first packet and release the lock before the (potentially blocking) write
    TxPacket pkt = std::move(g_tx_packet_buf.front());
    g_tx_packet_buf.pop_front();
    lk.unlock();

    // ── Wait for TX window based on packet mode ────────────────────────
    int64_t wait_start_ns = gnode->get_clock()->now().nanoseconds();

    switch (pkt.mode) {
      case TxPacket::RSSI:
        // RSSI queries wait for RX quiet before transmitting
        wait_for_rx_quiet();
        break;

      case TxPacket::E3:
        if (g_rtr_mode) {
          uint32_t wait_time = 2000;
          while (!g_stopped && wait_time > 0) {
            if(is_rtr_window()){
              break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            wait_time -= 5;
          }
        } else {
          wait_for_rx_quiet();
        }
        break;
    }

    // set await rssi right before serial write
    if (pkt.mode == TxPacket::RSSI) {
      parser.await_e22_rssi(true);
    }

    // Debug: hex dump
    {
        std::string hex;
        for (uint8_t b : pkt.data) {
            char hb[4];
            snprintf(hb, sizeof(hb), "%02X ", b);
            hex += hb;
        }
        const char* mode_str[] = { "RSSI", "E3" };
        RCLCPP_INFO(gnode->get_logger(), "[radio] wait %dms, TX[%s]: %s (%zu bytes)",
                 (int)((gnode->get_clock()->now().nanoseconds() - wait_start_ns) / 1000000LL),
                 mode_str[static_cast<int>(pkt.mode)], hex.c_str(), pkt.data.size());
    }

    try {
      size_t written = g_port->write(pkt.data);
      if (written != pkt.data.size()) {
        RCLCPP_WARN(gnode->get_logger(), "[radio] TX: partial write - %zu of %zu bytes sent", written, pkt.data.size());
        // Re-queue the unsent tail
        TxPacket unsent;
        unsent.mode = pkt.mode;
        unsent.data.assign(pkt.data.begin() + written, pkt.data.end());

        std::lock_guard<std::mutex> lk2(g_tx_mutex);
        g_tx_packet_buf.insert(g_tx_packet_buf.begin(), std::move(unsent));
      } else {
        // wait to flush the packet
        uint32_t wait_flush = written * 8 * 1000 / g_tx_air_baudrate;
        std::this_thread::sleep_for(std::chrono::milliseconds(wait_flush));

        // Extend RTR window on successful E3 TX
        if (pkt.mode == TxPacket::E3) {
          g_rtr_window_open_at_ns = gnode->get_clock()->now().nanoseconds();
          g_tx_cv.notify_all();
        }
      }
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(gnode->get_logger(), "[radio] TX write error: %s", e.what());
    }
  }
}

// ── ROS subscriber callback — enqueue raw bytes for TX ─────────────────────
// (signatures match the forward declarations exactly — and rclcpp's accepted callback
// variants take the SharedPtr BY VALUE, so that is the spelling both ends keep)
void on_serial_write(std_msgs::msg::UInt8MultiArray::SharedPtr msg) {
  if (msg->data.empty()) return;
  enqueue_tx(msg->data.data(), msg->data.size());
}

// ── ROS subscriber callback — build E3 frame from payload and enqueue ──────
void on_tx_e3_payload(std_msgs::msg::UInt8MultiArray::SharedPtr msg) {
  if (msg->data.empty()) return;
  enqueue_e3_frame(msg->data.data(), msg->data.size());
}

namespace {
    // H2 precedent (vesc_driver.cpp:55-61) — typed declare without a value.
    void declareIfUnset(rclcpp::Node &node, const char *name, rclcpp::ParameterType type) {
        if (!node.has_parameter(name)) {
            node.declare_parameter(name, type);
        }
    }
}  // namespace

// ── main ───────────────────────────────────────────────────────────────────
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  gnode = std::make_shared<rclcpp::Node>("rtcm_serial_node");

  // ── Parameters ──────────────────────────────────────────────────────────
  // Same names, types and defaults as the pre-port `pnh.param` block, typo included.
  gnode->declare_parameter("serial_port", std::string(""));
  gnode->declare_parameter("baudrate", 115200);
  gnode->declare_parameter("rssi_poll_period", 5.0);           // seconds
  gnode->declare_parameter("rx_noactivity_timout_ms", 2000);   // milliseconds
  //safe margin for 128 bytes packet = 75ms
  //safe margin for 240 bytes packet = 125ms
  gnode->declare_parameter("rx_tx_delay_ms", 25);              // milliseconds
  gnode->declare_parameter("tx_window_ms", 100);               // milliseconds
  gnode->declare_parameter("tx_air_baudrate", 19200);
  gnode->declare_parameter("rtr_mode", true);
  gnode->declare_parameter("robot_id", std::string());

  const std::string port     = gnode->get_parameter("serial_port").as_string();
  const uint32_t    baudrate = static_cast<uint32_t>(gnode->get_parameter("baudrate").as_int());
  g_rssi_period = gnode->get_parameter("rssi_poll_period").as_double();

  g_rx_noactivity_timout_ms = static_cast<uint32_t>(gnode->get_parameter("rx_noactivity_timout_ms").as_int());
  g_rx_tx_delay_ms = static_cast<uint32_t>(gnode->get_parameter("rx_tx_delay_ms").as_int());
  g_tx_window_ms = static_cast<uint32_t>(gnode->get_parameter("tx_window_ms").as_int());
  g_tx_air_baudrate = static_cast<uint32_t>(gnode->get_parameter("tx_air_baudrate").as_int());
  g_rtr_mode = gnode->get_parameter("rtr_mode").as_bool();

  parser.init({0xD3, 0xE3}, on_packet);

  if (port.empty() || baudrate == 0) {
    // C11 named refusal preserved verbatim (radio_node.cpp:449-452 at the pre-port tip):
    // named FATAL + return 1. No parameter throw escapes main; respawn=True stays.
    RCLCPP_FATAL(gnode->get_logger(), "[radio] serial_port and baudrate must be set");
    releaseNodeAndEndpoints();
    rclcpp::shutdown();
    return 1;
  }

  // The seam, bound ONCE before the threads start (design §4 site 4 + §0 item 2): the
  // record gate is read into a plain bool exactly like H2 site 1 (vesc_driver.cpp:65-84);
  // the threads never re-read it. ProxySerial owns the vendored serial::Serial by value.
  declareIfUnset(*gnode, "hwcomm_publish", rclcpp::ParameterType::PARAMETER_BOOL);
  declareIfUnset(*gnode, "hwcomm_topic", rclcpp::ParameterType::PARAMETER_STRING);
  bool record = false;
  gnode->get_parameter("hwcomm_publish", record);   // unset leaves false — OFF unless set
  std::string topic(hwcomm_proxy::kSerialTrafficTopic);
  gnode->get_parameter("hwcomm_topic", topic);
  g_port = std::make_unique<hwcomm_proxy::ProxySerial>(gnode.get(), port, record, topic);

  // Derive E3 sender ID from robot_id param (first 4 hex chars of /etc/machine-id)
  {
    std::string robot_id = gnode->get_parameter("robot_id").as_string();
    if (robot_id.size() >= 4) {
      uint16_t sid;
      if (sscanf(robot_id.c_str(), "%04hx", &sid) == 1) {
        g_e3_sender_id = sid;
      } else {
        g_e3_sender_id = 0x0001;
        RCLCPP_WARN(gnode->get_logger(), "[radio] Invalid robot_id '%s', defaulting E3 sender_id=0x0001", robot_id.c_str());
      }
    } else {
      g_e3_sender_id = 0x0001;
      RCLCPP_WARN(gnode->get_logger(), "[radio] robot_id not set, defaulting E3 sender_id=0x0001");
    }
  }

  // ── Publishers / subscribers (relative names; launch remaps carry /xbot_radio/*) ─
  g_rtcm_pub       = gnode->create_publisher<rtcm_msgs::msg::Message>("rtcm", 10);
  g_e3_payload_pub = gnode->create_publisher<std_msgs::msg::UInt8MultiArray>("rx_e3_payload", 10);
  g_rssi_pub       = gnode->create_publisher<std_msgs::msg::Float32>("rssi", 10);

  // `ros::TransportHints().tcpNoDelay(true)` has no ROS 2 equivalent and no QoS semantic
  // the seam depends on — dropped, same reasoning as the driver main.
  auto write_sub = gnode->create_subscription<std_msgs::msg::UInt8MultiArray>(
      "radio_write", 10, on_serial_write);

  auto e3_payload_sub = gnode->create_subscription<std_msgs::msg::UInt8MultiArray>(
      "tx_e3_payload", 10, on_tx_e3_payload);

  // ── Start background threads ─────────────────────────────────────────────
  std::thread rx_thread(rx_thread_fn, port, baudrate);
  std::thread tx_thread(tx_thread_fn);

  RCLCPP_INFO(gnode->get_logger(), "[radio] Started: port=%s baudrate=%u e3_sender=0x%04X rssi_poll=%.1fs rx_tx_delay=%u tx_window=%u air_baudrate=%u rtr_mode=%d",
           port.c_str(), baudrate, g_e3_sender_id, g_rssi_period, g_rx_tx_delay_ms, g_tx_window_ms, g_tx_air_baudrate, g_rtr_mode);

  rclcpp::spin(gnode);   // blocks here; handles write_sub callbacks on the main thread

  // ── Shutdown ─────────────────────────────────────────────────────────────
  g_stopped = true;
  g_tx_cv.notify_all();   // unblock tx_thread if waiting

  rx_thread.join();
  tx_thread.join();

  RCLCPP_INFO(gnode->get_logger(), "[radio] Stopped");
  // After the joins, so nothing can still be using the seam, and before the context goes away.
  g_port.reset();
  write_sub.reset();
  e3_payload_sub.reset();
  releaseNodeAndEndpoints();
  rclcpp::shutdown();
  return 0;
}
