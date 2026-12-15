// L-B gate suite (h5-brief §4): the REAL binary against a stdlib pty emitter — the node's
// ProxySerial opens the pty slave as ll_serial_port; the test replays authored FROM records
// on the master and asserts the NODE-SIDE wire contract: /cmd_vel_safe forwarding rules,
// status/lifetime behaviour on a silent board, and the config-plane legs (MEAS answers,
// named write-back refusal) from the captured node log + the captured TO bytes.
//
// Environment isolation: ROS_DOMAIN_ID is pinned at process start (§4: own domain), and every
// run gets fresh pty + params file + log file. Warm-graph rule (launch AGENTS): no zero counts
// are read before /mower_comms' /mower/status has answered in the same run.
//
// The emitter is stdlib posix (openpty), NOT socat, and per-byte replay is the SEAM's job at
// the reader (design §4); the emitter writes whole records, the node reads 1 byte per seam
// call — that asymmetry is §0.3, exercised for real here.
#include "gtest/gtest.h"
#include "COBS.h"
#include "mower_logic/MowerLogicConfig.h"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "boost/crc.hpp"
#include <cstring>

#include <gtest/gtest.h>

#include <execinfo.h>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <mower_msgs/msg/status.hpp>
#include <mower_msgs/srv/mower_control_srv.hpp>

namespace {

// diagnostic (kept permanently: a -11 under ctest carries no backtrace otherwise — the
// crash hunt at acceptance/H5/raw/26-29 had no gdb in the image)
void btHandler(int sig) {
  void *frames[32];
  const int n = backtrace(frames, 32);
  fprintf(stderr, "\n*** comms_gates_pty_test caught signal %d ***\n", sig);
  backtrace_symbols_fd(frames, n, 2);
  _exit(128 + sig);
}

inline void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

constexpr int kDomainId = 77;  // this suite alone; no other test in this package sets it

#ifndef MOWER_TEST_DATA_DIR
#error "MOWER_TEST_DATA_DIR must be defined by CMake (absolute path of test/data)"
#endif

std::string fixturePath(const char *name) {
  return std::string(MOWER_TEST_DATA_DIR) + "/" + std::string(name);
}

struct FixtureRecord {
  long long t_ns;
  std::vector<uint8_t> bytes;
};

std::vector<FixtureRecord> loadFrom(const std::string &path) {
  std::vector<FixtureRecord> out;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    auto t1 = line.find('\t');
    auto t2 = line.find('\t', t1 + 1);
    if (t1 == std::string::npos || t2 == std::string::npos) continue;
    if (line.substr(t1 + 1, t2 - t1 - 1) != "FROM") continue;
    FixtureRecord r;
    r.t_ns = std::stoll(line.substr(0, t1));
    const std::string hex = line.substr(t2 + 1);
    for (size_t i = 0; i + 1 < hex.size(); i += 2)
      r.bytes.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
    out.push_back(std::move(r));
  }
  return out;
}

// one run of the node against one fixture, on its own pty
struct NodeRun {
  int master = -1;
  std::string slave_path;
  std::string log_path;
  std::string param_path;
  pid_t child = -1;
  int held_slave = -1;
  std::thread emitter;
  std::atomic<bool> stop{false};
  std::mutex to_mu;
  std::vector<uint8_t> to_bytes;  // captured writes from the node (never re-injected)

  static int counter;

  void start(const char *fixture, const std::string &extra_params_yaml = "") {
    const int seq = ++counter;
    log_path = std::string("/tmp/h5_gate_") + std::to_string(seq) + ".log";
    param_path = std::string("/tmp/h5_gate_") + std::to_string(seq) + ".yaml";

    // raw posix_openpt path: glibc's openpty() itself SIGSEGVs in this image (measured with
    // an in-test backtrace handler, acceptance/H5/raw/30 — crash inside libc openpty+0x149);
    // the primitives below do the same job without the libc convenience wrapper.
    master = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || ::grantpt(master) != 0 || ::unlockpt(master) != 0) {
      ADD_FAILURE() << "posix_openpt/grantpt/unlockpt failed";
      return;
    }
    char name[256];
    if (ptsname_r(master, name, sizeof name) != 0) { ADD_FAILURE() << "ptsname_r"; return; }
    slave_path = name;

    {  // params file: the deployed-shape spellings (cmd_vel_timout typo included)
      std::ofstream p(param_path);
      p << "mower_comms:\n  ros__parameters:\n"
        << "    ll_serial_port: " << slave_path << "\n"
        << "    wheel_radius_m: 0.26\n"
        << "    wheel_separation_m: 0.52\n"
        << "    mower_esc_enabled: false\n"
        << "    cmd_vel_timout: 2.0\n"
        // the deployed STRIGA axis spellings (the machine's comms_params.yaml; the in-tree ROS 2
        // wrap that mirrored them was deleted by owner ruling, board task-143 — its content is in
        // git history):
        // the node's parseAxes refuses "" — fatal kept from ROS 1 (raw/33 node log)
        << "    imu_accel_axes: \"+y+x-z\"\n"
        << "    imu_gyro_axes: \"+y+x-z\"\n"
        << extra_params_yaml;
    }

    // hold a slave fd in the parent for the whole run: writing the master before the child
    // opens its side returns EIO (Linux), which used to drop the first FROM records — the
    // parent's fd keeps the pty live from the start. The node opens its own duplicate.
    const int held = ::open(slave_path.c_str(), O_RDWR | O_NOCTTY);
    if (held < 0) { ADD_FAILURE() << "parent slave open failed"; return; }
    held_slave = held;

    child = fork();
    if (child == 0) {
      // child: run the freshly built binary from the BUILD directory — ctest (and this
      // suite standalone) runs with cwd = build/mower_comms, where the node executable was
      // just compiled. PATH lookup would NOT work: ament installs executables to
      // lib/<pkg>/, which no setup file puts on PATH (measured: empty node log, exit 127,
      // acceptance/H5/raw/32).
      ::close(master);
      if (held_slave >= 0) ::close(held_slave);
      const int logfd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      ::dup2(logfd, 2);
      ::close(logfd);
      execlp("./mower_comms", "mower_comms", "--ros-args", "--params-file", param_path.c_str(),
             static_cast<char *>(nullptr));
      ::_exit(127);  // PATH lookup failed — loudly in the log tail
    }
    if (child < 0) { ADD_FAILURE() << "fork failed"; return; }
    fprintf(stderr, "[h5t] started child=%d slave=%s\n", (int)child, slave_path.c_str());

    // parent: replay emitter paced by the fixture stamps + continuous TO drain (a full pty
    // buffer would block the node's writes and fake a stall).
    const auto records = loadFrom(fixturePath(fixture));
    emitter = std::thread([this, records] {
      const auto t0 = std::chrono::steady_clock::now();
      long long base = records.empty() ? 0 : records.front().t_ns;
      for (const auto &r : records) {
        if (stop.load()) break;
        const auto due = t0 + std::chrono::nanoseconds(r.t_ns - base);
        while (!stop.load() && std::chrono::steady_clock::now() < due)
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        if (stop.load()) break;
        int tries = 0;
        while (!stop.load() && ::write(master, r.bytes.data(), r.bytes.size()) < 0 && ++tries < 20)
          sleepMs(50);  // EIO window is now closed by the held slave fd; bounded belt-and-braces
      }
    });
    std::thread([this] {
      while (!stop.load()) {
        struct pollfd p{master, POLLIN, 0};
        const int n = ::poll(&p, 1, 20);
        if (n > 0 && (p.revents & POLLIN)) {
          uint8_t buf[512];
          const ssize_t got = ::read(master, buf, sizeof buf);
          if (got > 0) {
            std::lock_guard<std::mutex> g(to_mu);
            to_bytes.insert(to_bytes.end(), buf, buf + got);
          }
        }
      }
    }).detach();
  }

  bool sendFrom(const std::vector<uint8_t> &framed) {  // the "board" writes a FROM frame
    std::lock_guard<std::mutex> g(to_mu);
    return ::write(master, framed.data(), framed.size()) == static_cast<ssize_t>(framed.size());
  }

  std::vector<uint8_t> toSnapshot() {
    std::lock_guard<std::mutex> g(to_mu);
    return to_bytes;
  }

  std::string logTail() {
    std::ifstream f(log_path);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
  }

  // count of LL frames the node wrote whose payload's first byte is `token`
  // (frames are COBS-encoded and 0x00-terminated; decode is not needed for the token check
  // because COBS's first code byte precedes the payload's first byte — decode the tiny frame
  // properly instead, the honest way).
  int toFramesWithToken(uint8_t token) {
    // split captured bytes on 0x00 terminators (the emitter side wrote per-record but the pty
    // may coalesce; the node writes whole frames per sendLLMessage call)
    std::vector<uint8_t> snap = toSnapshot();
    int hits = 0;
    size_t start = 0;
    for (size_t i = 0; i < snap.size(); ++i) {
      if (snap[i] != 0x00) continue;
      if (i > start) {
        // include <COBS.h> is not on this target's include dir list by design (unit suites own
        // the codec); inline-decode the first payload byte only: COBS code byte at [0]; when it
        // is 0x01 the payload starts with 0x00 (never the tokens here); otherwise payload[0] is
        // snap[1].
        const uint8_t code = snap[start];
        if (code == 0x01) { /* first payload byte is 0 */ }
        else if (code > 0x01 && start + 1 < i && snap[start + 1] == token) ++hits;
      }
      start = i + 1;
    }
    return hits;
  }

  void finish() {
    if (child > 0) {
      ::kill(child, SIGINT);
      int status = 0;
      waitpid(child, &status, 0);
      child = -1;
    }
    stop.store(true);
    if (emitter.joinable()) emitter.join();
    if (master >= 0) ::close(master);
    master = -1;
    if (held_slave >= 0) ::close(held_slave);
    held_slave = -1;
  }

  ~NodeRun() { finish(); }
};
int NodeRun::counter = 0;

// ---- probe node (graph side), one per process; warm before any zero is read ----
rclcpp::Node::SharedPtr probe;
std::mutex samples_mu;
std::vector<mower_msgs::msg::Status::SharedPtr> status_samples;
std::vector<geometry_msgs::msg::Twist::SharedPtr> safe_samples;
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;

std::vector<mower_msgs::msg::Status::SharedPtr> grabStatus() {
  std::lock_guard<std::mutex> g(samples_mu);
  auto v = status_samples;
  status_samples.clear();
  return v;
}
std::vector<geometry_msgs::msg::Twist::SharedPtr> grabSafe() {
  std::lock_guard<std::mutex> g(samples_mu);
  auto v = safe_samples;
  safe_samples.clear();
  return v;
}

void publishCmdVel(double vx, double wz) {
  geometry_msgs::msg::Twist t;
  t.linear.x = vx;
  t.angular.z = wz;
  cmd_vel_pub->publish(t);
}


}  // namespace

TEST(CommsGatesPty, CmdVelSafePassthroughWhileFresh) {
  NodeRun run;
  run.start("mower__cmd_timeout__auth.uartlog");
  grabStatus(); grabSafe();  // drain residue: the probe subscriptions live for the whole
                             // process; windowed counts must start from empty (raw/38 flake)
  // warm: /mower/status must answer before any zero is read
  // one accumulated capture: grabStatus() CLEARS the global, so testing emptiness in the
  // loop condition used to consume the first sample before `warm` grabbed (measured:
  // 900 ms-old single status then empty — acceptance/H5/raw/36)
  std::vector<mower_msgs::msg::Status::SharedPtr> warm;
  for (int i = 0; i < 100 && warm.empty(); ++i) { warm = grabStatus(); if (warm.empty()) sleepMs(100); }
  fprintf(stderr, "[h5t] warm loop done\n");
  ASSERT_FALSE(warm.empty()) << "graph never warmed; node log:\n" << run.logTail();

  for (int i = 0; i < 30; ++i) {  // 3 s of fresh commands at 10 Hz
    publishCmdVel(0.5, 0.1);
    sleepMs(100);
  }
  auto fresh = grabSafe();
  ASSERT_GE(fresh.size(), 20u) << "cmd_vel_safe stopped forwarding";
  int matching = 0;
  for (const auto &t : fresh)
    if (std::abs(t->linear.x - 0.5) < 1e-6 && std::abs(t->angular.z - 0.1) < 1e-6) ++matching;
  EXPECT_GE(matching, 10) << "no passthrough window in the fresh region";
}

TEST(CommsGatesPty, CmdVelSafeZeroesOnLlEmergency) {
  NodeRun run;
  run.start("mower__emergency_bits__auth.uartlog");
  grabStatus(); grabSafe();  // drain cross-test residue (raw/38 flake)
  // one accumulated capture: grabStatus() CLEARS the global, so testing emptiness in the
  // loop condition used to consume the first sample before `warm` grabbed (measured:
  // 900 ms-old single status then empty — acceptance/H5/raw/36)
  std::vector<mower_msgs::msg::Status::SharedPtr> warm;
  for (int i = 0; i < 100 && warm.empty(); ++i) { warm = grabStatus(); if (warm.empty()) sleepMs(100); }
  fprintf(stderr, "[h5t] warm loop done\n");
  ASSERT_FALSE(warm.empty()) << run.logTail();

  bool saw_emergency = false;
  for (int i = 0; i < 100 && !saw_emergency; ++i) {
    for (const auto &s : grabStatus()) if (s->emergency) saw_emergency = true;
    if (!saw_emergency) sleepMs(100);
  }
  ASSERT_TRUE(saw_emergency) << "LL emergency never surfaced on /mower/status";

  // commands stay FRESH (under cmd_vel_timout) — only the emergency may zero them
  for (int i = 0; i < 10; ++i) { publishCmdVel(0.5, 0.1); sleepMs(100); }
  auto em = grabSafe();
  ASSERT_GE(em.size(), 5u);
  for (const auto &t : em) {
    EXPECT_EQ(t->linear.x, 0.0);
    EXPECT_EQ(t->angular.z, 0.0);
  }
}

TEST(CommsGatesPty, CmdVelSafeZeroesAfterCmdTimeout) {
  NodeRun run;
  run.start("mower__cmd_timeout__auth.uartlog");
  grabStatus(); grabSafe();  // drain cross-test residue (raw/38 flake)
  // one accumulated capture: grabStatus() CLEARS the global, so testing emptiness in the
  // loop condition used to consume the first sample before `warm` grabbed (measured:
  // 900 ms-old single status then empty — acceptance/H5/raw/36)
  std::vector<mower_msgs::msg::Status::SharedPtr> warm;
  for (int i = 0; i < 100 && warm.empty(); ++i) { warm = grabStatus(); if (warm.empty()) sleepMs(100); }
  fprintf(stderr, "[h5t] warm loop done\n");
  ASSERT_FALSE(warm.empty()) << run.logTail();

  for (int i = 0; i < 20; ++i) { publishCmdVel(0.4, 0.0); sleepMs(100); }  // fresh for 2 s
  auto fresh = grabSafe();
  int matching = 0;
  for (const auto &t : fresh) if (std::abs(t->linear.x - 0.4) < 1e-6) ++matching;
  ASSERT_GE(matching, 5) << "no passthrough before the quiet period";

  // go quiet past cmd_vel_timout (2.0 s) + margin — then DISCARD everything the window
  // accumulated while the timeout was pending, and only then capture the zeroed window:
  // counting from the last command backwards includes samples that predate the expiry
  // (measured 106/201 with the old shape — my bug, raw/38-39)
  for (int i = 0; i < 30; ++i) sleepMs(100);   // 3 s > cmd_vel_timout 2 s
  grabSafe();                                  // discard the pending-timeout samples
  for (int i = 0; i < 20; ++i) sleepMs(100);   // the quiet window itself: 2 s all-zero
  auto quiet = grabSafe();
  ASSERT_GE(quiet.size(), 10u) << "the 0.02 s publish cadence stopped entirely";
  int zeroed = 0;
  for (const auto &t : quiet) if (t->linear.x == 0.0) ++zeroed;
  EXPECT_GE(zeroed, static_cast<int>(quiet.size()) - 5) << "timeouts did not zero the stream";
}

TEST(CommsGatesPty, BoardSilenceKeepsStatusWithLlTimeout) {
  NodeRun run;
  run.start("mower__board_silence__auth.uartlog");
  grabStatus(); grabSafe();  // drain cross-test residue (raw/38 flake)
  sleepMs(6000);  // node's boot path opens the port immediately; silence is the board's, not
                  // the port's absence
  auto samples = grabStatus();
  ASSERT_GE(samples.size(), 20u) << "status cadence collapsed on a silent board";
  // the fixture streams status for its first ~1.5 s, then the board goes silent: the
  // FIRST seconds legitimately carry ll_timeout=false (and the 1 s ll_timeout window at
  // :512 delays the flag after the last frame). The assertion is TAIL-based: the final
  // 3 s of the window must be entirely ll_timeout=true.
  ASSERT_GT(samples.size(), 150u) << "window too short to prove the tail";
  const size_t tail = samples.size() - 150;
  int tail_timeouts = 0;
  for (size_t i = tail; i < samples.size(); ++i) if (samples[i]->ll_timeout) ++tail_timeouts;
  EXPECT_EQ(tail_timeouts, static_cast<int>(samples.size() - tail))
      << "silent board not reported as ll_timeout for the whole tail";
}

TEST(CommsGatesPty, ConfigBootMeasAnswersWriteBackRefusal) {
  // stub /mower_logic: declares the WHOLE fetched table (typed, header defaults) — measured
  // Jazzy semantics (acceptance/H5/raw/42): a single NOT_SET name in a get_parameters batch
  // empties the ENTIRE callback vector, so a partial stub models a peer that cannot answer
  // the batch at all, not the real /mower_logic (which declares all 61 — H1's port).
  // The write-back refusal leg is exercised instead by the stub's SET-callback — the same
  // mechanism the real mower_logic uses to refuse invalid values: every write-back name is
  // refused with a reason, and the node must log it BY NAME, non-fatally (ruling's leg).
  auto stub = std::make_shared<rclcpp::Node>("mower_logic");
  for (const auto &p : mower_logic::intParams())
    stub->declare_parameter(p.name, static_cast<int64_t>(p.def));
  for (const auto &p : mower_logic::dblParams())
    stub->declare_parameter(p.name, p.def);
  for (const auto &p : mower_logic::boolParams())
    stub->declare_parameter(p.name, p.def);
  for (const auto &p : mower_logic::strParams())
    stub->declare_parameter(p.name, std::string(p.def));
  // handle KEPT alive for the test: an discarded on-set callback handle deregisters the
  // callback immediately (rclcpp OnSetParametersCallbackHandle) — measured: the write-back
  // was silently ACCEPTED and the param-change events then re-armed reconfigCB in a loop
  // (raw/45: "Command 0 executed successfully" every ~0.37 s)
  auto refuse_handle = stub->add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> &params) {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = false;
    res.reason = "h5 stub logic keeps authority (write-back refused at the source)";
    (void)params;
    return res;
  });
  rclcpp::executors::SingleThreadedExecutor stub_exec;
  stub_exec.add_node(stub);
  std::thread stub_spin([&] { stub_exec.spin(); });

  NodeRun run;
  run.start("mower__config_boot__auth.uartlog");
  grabStatus(); grabSafe();  // drain cross-test residue (raw/38 flake)

  // ── the "board" answers the node's config requests dynamically ──
  // The static fixture's FROM config answers race the node's tracker queue (the queue's exact
  // SET order/count comes from reconfigCB over 61 fetched defaults — a static fixture cannot
  // mirror it faithfully, and unanswered SET frames stall the tracker before the write-back
  // leg can run). This thread decodes each 0x10/0x11 frame the node WRITES and answers with a
  // well-formed 0x11 (same address/address2, CRC-CCITT over payload-minus-crc, LE tail).
  // The dirty-trigger value: BATTERY_EMPTY_VOLTAGE(30) answers 11.0 against the fetched
  // default (24.0) -> getNewSetChanged marks the config changed -> writeConfigToLogic fires
  // when the tracker completes (the KEEPS(:976) shape in the node).
  std::atomic<bool> resp_stop{false};
  std::thread responder([&] {
    size_t done_upto = 0;  // index in the capture: everything before it was already framed
    while (!resp_stop.load()) {
      std::vector<uint8_t> snap = run.toSnapshot();
      size_t start = done_upto;
      std::vector<std::pair<size_t, size_t>> frames;
      for (size_t i = done_upto; i < snap.size(); ++i)
        if (snap[i] == 0x00) { if (i > start) frames.emplace_back(start, i); start = i + 1; }
      if (!frames.empty()) done_upto = frames.back().second + 1;
      for (const auto &[a, b] : frames) {
        uint8_t dec[64];
        const size_t n = COBS::decode(&snap[a], b - a, dec);
        if (n < 5) continue;                       // not a config frame (status/motor/etc.)
        const uint8_t type = dec[0];
        if (type != 0x10 && type != 0x11) continue;
        const uint8_t addr = dec[1], addr2 = dec[2];
        // answer with the SAME packet id as the request (measured: answering a 0x10 GET with
        // 0x11 lands in the SET-ack branch — "New config value accepted"/"Unknown config
        // response address" instead of the MEAS diagnostics, raw/41)
        uint8_t answer[9] = {type, addr, addr2, 0, 0, 0, 0, 0, 0};
        auto put_u32 = [&](uint32_t v) { answer[3] = v & 0xFF; answer[4] = (v >> 8) & 0xFF;
                                         answer[5] = (v >> 16) & 0xFF; answer[6] = (v >> 24) & 0xFF; };
        switch (addr) {
          case 192: put_u32(1); break;              // MEAS_RESTART_REASON  int8 Power-On
          case 193: put_u32(1234567); break;        // MEAS_UPTIME ms
          case 194: put_u32(20251207); break;       // MEAS_FW_BUILD
          case 195: put_u32(0x00010203); break;     // MEAS_FW_VERSION
          case 30: {                                 // BATTERY_EMPTY_VOLTAGE — the dirty source
            float f = 11.0f; std::memcpy(&answer[3], &f, 4); break; }
          default: break;                            // 0.0 — equal to defaults, no dirty
        }
        boost::crc_ccitt_type crc;
        crc.process_bytes(answer, 7);
        const uint16_t c = crc.checksum();
        answer[7] = c & 0xFF; answer[8] = (c >> 8) & 0xFF;
        uint8_t enc[32];
        const size_t en = COBS::encode(answer, 9, enc);
        std::vector<uint8_t> frame(enc, enc + en);
        frame.push_back(0x00);
        run.sendFrom(frame);
      }
      sleepMs(20);
    }
  });

  // heartbeat + diagnostics GET + SET frames must appear on the node's write side
  int heartbeats = 0, gets = 0, sets = 0;
  for (int i = 0; i < 400 && (gets == 0 || sets == 0 || heartbeats == 0); ++i) {
    heartbeats = run.toFramesWithToken(0x42);
    gets = run.toFramesWithToken(0x10);
    sets = run.toFramesWithToken(0x11);
    sleepMs(100);
  }
  EXPECT_GT(heartbeats, 5) << "20 ms heartbeat cadence absent from the captured writes";
  EXPECT_GT(gets, 0) << "no 0x10 config GET frame written (boot diagnostics never scheduled?)";
  EXPECT_GT(sets, 0) << "no 0x11 config SET frame written (reconfigCB never fired?)";

  // full SET cycle (~61 queued updates at the tracker's 0.5 s send tick) then the write-back;
  // poll the node log up to 70 s for the refusal line (the terminal marker of the chain).
  std::string log;
  bool chain_done = false;
  for (int i = 0; i < 700 && !chain_done; ++i) {
    log = run.logTail();
    chain_done = log.find("write-back refused by /mower_logic: '") != std::string::npos;
    if (!chain_done) sleepMs(100);
  }
  EXPECT_NE(log.find("Sensorboard restart reason:"), std::string::npos) << log.substr(0, 4000);
  EXPECT_NE(log.find("Sensorboard uptime:"), std::string::npos) << log.substr(0, 4000);
  EXPECT_NE(log.find("executed successfully"), std::string::npos) << log.substr(0, 4000);
  EXPECT_NE(log.find("write-back refused by /mower_logic: '"), std::string::npos)
      << "named write-back refusal missing:\n" << log.substr(0, 4000);

  // and the node is still alive after the refusals — the refusal is NAMED, not FATAL
  sleepMs(400);
  const auto after = grabStatus();
  EXPECT_GE(after.size(), 5u) << "the node died (or stalled) on write-back refusals";

  resp_stop.store(true);
  responder.join();
  run.finish();
  stub_exec.cancel();
  stub_spin.join();
  stub.reset();
}

// ── test 6: G5 blade leg (brief §2.5) ────────────────────────────────────────────────
// The blade pairing WITHOUT any new serial site: the node builds the H2 façade
// (xesc_mini -> vesc_driver::VescDriver) on a SECOND pty (mower_xesc.serial_port), whose
// tap already exists from H2 — this leg never touches hwcomm; it reads the pty directly.
// A small in-test responder replays H2's own committed VESC fixtures (fw53 handshake +
// state_stream VALUES) as FROM records, so the fixture is the wire and the driver's own
// parser is under test (the H2 trust chain, re-used, not re-implemented).
// Asserts: the FW handshake completes ("Starting xesc driver" + CONNECTED state feeding
// /mower/status), the mow_enabled service call makes the node write a SET_DUTY frame with
// the exact power onto the blade pty (TO), and /mower/status carries mow_enabled + the
// blade ESC's OK status with the streamed numbers.

struct BladePty {
  int master = -1, held = -1;
  std::string path;
  std::atomic<bool> stop{false};
  std::thread resp;
  std::mutex mu;
  std::vector<uint8_t> to;          // raw bytes the NODE wrote (diagnostic mirror)
  bool saw_duty = false;
  float duty_value = 0.f;

  bool start(const std::vector<FixtureRecord> &fw_rec,
             const std::vector<FixtureRecord> &state_recs) {
    master = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || ::grantpt(master) != 0 || ::unlockpt(master) != 0) return false;
    char name[256];
    if (ptsname_r(master, name, sizeof name) != 0) return false;
    path = name;
    held = ::open(path.c_str(), O_RDWR | O_NOCTTY);  // same slave-hold rule as NodeRun (raw/41)
    if (held < 0) return false;
    resp = std::thread([this, fw_rec, state_recs] {
      size_t state_i = 0;
      // pre-filter: a VALUES response frame carries payload[0]==COMM_GET_VALUES(0x04);
      // state_stream's first record is a SECOND FW response (5.2 — its own handshake), and
      // replaying it against GET_VALUES re-knocked the driver into INCOMPATIBLE_FW every
      // ~80 ms (raw/79). Frames here are length-delimited so the offset is mechanical.
      std::vector<FixtureRecord> values_recs;
      for (const auto &r : state_recs)
        if (r.bytes.size() >= 3 && r.bytes[0] == 0x02 && r.bytes[2] == 0x04)
          values_recs.push_back(r);
      std::vector<uint8_t> acc;
      while (!stop.load()) {
        struct pollfd p{master, POLLIN, 0};
        if (::poll(&p, 1, 20) <= 0) continue;
        uint8_t buf[512];
        const ssize_t got = ::read(master, buf, sizeof buf);
        if (got <= 0) continue;
        {
          std::lock_guard<std::mutex> g(mu);
          acc.insert(acc.end(), buf, buf + got);
          to.insert(to.end(), buf, buf + got);  // the diagnostic mirror (raw/74: to was never filled)
        }
        // VESC framing AS THE DRIVER'S OWN SCANNER DOES (vesc_packet.cpp createPacket :77-140):
        // SOF 0x02 (1-byte len) or 0x03 (2-byte len), payload, crc16 BE, EOF 0x03.
        // NO escaping in this driver — payload bytes may contain 0x03 (raw/75: my terminator-split
        // scan mis-parsed every frame and answered none; the node sat in FW-timeout retries).
        size_t pos = 0;
        bool stuck = false;
        while (!stuck) {
          while (pos < acc.size() && acc[pos] != 0x02 && acc[pos] != 0x03) ++pos;
          if (pos >= acc.size()) break;
          const bool small = acc[pos] == 0x02;
          const size_t hdr = small ? 2 : 3;
          if (acc.size() - pos < hdr) break;
          const size_t len = small ? acc[pos + 1]
                                   : (static_cast<size_t>(acc[pos + 1]) << 8) | acc[pos + 2];
          const size_t total = hdr + len + 3;  // + crc(2) + eof(1)
          if (acc.size() - pos < total) break;  // partial frame, wait for more
          if (acc[pos + hdr + len + 2] != 0x03) {  // EOF at the length-implied offset must be 0x03
            ++pos;  // not a frame start after all — scan on
            continue;
          }
          const uint8_t comm = len > 0 ? acc[pos + hdr] : 0xFF;
          const uint8_t *pl = acc.data() + pos + hdr;
          switch (comm) {
            case 0x00:  // COMM_FW_VERSION request -> replay H2's fw53 response frame verbatim
              if (!fw_rec.empty()) send(fw_rec.front().bytes);
              break;
            case 0x04:  // COMM_GET_VALUES -> cycle H2's state_stream VALUES frames only
              if (!values_recs.empty()) {
                send(values_recs[state_i % values_recs.size()].bytes);
                ++state_i;
              }
              break;
            case 0x05:  // COMM_SET_DUTY: payload = comm + int32 BE (duty * 100000) with the
                        // |duty|>1.0 clamp ALIVE at the packet ctor (vesc_packet.cpp:357-369)
              if (len >= 5) {
                const int32_t v = (int32_t)((uint32_t)pl[1] << 24 | (uint32_t)pl[2] << 16 |
                                            (uint32_t)pl[3] << 8 | pl[4]);
                const float duty = (float)v / 100000.0f;
                std::lock_guard<std::mutex> g(mu);
                if (v != 0 || !saw_duty) {  // the node writes duty 0 every tick pre-service
                  saw_duty = true;
                  duty_value = duty;
                }
              }
              break;
            default: break;
          }
          pos += total;
          if (pos == acc.size()) { acc.clear(); stuck = true; }
        }
        if (!stuck && pos > 0) acc.erase(acc.begin(), acc.begin() + pos);
      }
    });
    return true;
  }

  void send(const std::vector<uint8_t> &b) {
    int tries = 0;
    while (!stop.load() && ::write(master, b.data(), b.size()) < 0 && ++tries < 20) sleepMs(50);
  }

  std::string toTail(size_t n = 128) {
    std::lock_guard<std::mutex> g(mu);
    std::string out;
    char hx[4];
    size_t from = to.size() > n ? to.size() - n : 0;
    for (size_t i = from; i < to.size(); ++i) {
      snprintf(hx, sizeof hx, "%02x ", to[i]);
      out += hx;
    }
    return out;
  }

  size_t toLen() {
    std::lock_guard<std::mutex> g(mu);
    return to.size();
  }

  std::string toHead(size_t n = 96) {
    std::lock_guard<std::mutex> g(mu);
    std::string out;
    char hx[4];
    for (size_t i = 0; i < to.size() && i < n; ++i) {
      snprintf(hx, sizeof hx, "%02x ", to[i]);
      out += hx;
    }
    return out;
  }

  std::pair<bool, float> duty() {
    std::lock_guard<std::mutex> g(mu);
    return {saw_duty, duty_value};
  }

  void finish() {
    stop.store(true);
    if (resp.joinable()) resp.join();
    if (master >= 0) ::close(master);
    if (held >= 0) ::close(held);
    master = held = -1;
  }
};

TEST(CommsGatesPty, BladePairingHandshakeDutyAndStatus) {
  const auto fw = loadFrom(std::string(VESC_TEST_DATA_DIR) + "/vesc__fw53__auth.uartlog");
  const auto st = loadFrom(std::string(VESC_TEST_DATA_DIR) + "/vesc__state_stream__auth.uartlog");
  ASSERT_FALSE(fw.empty());
  ASSERT_FALSE(st.empty());

  BladePty blade;
  ASSERT_TRUE(blade.start(fw, st));

  NodeRun run;
  run.start("mower__nominal__auth.uartlog",
            "    mower_esc_enabled: true\n"
            "    mower_xesc:\n"
            "      xesc_type: xesc_mini\n"
            "      serial_port: " + blade.path + "\n");
  ASSERT_GT(run.child, 0);
  grabStatus(); grabSafe();
  auto warm = grabStatus();
  for (int i = 0; i < 100 && warm.empty(); ++i) { warm = grabStatus(); if (warm.empty()) sleepMs(100); }
  ASSERT_FALSE(warm.empty());

  // Keep the drive link "fresh" or the node zeroes speed_mow every tick: the ROS 1 original
  // (:244-258 upstream, kept by the port) resets the mow duty whenever
  // `now - last_cmd_twist_time > 25 s`, and last_cmd_twist_time starts at the ROS-time epoch —
  // so WITHOUT any cmd_vel the blade can never spin. The deployed tree streams cmd_vel from
  // mower_logic; one zero twist here plays that part (measured raw/82: duty frames stayed
  // 0.0 on the wire through the whole mow-service window).
  {
    geometry_msgs::msg::Twist hb;
    cmd_vel_pub->publish(hb);  // timestamp marks the link fresh; zero vel keeps wheels still
    sleepMs(200);
  }

  auto cli = probe->create_client<mower_msgs::srv::MowerControlSrv>("mower_service/mow_enabled");
  ASSERT_TRUE(cli->wait_for_service(std::chrono::seconds(10)));
  auto req = std::make_shared<mower_msgs::srv::MowerControlSrv::Request>();
  req->mow_enabled = 1;
  // duty is ALREADY the VESC duty scale here: VescPacketSetDuty clamps |duty|>1.0 to 1.0 at
  // its constructor (:360 — that clamp is alive; the H2 "dead clip" finding named the
  // CommandLimit parameter pair, a different thing, measured raw/75). Stay in-scale so the
  // wire value is the value asked for.
  req->mow_power = 0.42f;
  req->mow_direction = 1;
  (void)cli->async_send_request(req);  // response is empty by contract (§0.10); not waited on
  // the duty frame is the proof, not the service round-trip:
  bool duty_seen = false; float duty = 0.f;
  for (int i = 0; i < 100; ++i) {
    sleepMs(50);
    auto d = blade.duty();
    if (d.first && d.second != 0.f) { duty_seen = true; duty = d.second; break; }
  }
  EXPECT_TRUE(duty_seen) << "no nonzero SET_DUTY frame observed on the blade pty; "
                         << "blade-pty TO bytes total=" << blade.toLen()
                         << " head=[" << blade.toHead(64) << "] tail=[" << blade.toTail(128) << "]";
  // the wire value is 0.41999, not 0.42: the packet ctor truncates static_cast<int32_t>(duty *
  // 100000.0) — 0.42*1e5 = 41999.999… -> 41999 (vesc_packet.cpp:368; measured raw/86). The
  // assertion pins THAT, byte-honest, not the decimal asked for.
  if (duty_seen) EXPECT_FLOAT_EQ(duty, 0.41999f);

  // blade status must now flow into /mower/status: OK (fw handshake) with mow_enabled set;
  // convertXescStatus reports OFF for the first 5 s of esc-enablement (:396-401), so poll.
  bool status_ok = false, mow_en = false;
  for (int i = 0; i < 120 && !status_ok; ++i) {
    auto s = grabStatus();
    if (!s.empty()) {
      const auto &last = *s.back();
      mow_en = last.mow_enabled;
      status_ok = (last.mow_esc_status.status == mower_msgs::msg::ESCStatus::ESC_STATUS_OK);
      if (!status_ok) sleepMs(250);
    } else sleepMs(250);
  }
  EXPECT_TRUE(mow_en) << "/mower/status.mow_enabled never went true";
  EXPECT_TRUE(status_ok) << "blade mow_esc_status never reached ESC_STATUS_OK (handshake/state); "
                         << "first blade-direction bytes seen: [" << blade.toHead() << "]";

  EXPECT_NE(run.logTail().find("Starting xesc driver"), std::string::npos)
      << "the H2 facade was never constructed on this port";
  EXPECT_NE(run.logTail().find("setMowEnabled(en=1"), std::string::npos)
      << "the mow service call never reached the node's setMowEnabled handler";

  blade.finish();
  run.finish();
}


int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  signal(SIGSEGV, btHandler);
  signal(SIGABRT, btHandler);
  setenv("ROS_DOMAIN_ID", std::to_string(kDomainId).c_str(), 1);  // before rclcpp::init
  rclcpp::init(argc, argv);
  probe = std::make_shared<rclcpp::Node>("h5_gate_probe");
  cmd_vel_pub = probe->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  {
    std::lock_guard<std::mutex> g(samples_mu);
  }
  auto status_sub = probe->create_subscription<mower_msgs::msg::Status>(
      "mower/status", 50,  // the node is unnamespaced: its relative "mower/status" is /mower/status
      [](mower_msgs::msg::Status::SharedPtr m) {
        std::lock_guard<std::mutex> g(samples_mu);
        status_samples.push_back(m);
      });
  auto safe_sub = probe->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel_safe", 100,
      [](geometry_msgs::msg::Twist::SharedPtr m) {
        std::lock_guard<std::mutex> g(samples_mu);
        safe_samples.push_back(m);
      });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(probe);
  std::thread spin([&] { exec.spin(); });

  const int rc = RUN_ALL_TESTS();

  exec.cancel();
  spin.join();
  // reset endpoints BEFORE shutdown — a rclcpp::Publisher destroyed after rclcpp::shutdown
  // throws std::system_error in its dtor (measured at acceptance/H5/raw/31 exit abort)
  cmd_vel_pub.reset();
  status_sub.reset();
  safe_sub.reset();
  probe.reset();
  rclcpp::shutdown();
  return rc;
}
