// datum_service_test — the h4-brief §4 `gps__datum_needs_set__auth` leg, closed per H4
// review note 2 (BLOCKER: "prove the call, not just the name list") on task-72.
//
// What it asks, end to end: does a SetDatumSrv CALL actually reach the running product
// driver node — client to service over the real wire, not an endpoint list — and does the
// datum then APPLY where the product reads it (the published /xbot_driver_gps/xb_pose ENU
// fields), with the `revert_default` branch observable in both directions?
//
//   * The client literal is the frozen mower_map literal, verbatim:
//     `create_client(..., "xbot_driver_gps/set_datum")` relative on a root-namespace node,
//     mirroring mower_map_service.cpp:1606 (brief §3.3: "the pair must join without
//     touching mower_map"; mower_map itself stays unbuilt). The server is the built
//     driver_gps_node binary started with the `_gps.launch.py` remap pair
//     (`-r set_datum:=/xbot_driver_gps/set_datum -r xb_pose:=/xbot_driver_gps/xb_pose`),
//     so the pair joins at the launch file's wire name, not at a hand-picked one.
//   * The byte stream is the 919-byte fixture test/data/gps__datum_needs_set__auth.uartlog
//     (brief §4: stream + a SetDatumSrv call leg). It feeds the node through a pty in
//     device_type=serial mode — deliberately NOT device_type=file (task-71: that path
//     SEGVs pre-existing, raw/11-12; the pty shape is the gate-1 bring-up shape).
//   * "REAL response assertion", stated at the precision the measurement reached:
//     SetDatumSrv's Response is EMPTY (`---` closes the srv with no fields), so what a
//     completed future proves is the ROUND TRIP — request reached the handler, the
//     handler returned, rclcpp sent the empty Response. It does NOT prove which branch
//     ran, and the reason is a finding, not a detail: the inherited ROS 1 idiom in
//     setDatum (`return false` on the no-default branch — meant "send no response" in
//     ROS 1) is DEAD on this stack. Measured in the pinned image: rclcpp binds a
//     `(header, req, res)` callback as SharedPtrWithRequestHeaderCallback, whose return
//     value is dropped at binding; AnyServiceCallback::dispatch always returns the
//     allocated Response (any_service_callback.hpp :176-186) and Service::handle_request
//     then always sends it (service.hpp :472-480). So the SUCCESS branch is proven by
//     response arrival PLUS the xb_pose state transition; the REFUSAL branch is proven
//     by response arrival PLUS its named log line. The wire cannot tell the branches
//     apart at all — recorded as a follow-up for the coordinator (a wire-visible success
//     channel would mean an srv field, frozen by task-263, or the defer-response
//     callback form; this round records, it does not fix).
//   * Post-call state transitions asserted on xb_pose (x=pos_e, y=pos_n, z=pos_u, per
//     convert_gps_result): pre-call anchored on the startup datum A (the fixture's fix sits
//     tens of metres off it), post-call anchored on the called datum (the fix itself ->
//     ENU ~0), revert_default back to A. Service-advertisement transition: datum_needs_set
//     has NONE — the service is created once in main (:617-618) and is never
//     re-advertised; the assertion is therefore persistence (the pair is still joined and
//     answering after the calls), stated here because the fix round asked whether the
//     scenario's semantics include one.
//
// Why this pty leg IS a ctest entry although this file's sibling suites' CMakeLists block
// disclaims pty legs: that ruling is about the UNIT byte SOURCE (transport ruling,
// synthetic-fixtures §0 — in-process fixture feeds are ReplayPort, no pty, no emitter).
// This leg is the §4 fixture leg for the SERVICE PAIR, and brief §4 puts its legs in these
// suites; a service pair needs a running node, and a running node needs a device. The
// gate-script worry ("could not ask" must stay distinguishable from failure, H3 precedent)
// does not apply to a ctest case: a ctest failure is never silent — wait_for_service
// timing out fails loudly with the named line below and cannot print a false pass. The
// companion runtime leg on the real committed launch graph is the gate
// (scripts/smoke_committed_launch.sh -> raw/), so both readings the review offered are
// covered.

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include <xbot_driver_gps/srv/set_datum_srv.hpp>
#include <xbot_msgs/msg/absolute_pose.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <pty.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#ifndef GPS_DRIVER_BINARY
#error "GPS_DRIVER_BINARY must be defined by CMake (the built driver_gps_node)"
#endif
#ifndef GPS_TEST_DATA_DIR
#error "GPS_TEST_DATA_DIR must be defined by CMake (absolute path of test/data)"
#endif

namespace {

using SetDatumSrv = xbot_driver_gps::srv::SetDatumSrv;
using AbsolutePose = xbot_msgs::msg::AbsolutePose;

// Deployment datum A (striga-ros2.env OM_DATUM_* — the same constants driver_parse_test
// pins).
constexpr double DATUM_A_LAT = 61.23001016;
constexpr double DATUM_A_LON = 29.60879847;
constexpr double DATUM_A_H = 45.50;

// The position the datum fixture's NMEA block encodes (the same authored point as
// gps__nmea_absolute__auth; test/data/README.md manifest), GGA altitude 45.5 M, geoid
// separation 20.0 M.
constexpr double FIX_LAT = 61.23011016;
constexpr double FIX_LON = 29.60979847;
constexpr double FIX_ALT = 45.5;
constexpr double FIX_GEOID = 20.0;

std::string fixture_path() {
  return std::string(GPS_TEST_DATA_DIR) + "/gps__datum_needs_set__auth.uartlog";
}

// The uartlog FROM records, hex-decoded (fixtures grammar §2: the byte stream under test
// is the concatenation of the FROM records).
std::vector<std::string> from_records(const std::string &path) {
  std::vector<std::string> out;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    size_t t1 = line.find('\t');
    size_t t2 = (t1 == std::string::npos) ? std::string::npos : line.find('\t', t1 + 1);
    if (t1 == std::string::npos || t2 == std::string::npos) continue;
    if (line.substr(t1 + 1, t2 - t1 - 1) != "FROM") continue;
    const std::string hex = line.substr(t2 + 1);
    std::string bytes;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
      bytes.push_back(static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16)));
    }
    out.push_back(bytes);
  }
  return out;
}

// Latest-seen pose, thread-safe (DDS callbacks own the writes).
struct PoseSink {
  std::mutex m;
  AbsolutePose last;
  bool have = false;
  unsigned n = 0;
  void store(const AbsolutePose &p) {
    std::lock_guard<std::mutex> lk(m);
    last = p;
    have = true;
    ++n;
  }
  bool latest(bool (*pred)(const AbsolutePose &), AbsolutePose &out) {
    std::lock_guard<std::mutex> lk(m);
    if (!have || !pred(last)) return false;
    out = last;
    return true;
  }
  unsigned count() {
    std::lock_guard<std::mutex> lk(m);
    return n;
  }
};

bool anyValid(const AbsolutePose &p) { return p.pose_valid; }

// Post-call anchor: datum := the fix itself, so every ENU component collapses to ~0.
bool anchoredOnFix(const AbsolutePose &p) {
  return std::fabs(p.pose.pose.position.x) < 0.05 &&
         std::fabs(p.pose.pose.position.y) < 0.05 &&
         std::fabs(p.pose.pose.position.z) < 0.05;
}

// Pre-call / post-revert anchor: datum A is NOT the fix, so the ENU pair is far from zero
// (the fixture's fix sits tens of metres off datum A). The bound deliberately does not
// re-derive the ENU arithmetic — driver_parse_test and the independent GeographicLib
// probe (raw/25) already pinned that arithmetic; here the point is datum-anchored vs
// datum-equal-to-fix, which is the transition the service call causes.
bool anchoredAwayFromFix(const AbsolutePose &p) {
  return std::fabs(p.pose.pose.position.x) > 5.0 || std::fabs(p.pose.pose.position.y) > 5.0;
}

// The built product node, running as a subprocess over a pty with its screen output in a
// log file — the gate-1 bring-up shape in miniature (never device_type=file: task-71).
struct DriverProc {
  pid_t pid = -1;
  int master = -1;
  char slave[128] = {0};
  std::string log_path;

  // openpty happens here; args_for builds the --ros-args tail from the slave path so the
  // argv is complete at exec time.
  bool start(const std::string &tag,
             const std::function<std::vector<std::string>(const char *)> &args_for) {
    int slave_fd = -1;
    if (::openpty(&master, &slave_fd, slave, nullptr, nullptr) != 0) return false;
    // openpty already granted/unlocked the slave.
    const std::vector<std::string> args = args_for(slave);
    log_path = std::string("/tmp/datum_service_test_") + tag + ".log";
    pid = ::fork();
    if (pid < 0) return false;
    if (pid == 0) {
      ::close(master);
      int lfd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      if (lfd < 0) _exit(127);
      ::dup2(lfd, 1);
      ::dup2(lfd, 2);
      ::setenv("ROS_HOME", "/tmp/ros", 1);  // container logs stay in /tmp (TEAM.md §4.5)
      std::vector<char *> argv;
      argv.push_back(const_cast<char *>(GPS_DRIVER_BINARY));
      argv.push_back(const_cast<char *>("--ros-args"));
      for (const auto &a : args) argv.push_back(const_cast<char *>(a.c_str()));
      argv.push_back(nullptr);
      ::execv(GPS_DRIVER_BINARY, argv.data());
      _exit(127);
    }
    ::close(slave_fd);  // the node re-opens the slave by path through the seam
    return true;
  }

  // Launch-shaped args for the driver started with the startup datum A. Every `-p`/`-r`
  // is TWO argv tokens — the rcl argument parser compares whole argv entries.
  static std::vector<std::string> absolute_args(const char *slave_path) {
    return {
        "-r", "set_datum:=/xbot_driver_gps/set_datum",
        "-r", "xb_pose:=/xbot_driver_gps/xb_pose",
        "-p", "device_type:=serial",
        "-p", std::string("serial_port:=") + slave_path,
        "-p", "baudrate:=115200",
        "-p", "ubx_mode:=false",
        "-p", "mode:=absolute",
        // to_string gives 6 decimals (~0.1 m at these latitudes) — anchors and offsets
        // below carry tolerances of 5 cm against the SAME datum string, and the away/near
        // split is metres-wide, so the rounding cannot flip any assertion.
        "-p", std::string("datum_lat:=") + std::to_string(DATUM_A_LAT),
        "-p", std::string("datum_long:=") + std::to_string(DATUM_A_LON),
        "-p", std::string("datum_height:=") + std::to_string(DATUM_A_H),
    };
  }

  // Relative mode, no datum trio: main declares the trio only in the absolute branch
  // (:579-595), so has_datum stays false — that is what arms the named no-default branch.
  static std::vector<std::string> relative_args(const char *slave_path) {
    return {
        "-r", "set_datum:=/xbot_driver_gps/set_datum",
        "-r", "xb_pose:=/xbot_driver_gps/xb_pose",
        "-p", "device_type:=serial",
        "-p", std::string("serial_port:=") + slave_path,
        "-p", "baudrate:=115200",
        "-p", "ubx_mode:=false",
        "-p", "mode:=relative",
    };
  }

  void pump(const std::vector<std::string> &recs, std::atomic<bool> &stop) {
    // One record per 100 ms, lapped until stopped (gate-1 pump shape): the parser re-sees
    // the block ~every 400 ms, so every phase of the scenario has fresh fixes.
    while (!stop.load()) {
      for (const auto &r : recs) {
        if (stop.load()) break;
        ssize_t w = ::write(master, r.data(), r.size());
        (void)w;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
  }

  std::string log_text() {
    std::ifstream f(log_path);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
  }

  bool log_has_within(const std::string &needle, int timeout_ms) {
    for (int waited = 0; waited < timeout_ms; waited += 200) {
      if (log_text().find(needle) != std::string::npos) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return false;
  }

  void stop_and_reap() {
    if (pid <= 0) return;
    ::kill(pid, SIGINT);  // the supervisor path: rclcpp handler -> spin returns -> exit 0
    int st = 0;
    for (int i = 0; i < 100; ++i) {
      pid_t r = ::waitpid(pid, &st, WNOHANG);
      if (r == pid) { pid = -1; break; }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (pid > 0) { ::kill(pid, SIGKILL); ::waitpid(pid, &st, 0); pid = -1; }
    if (master >= 0) { ::close(master); master = -1; }
  }
};

// Poll helper: true once the sink's latest pose satisfies pred, within the timeout.
bool wait_pose(PoseSink &sink, bool (*pred)(const AbsolutePose &), AbsolutePose &out,
               int timeout_ms) {
  for (int waited = 0; waited < timeout_ms; waited += 50) {
    if (sink.latest(pred, out)) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return sink.latest(pred, out);
}

// One probe node, one spin thread; the client literal is mower_map's, verbatim.
struct Probe {
  rclcpp::Node::SharedPtr node;
  rclcpp::Client<SetDatumSrv>::SharedPtr client;
  rclcpp::Subscription<AbsolutePose>::SharedPtr pose_sub;
  rclcpp::executors::SingleThreadedExecutor ex;
  std::thread spin;
  PoseSink sink;

  void start() {
    node = rclcpp::Node::make_shared("datum_service_probe");
    // mower_map_service.cpp:1606 verbatim: root-ns relative literal, so it resolves to
    // /xbot_driver_gps/set_datum — the same wire name the launch remap lands the server
    // on. The pair joining HERE is the §3.3 proof; nothing in mower_map is touched.
    client = node->create_client<SetDatumSrv>("xbot_driver_gps/set_datum");
    // The consumer-half view of the launch-remapped xb_pose wire name.
    pose_sub = node->create_subscription<AbsolutePose>(
        "xbot_driver_gps/xb_pose", rclcpp::QoS(10),
        [this](const AbsolutePose &p) { sink.store(p); });
    ex.add_node(node);
    spin = std::thread([this] { ex.spin(); });
  }
  void stop() {
    ex.cancel();
    if (spin.joinable()) spin.join();
    pose_sub.reset();
    client.reset();
    node.reset();
  }
};

}  // namespace

class DatumService : public ::testing::Test {
 protected:
  void SetUp() override {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
};

// Legs A-C: the pair joins at the launch wire name; the CALL answers; the datum APPLIES
// (the ENU anchor moves to the called datum); revert_default answers and moves the anchor
// back. The fixture is the stream throughout.
TEST_F(DatumService, set_datum_call_answers_and_applies_on_the_running_node) {
  DriverProc proc;
  ASSERT_TRUE(proc.start("absolute", DriverProc::absolute_args));

  Probe probe;
  probe.start();

  // Leg A: the PAIR joins — the proof the review said was missing (endpoint lists
  // existed: raw/20:113, R4:86; the joined pair had never been asked).
  ASSERT_TRUE(probe.client->wait_for_service(std::chrono::seconds(20)))
      << "could not ask: the client literal 'xbot_driver_gps/set_datum' never met the "
         "server at the launch remap's wire name — discovery, remap, or node start broken";

  // Stream on: the datum fixture, pty, serial-mode node (task-71 constraint).
  const auto recs = from_records(fixture_path());
  ASSERT_GE(recs.size(), 3u) << "the committed 919B fixture must carry FROM records";
  std::atomic<bool> stop{false};
  std::thread pump([&] { proc.pump(recs, stop); });

  // Graph-warm discipline (launch/AGENTS.md): no call assertion until the stream itself
  // reached the parser and the pose is on the wire.
  AbsolutePose pre;
  ASSERT_TRUE(wait_pose(probe.sink, anyValid, pre, 30000))
      << "no valid xb_pose within 30 s of pumping the datum fixture (poses seen: "
      << probe.sink.count() << ")";
  ASSERT_TRUE(anchoredAwayFromFix(pre))
      << "pre-call ENU must be anchored on the startup datum A, not ~0: got x="
      << pre.pose.pose.position.x << " y=" << pre.pose.pose.position.y;
  EXPECT_NEAR(pre.pose.pose.position.z, FIX_ALT + FIX_GEOID - DATUM_A_H, 0.05)
      << "pos_u = alt + geoid - datum_u = 20.0 before the call";

  // Leg B: the CALL — round trip proven by the empty Response arriving; the branch and
  // its EFFECT are proven below by the state transition (see the header on why arrival
  // alone proves the round trip, not the branch).
  auto req = std::make_shared<SetDatumSrv::Request>();
  req->revert_default = false;
  req->latitude = FIX_LAT;             // datum := the fix itself -> ENU anchor ~0
  req->longitute = FIX_LON;           // the wire typo, verbatim (srv file, task-263)
  req->height = FIX_ALT + FIX_GEOID;  // datum_u := alt+geoid -> pos_u -> 0
  auto fut = probe.client->async_send_request(req);
  ASSERT_EQ(std::future_status::ready, fut.wait_for(std::chrono::seconds(5)))
      << "no SetDatumSrv round trip within 5 s — handler wedged or the pair broke "
         "mid-call";
  auto res = fut.get();
  ASSERT_NE(nullptr, res.get());

  // Datum APPLIED on the wire the product reads.
  AbsolutePose post;
  ASSERT_TRUE(wait_pose(probe.sink, anchoredOnFix, post, 30000))
      << "xb_pose never moved to the called datum (latest x="
      << post.pose.pose.position.x << " y=" << post.pose.pose.position.y
      << " z=" << post.pose.pose.position.z << ")";
  EXPECT_NEAR(post.pose.pose.position.z, 0.0, 0.05);

  // Leg C: revert_default round-trips (has_datum is true — the startup datum exists) and
  // the anchor moves back to datum A: response arrival + transition again pins the branch.
  auto rev = std::make_shared<SetDatumSrv::Request>();
  rev->revert_default = true;
  auto fut2 = probe.client->async_send_request(rev);
  ASSERT_EQ(std::future_status::ready, fut2.wait_for(std::chrono::seconds(5)))
      << "no revert_default round trip within 5 s";
  AbsolutePose back;
  ASSERT_TRUE(wait_pose(probe.sink, anchoredAwayFromFix, back, 30000))
      << "after revert_default the anchor must return to datum A";
  EXPECT_NEAR(back.pose.pose.position.x, pre.pose.pose.position.x, 0.05);
  EXPECT_NEAR(back.pose.pose.position.y, pre.pose.pose.position.y, 0.05);

  // The named handler lines are in the node's own screen log.
  EXPECT_TRUE(proc.log_has_within("Set datum", 10000))
      << "the named Set-datum INFO line is missing — log:\n"
      << proc.log_text().substr(0, 2000);
  EXPECT_TRUE(proc.log_has_within("Revert default datum", 10000));

  // No advertisement transition exists for datum_needs_set (service created once at
  // :617-618); assert persistence instead — the pair is still joined after three calls.
  EXPECT_TRUE(probe.client->wait_for_service(std::chrono::seconds(2)))
      << "the service stopped answering availability after the calls — an advertisement "
         "transition appeared where the source says there is none";

  stop.store(true);
  pump.join();
  proc.stop_and_reap();
  probe.stop();
}

// The named no-default branch, end to end — and the response-channel finding, kept as
// the measurement it came from. On the FIRST round of this file the assertion here
// encoded the ROS 1 contract ("setDatum returned false -> rclcpp sends no response") and
// FAILED (raw/45a): the empty response arrived anyway. Reading the pinned image's own
// rclcpp showed why: a `(header, req, res)` callback is bound as
// SharedPtrWithRequestHeaderCallback — return value dropped at binding — dispatch
// unconditionally returns the allocated Response (any_service_callback.hpp :176-186), and
// handle_request unconditionally sends it (service.hpp :472-480). So on Jazzy:
//   * every SetDatumSrv request gets a response, refused or not — asserted below, and it
//     is the regression tripwire if that ever changes;
//   * the refusal is observable ONLY in the node's named log line — asserted below;
//   * the wire cannot tell the branches apart (empty Response, no success field; the srv
//     is frozen by task-263). That non-discrimination goes to the coordinator as a
//     follow-up; this round records, it does not fix.
TEST_F(DatumService, revert_without_startup_datum_names_its_branch_response_arrives_anyway) {
  DriverProc proc;
  ASSERT_TRUE(proc.start("relative", DriverProc::relative_args));

  Probe probe;
  probe.start();
  ASSERT_TRUE(probe.client->wait_for_service(std::chrono::seconds(20)))
      << "could not ask: pair never joined (relative-mode node startup broken?)";

  auto rev = std::make_shared<SetDatumSrv::Request>();
  rev->revert_default = true;
  auto fut = probe.client->async_send_request(rev);
  // MEASURED fact, not an expectation inherited from ROS 1: the refused revert STILL
  // round-trips (the dying `return false` is dropped by rclcpp — see the block comment).
  ASSERT_EQ(std::future_status::ready, fut.wait_for(std::chrono::seconds(5)))
      << "the response channel changed shape: on this stack rclcpp sends the empty "
         "response even when setDatum returns false — if this now times out, a real "
         "behavior change landed and the finding above needs re-deriving";
  ASSERT_NE(nullptr, fut.get().get());

  // The branch itself is pinned by its named line — the ONLY discriminator left.
  EXPECT_TRUE(proc.log_has_within("No default datum to revert", 10000))
      << "the named no-default warning line never appeared — log:\n"
      << proc.log_text().substr(0, 2000);

  probe.stop();
  proc.stop_and_reap();
}
