// pose_mirror — epic-3 M2 (board task-160; PLAN-v2 §1 M2 "Behavior contract = plan §2
// steps 1–6 verbatim"; owner plan OpenMower-Gazebo.md §2).
//
// WHAT THIS NODE IS. The mower graph (mower_comms_sim + xbot_positioning + rsp) owns
// motion; this node mirrors the mower's APPLIED pose into a Gazebo model — kinematic
// only. Every clause below cites the contract line it implements.
//
//  step 1: the pose source is `/xbot_positioning/odom_3d_out` (nav_msgs/Odometry,
//          parent `map`, child `base_link`). The node never integrates velocity and
//          never forwards /cmd_vel to gz (there is no cmd_vel subscription at all).
//  step 2: "Use pose.pose directly after validating frames and quaternion. Use only one
//          pose source." -> frame gate (map/base_link), finite + non-zero quaternion
//          ("reject impossible" per board wording), no TF input, no second source.
//  step 3: "Wait for a valid pose, robot description and world create service. Spawn
//          entity `mower` ... Apply T_world_model = T_world_map × T_map_base_link at
//          spawn and every update. Default to identity world alignment." -> the model
//          loader (M2: completes `models/mower.sdf.in` resolution from the transient
//          robot_description; fails clearly if a requested mount is absent) + create
//          once, initial pose = composed pose, then compose+send every tick.
//  step 4: "Use a persistent Gazebo Transport client in the ROS node, sending
//          gz.msgs.Pose with name mower, XYZ and quaternion, checking the Boolean reply.
//          Start at 30 Hz, bound requests to one in flight and retain only the latest
//          pose. Avoid per-frame shell commands." -> one gz::transport::Node for the
//          process lifetime; in-flight flag; latest-pose mailbox; Boolean reply logged
//          on false.
//  step 5: "Check applied poses on the world pose stream against the sent poses,
//          accounting for the simulation step. A service reply alone is insufficient."
//          -> gz-transport subscription to /world/<w>/pose/info; verification numbers
//          (translation/yaw deltas vs the latest SENT pose) counted and exposed; the
//          Boolean reply is a diagnostic only, never the gate (U-4 rule instantiated).
//          "Keep Gazebo from publishing robot TF, odometry or /clock into ROS" -> no
//          ros_gz_bridge anywhere in M2; this node sends pose ROS->gz only; the gz
//          /clock read stays INSIDE the node (pairing stamp; never republished).
//  step 6: "Keep ROS wall time. Record the source ROS stamp for each applied pose
//          alongside Gazebo simulation time from world state. ... Clear the history on
//          pause, reset or time reversal. After server restart, rediscover the entity,
//          recreate it if missing and resume at the current pose. Let the mower
//          simulation continue independently." -> ROS stamps kept; the applied-pose
//          pair (ROS-stamped + gz-sim-stamped) is published; gz sim-time reversal or a
//          pose-stream gap clears history; entity absence triggers rediscovery +
//          recreate at the CURRENT pose; nothing here ever blocks the mower graph.
//
// DEVIATION recorded (board launch line said "spawn (ros_gz_sim create ...)"): plan §2
// step 3 makes the NODE wait for a VALID POSE before spawn and apply T "at spawn",
// which a plain create node cannot do (it would spawn at a launch-time pose). The
// spawn therefore goes through the same UserCommands create service ros_gz_sim create
// wraps, inside this node; the M1 root-cause lesson (a model needs an <inertial>) is
// carried in models/mower.sdf.in. Recorded in FINDINGS §6, not silent.

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <functional>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/clock.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include "mower_gazebo/pose_geometry.hpp"
#include "mower_gazebo/presence.hpp"

using namespace std::chrono_literals;

namespace mower_gazebo
{

/// One sent pose: what we asked gz to apply, with the ROS-side identity of the input
/// that produced it (step 6 pairing: ROS stamp recorded per applied pose).
struct SentPose
{
  uint64_t seq{0};
  rclcpp::Time ros_stamp;          // stamp of the odom sample this pose came from
  std::chrono::steady_clock::time_point sent_wall;
  Pose6 pose;                      // world-model pose (already composed)
};

class PoseMirror : public rclcpp::Node
{
public:
  PoseMirror()
  : Node("pose_mirror")
  {
    // ROS wall time (step 6 "Keep ROS wall time"): the node NEVER sets use_sim_time and
    // nothing bridges gz /clock into DDS (wall posture per PLAN-v2 §1 M2 row).
    odom_topic_ = declare_parameter<std::string>(
      "odom_topic", "/xbot_positioning/odom_3d_out");
    world_ = declare_parameter<std::string>("world_name", "obstacles");
    model_name_ = declare_parameter<std::string>("model_name", "mower");
    rate_hz_ = declare_parameter<double>("rate_hz", 30.0);   // step 4 "Start at 30 Hz"
    // step 3 "Default to identity world alignment. For a distant map origin choose one
    // fixed offset and apply it to obstacles too": the offset lives HERE as parameters;
    // the SAME constant must be given to any world-baking tool (M6 carries the rule).
    // Identity default = all zeros.
    tx_ = declare_parameter<double>("t_world_map_x", 0.0);
    ty_ = declare_parameter<double>("t_world_map_y", 0.0);
    // World z datum vs the MAP z datum (raw/47 PRODUCT boot forensics): a profile that
    // carries site elevation in the map z (bench/field localization: ~30 m at the bench
    // profile) spawns the model that far above the world ground under a verbatim z-mirror.
    // The knob is the existing t_world_map_z parameter; its DEFAULT reads
    // OM_GZ_T_WORLD_MAP_Z (explicit env the profile sets, documented in README).
    // DEFAULT 0.0 stands, per the owner refinement of board task-165 (2026-12-28,
    // superseding the earlier "-0.5 pairing" draft): in the DEFAULT posture the world
    // floor IS the map floor. The mower is ASSERTED half a metre up (launch-tree
    // OM_SIM_INITIAL_POSE_Z default +0.5), free-drops under the collision contacts and
    // RESTS flush — physics-owned z, see the tick() comment; the drop-then-rest is the
    // owner-visible proof (acceptance/T165 leg1). The knob is only for a built world
    // whose floor differs from the map plane:
    //   OM_GZ_T_WORLD_MAP_Z = (world floor height in map frame) − sim start z
    // bounds the fall by asserting the mower flush on THAT floor (M6 geojson-built
    // world: difference 0 -> the knob stays 0.0). The bench pair stays explicit:
    // OM_SIM_INITIAL_POSE_Z=30.0 + OM_GZ_T_WORLD_MAP_Z=-30.0 (raw/47 forensics: the
    // site elevation rides in the map z; composed z lands flush on the built floor).
    double tz_default = 0.0;
    if (const char * e = std::getenv("OM_GZ_T_WORLD_MAP_Z")) {
      tz_default = std::strtod(e, nullptr);
    }
    tz_ = declare_parameter<double>("t_world_map_z", tz_default);
    yaw_off_ = declare_parameter<double>("t_world_map_yaw", 0.0);
    // M3a: the five ToF mounts are the default request (PLAN-v2 §1 M3: five depth-camera
    // blocks at tof_0..4); `sensors:=""` opts out (and is the watchdog negative-control
    // seam together with model_template). Mount ids are validated against the ACTIVE
    // robot_description — absent mount = named refusal (M2 mechanism).
    sensors_raw_ = declare_parameter<std::string>("sensors", "0,1,2,3,4");
    template_path_ = declare_parameter<std::string>("model_template", "");
    // Sensor config — PLAN-v2 §6 amendment (VL53L9CX class): 54×42 zones, hfov 55°,
    // clip near 0.05 / far = range_max 9.0, update_rate 10 Hz. Pin reality (raw/09):
    // gz derives vfov from hfov × aspect — measured 44.08° at 54×42/55°; recorded as
    // sim idealization, NOT re-tuned here.
    tof_w_ = declare_parameter<int>("tof_width", 54);
    tof_h_ = declare_parameter<int>("tof_height", 42);
    tof_hfov_ = declare_parameter<double>("tof_hfov", 0.9599);
    tof_near_ = declare_parameter<double>("tof_near_clip", 0.05);
    tof_far_ = declare_parameter<double>("tof_range_max", 9.0);
    tof_rate_ = declare_parameter<double>("tof_update_rate", 10.0);
    // World-contact rest offset (M3a Option B): +0.025 = the chassis_collision box's
    // bottom below the link origin (0.25/2 − 0.1); measured flush-hold at exactly this
    // z (raw/17 spread=0.00000) and free-settle convergence to it (raw/04, raw/16).
    // Set 0 for a world whose ground datum differs (carry the datum in t_world_map_z).
    z_rest_offset_ = declare_parameter<double>("z_rest_offset", 0.025);
    // F-6 watchdog (R160 carry): consecutive LIVE-stream batches without the entity
    // before the absence is declared (30 Hz pose/info default => ~1 s). NOTE lint-
    // measured (raw/12): declare_parameter<int> yields int64_t at this pin — max<> typed.
    presence_threshold_ = static_cast<std::uint64_t>(
      std::max<long>(2, declare_parameter<int>("presence_absent_batches", 30)));
    absence_.threshold = presence_threshold_;
    verify_xy_tol_ = declare_parameter<double>("verify_xy_tol", 0.05);
    verify_yaw_tol_ = declare_parameter<double>("verify_yaw_tol", 0.08);
    z_assert_tol_ = declare_parameter<double>("z_assert_tol", 0.05);

    // -- ROS side subscriptions (step 1/2/3 inputs only) --------------------------
    auto qos_transient = rclcpp::QoS(1).transient_local().reliable();
    rd_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", qos_transient,
      std::bind(&PoseMirror::on_robot_description, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(10),
      std::bind(&PoseMirror::on_odom, this, std::placeholders::_1));

    // -- ROS side publishers (expose applied poses / readiness / age — OpenMower-
    //    Gazebo §1 table: pose_mirror "Send absolute poses, verify applied state and
    //    expose readiness and age for sensor publication"; D-10: these rows belong to
    //    the gazebo-ON expectation set, epic-side, not to the pinned gazebo-OFF lists)
    applied_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "~/applied_pose", rclcpp::QoS(10));
    applied_gz_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "~/applied_pose_gz", rclcpp::QoS(10));   // same pose, header stamped with gz SIM time
    ready_pub_ = create_publisher<std_msgs::msg::Bool>("~/ready", rclcpp::QoS(1));
    age_pub_ = create_publisher<std_msgs::msg::Float64>("~/applied_pose_age", rclcpp::QoS(1));
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", rclcpp::QoS(1));

    // -- persistent gz transport client (step 4) ----------------------------------
    const std::string ns = "/world/" + world_;
    set_pose_svc_ = ns + "/set_pose";
    create_svc_ = ns + "/create";
    pose_info_topic_ = ns + "/pose/info";
    if (!gznode_.Subscribe(pose_info_topic_, &PoseMirror::on_pose_info_gz, this)) {
      RCLCPP_WARN(get_logger(), "gz subscribe %s failed now — the scene broadcaster may start "
        "later; the stream gate stays closed until messages arrive", pose_info_topic_.c_str());
    }
    gznode_.Subscribe("/clock", &PoseMirror::on_clock_gz, this);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(1.0, rate_hz_))),
      std::bind(&PoseMirror::tick, this));
    status_timer_ = create_wall_timer(200ms, std::bind(&PoseMirror::publish_status, this));

    RCLCPP_INFO(get_logger(),
      "pose_mirror up: source=%s world=%s model=%s rate=%.1fHz "
      "T_world_map=(%.2f,%.2f,%.2f,yaw %.3f) [kinematic mirror; no cmd_vel sub; "
      "no TF/odom/clock inbound from gz]",
      odom_topic_.c_str(), world_.c_str(), model_name_.c_str(), rate_hz_,
      tx_, ty_, tz_, yaw_off_);
  }

private:
  // ---- inputs ------------------------------------------------------------------
  void on_robot_description(const std_msgs::msg::String::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(mu_);
    robot_description_ = msg->data;
    if (!urdf_valid_) {
      RCLCPP_INFO(get_logger(), "robot_description received (%zu bytes)", msg->data.size());
    }
    urdf_valid_ = true;
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(mu_);
    odom_rx_++;
    // step 2 "validating frames": plan §2.1 pins parent `map`, child `base_link` for
    // THIS publisher ("The C++ publisher specifies parent map and child base_link");
    // different frames = different graph — refuse rather than mirror into the unknown.
    if (msg->header.frame_id != "map" || msg->child_frame_id != "base_link") {
      odom_rejected_frame_++;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "rejected odom sample: frames (%s -> %s), required (map -> base_link)",
        msg->header.frame_id.c_str(), msg->child_frame_id.c_str());
      return;
    }
    Pose6 p;
    p.x = msg->pose.pose.position.x;
    p.y = msg->pose.pose.position.y;
    p.z = msg->pose.pose.position.z;
    p.qx = msg->pose.pose.orientation.x;
    p.qy = msg->pose.pose.orientation.y;
    p.qz = msg->pose.pose.orientation.z;
    p.qw = msg->pose.pose.orientation.w;
    if (!all_finite(p)) {   // "reject impossible" (board wording for plan step 2)
      odom_rejected_bad_++;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "rejected odom sample: non-finite pose");
      return;
    }
    if (!normalize_quaternion(p)) {
      odom_rejected_bad_++;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "rejected odom sample: zero-norm quaternion");
      return;
    }
    latest_odom_ = p;
    latest_odom_stamp_ = rclcpp::Time(msg->header.stamp);
    odom_seen_ = true;
  }

  // ---- gz side stream (step 5: verification on the world pose stream) ----------
  void on_pose_info_gz(const gz::msgs::Pose_V & msg)
  {
    std::lock_guard<std::mutex> lk(mu_);
    gz_stream_msgs_++;
    last_pose_info_ = std::chrono::steady_clock::now();
    double sim_now = gz_sim_time_;
    if (msg.has_header()) {
      sim_now = static_cast<double>(msg.header().stamp().sec()) +
        1e-9 * static_cast<double>(msg.header().stamp().nsec());
    }
    bool batch_seen = false;
    for (const auto & p : msg.pose()) {
      if (p.name() != model_name_) {
        continue;
      }
      batch_seen = true;   // F-6: per-BATCH state; the old sticky `entity_seen_in_stream_
                           // = true` here was the dead-member defect (R160 F-6) — the
                           // member is now written once per batch below, honestly.
      entity_last_seen_wall_ = std::chrono::steady_clock::now();   // unconfirmed-create gate
      Pose6 a{p.position().x(), p.position().y(), p.position().z(),
        p.orientation().x(), p.orientation().y(), p.orientation().z(), p.orientation().w()};
      if (!applied_seen_) {
        first_stream_seen_wall_ = std::chrono::steady_clock::now();   // assert budget anchor
      }
      applied_seen_ = true;
      applied_now_ = a;
      applied_sim_time_ = sim_now;
      // Verify against the latest SENT pose "accounting for the simulation step":
      // XY + yaw carry the kinematic contract; z is deliberately NOT matched (the
      // settling debt: a no-collision dynamic body sags between re-asserts — z
      // delta is MEASURED and reported, see FINDINGS §6 debt record).
      if (!history_.empty()) {
        const SentPose & sp = history_.back();
        const double dxy = std::hypot(a.x - sp.pose.x, a.y - sp.pose.y);
        const double dyaw = std::fabs(wrap_pi(yaw_of(a) - yaw_of(sp.pose)));
        const double dz = std::fabs(a.z - sp.pose.z);
        verify_seen_++;
        last_verify_dxy_ = dxy;
        last_verify_dyaw_ = dyaw;
        last_verify_dz_ = dz;
        if (dxy <= verify_xy_tol_ && dyaw <= verify_yaw_tol_) {
          verify_match_++;
          verify_streak_++;
        } else {
          verify_mismatch_++;
          verify_streak_ = 0;
        }
        if (dz > max_dz_observed_) {
          max_dz_observed_ = dz;
        }
        // step 6 pairing: publish the applied pose under the ROS stamp of the latest
        // SENT pose at or before this sample — the same at-or-before rule the M3
        // cloud adapter will use for depth frames.
        geometry_msgs::msg::PoseStamped ros_form;
        ros_form.header.frame_id = "map";
        ros_form.header.stamp = sp.ros_stamp;
        ros_form.pose.position.x = a.x;
        ros_form.pose.position.y = a.y;
        ros_form.pose.position.z = a.z;
        ros_form.pose.orientation.x = a.qx;
        ros_form.pose.orientation.y = a.qy;
        ros_form.pose.orientation.z = a.qz;
        ros_form.pose.orientation.w = a.qw;
        applied_pub_->publish(ros_form);
        geometry_msgs::msg::PoseStamped gz_form = ros_form;
        const double secs = std::floor(sim_now);
        gz_form.header.stamp = rclcpp::Time(
          static_cast<int64_t>(secs * 1e9) + static_cast<int64_t>((sim_now - secs) * 1e9),
          RCL_ROS_TIME);
        applied_gz_pub_->publish(gz_form);
        applied_pair_published_++;
        last_lag_ms_ = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - sp.sent_wall).count();
        if (last_lag_ms_ > max_lag_ms_) {
          max_lag_ms_ = last_lag_ms_;
        }
      }
      break;
    }

    // ---- F-6 presence watchdog (R160 carry, board task-164) ----
    // The M2 watchdog only keys on stream SILENCE; a live stream that simply does not
    // carry our entity (refused create, mid-run delete, wrong model name) was invisible.
    // This batch is live by construction — feed the pure tracker (gtest-covered in
    // include/mower_gazebo/presence.hpp) and act on the crossing edge.
    entity_seen_in_stream_ = batch_seen;
    if (model_created_) {
      if (absence_.on_batch(true, batch_seen)) {
        RCLCPP_WARN(get_logger(),
          "watchdog: model '%s' ABSENT from the LIVE pose stream for %llu batches "
          "(creates=%llu refusals=%llu) — treating it as gone; recreating at the current pose "
          "(R160 F-6: create-refusal surfaces HERE, not only as a climbing setpose_fail)",
          model_name_.c_str(), static_cast<unsigned long long>(absence_.absent_streak),
          static_cast<unsigned long long>(create_count_),
          static_cast<unsigned long long>(absence_.create_refusals));
        model_created_ = false;   // next ensure_spawned_locked re-creates (throttled)
        history_.clear();         // step 6 history rule applies to a gone entity too
      }
    } else {
      absence_.absent_streak = 0;  // not ours to judge until we believe it is created
    }
  }

  void on_clock_gz(const gz::msgs::Clock & clk)
  {
    std::lock_guard<std::mutex> lk(mu_);
    const double t = static_cast<double>(clk.sim().sec()) +
      1e-9 * static_cast<double>(clk.sim().nsec());
    if (gz_sim_time_set_ && t + 1e-6 < gz_sim_time_) {
      // step 6: "Clear the history on pause, reset or time reversal."
      history_.clear();
      RCLCPP_INFO(get_logger(),
        "gz sim time reversal detected (%.3f -> %.3f): applied-pose history cleared",
        gz_sim_time_, t);
    }
    gz_sim_time_ = t;
    gz_sim_time_set_ = true;
  }

  // ---- model loader (PLAN-v2 §1 M2: "model loader completing models/mower.sdf.in
  //      resolution from the transient robot_description ... fail clearly if a
  //      requested mount is absent"; OpenMower-Gazebo §3 landmark: "Read the
  //      transient-local robot_description from the existing robot_state_publisher") --
  bool render_model(std::string & out_sdf, std::string & why_not)
  {
    // Template resolution: parameter wins; else the package share dir (the product
    // launch always sources the environment, so the share index resolves — R3 rule).
    std::string path = template_path_;
    if (path.empty()) {
      try {
        path = ament_index_cpp::get_package_share_directory("mower_gazebo") + "/models/mower.sdf.in";
      } catch (const std::exception & e) {
        why_not = std::string("cannot locate the mower_gazebo share dir: ") + e.what();
        return false;
      }
    }
    std::ifstream f(path);
    if (!f) {
      why_not = "model template absent: " + path + " (the launch requested this mount; file not found)";
      return false;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    std::string tmpl = ss.str();

    // "Resolve active URDF mounts": every id in the launch `sensors` set must exist as
    // a base_to_tof_<i> fixed joint in the ACTIVE robot description — fail clearly if a
    // requested mount is absent (verbatim plan obligation; M2 requests none, so the
    // check is vacuous today but the mechanism lands with its first use).
    if (!requested_mounts_ok(robot_description_, why_not)) {
      return false;
    }

    if (tmpl.find("__MODEL_POSE__") == std::string::npos) {
      why_not = "model template malformed: __MODEL_POSE__ sentinel missing in " + path;
      return false;
    }
    size_t pos;
    while ((pos = tmpl.find("__MODEL_POSE__")) != std::string::npos) {
      tmpl.replace(pos, std::string("__MODEL_POSE__").size(), initial_pose_string_);
    }

    // M3a sensor injection (PLAN-v2 §1 M3 "model-template sensor injection"): blocks are
    // rendered at the base_to_tof_<i> origins of the ACTIVE robot_description; a mount
    // whose origin does not parse is a NAMED refusal, not a silent drop. sensors:=""
    // opts the operator out — the placeholder is then emptied (still-valid SDF).
    if (!sensors_raw_.empty() && tmpl.find("__TOF_SENSORS__") == std::string::npos) {
      why_not = "sensors requested (" + sensors_raw_ + ") but the template has no "
        "__TOF_SENSORS__ sentinel — refusing rather than spawning sensor-blind";
      return false;
    }
    if (!sensors_raw_.empty()) {
      std::string blocks, serr;
      if (!render_tof_sensor_blocks(robot_description_, blocks, serr)) {
        why_not = serr;
        return false;
      }
      size_t p2;
      while ((p2 = tmpl.find("__TOF_SENSORS__")) != std::string::npos) {
        tmpl.replace(p2, std::string("__TOF_SENSORS__").size(), blocks);
      }
    } else {
      size_t p2;
      while ((p2 = tmpl.find("__TOF_SENSORS__")) != std::string::npos) {
        tmpl.replace(p2, std::string("__TOF_SENSORS__").size(), std::string());
      }
    }
    out_sdf = tmpl;
    return true;
  }

  static std::vector<int> parse_mounts(const std::string & raw)
  {
    std::vector<int> req;
    std::stringstream ss(raw);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      if (!tok.empty()) {
        try {
          req.push_back(std::stoi(tok));
        } catch (...) {
          // malformed token: request it as -1 so the clear failure below fires
          req.push_back(-1);
        }
      }
    }
    return req;
  }

  bool requested_mounts_ok(const std::string & urdf, std::string & why_not) const
  {
    const std::vector<int> req = parse_mounts(sensors_raw_);
    for (const int i : req) {
      const std::string joint = "<joint name=\"base_to_tof_" + std::to_string(i) + "\"";
      if (urdf.find(joint) == std::string::npos) {
        std::ostringstream os;
        os << "requested mount tof_" << i << " is absent from the active robot_description "
           "(no base_to_tof_" << i << " joint) — refusing to spawn";
        why_not = os.str();
        return false;
      }
    }
    return true;
  }

  /// Origin of one fixed joint in the ACTIVE robot_description, as SDF pose text
  /// "x y z roll pitch yaw". Deliberately string-scanned: the package declares no XML
  /// dependency and the loader's contract (M2) is to LOOK at the active description and
  /// fail clearly — a joint/origin that does not parse names itself rather than spawning
  /// a sensor at the wrong transform.
  static bool urdf_joint_origin(const std::string & urdf, const std::string & joint,
    std::string & pose_txt, std::string & why_not)
  {
    const std::string jtag = "<joint name=\"" + joint + "\"";
    const size_t j = urdf.find(jtag);
    if (j == std::string::npos) {
      std::ostringstream os; os << "joint " << joint << " absent from robot_description";
      why_not = os.str();
      return false;
    }
    size_t je = urdf.find("</joint>", j);
    const std::string jblk = urdf.substr(j, je == std::string::npos ? std::string::npos : je - j);
    const size_t o = jblk.find("<origin");
    if (o == std::string::npos) {
      std::ostringstream os; os << "joint " << joint << " carries no <origin>";
      why_not = os.str();
      return false;
    }
    const size_t oe = jblk.find('>', o);
    const std::string tag = jblk.substr(o, oe == std::string::npos ? std::string::npos : oe - o);
    auto read3 = [&tag](const char * attr, double * out) {
      const std::string key = std::string(attr) + "=\"";
      const size_t a = tag.find(key);
      if (a == std::string::npos) {
        return false;
      }
      const size_t q = tag.find('"', a + key.size());
      if (q == std::string::npos) {
        return false;
      }
      std::istringstream is(tag.substr(a + key.size(), q - (a + key.size())));
      return static_cast<bool>(is >> out[0] >> out[1] >> out[2]);
    };
    double xyz[3], rpy[3];
    if (!read3("xyz", xyz) || !read3("rpy", rpy)) {
      std::ostringstream os; os << "joint " << joint
        << " <origin> missing or malformed (need xyz=\"a b c\" rpy=\"A B C\")";
      why_not = os.str();
      return false;
    }
    std::ostringstream os;
    os.precision(9);
    os << xyz[0] << ' ' << xyz[1] << ' ' << xyz[2] << ' '
       << rpy[0] << ' ' << rpy[1] << ' ' << rpy[2];
    pose_txt = os.str();
    return true;
  }

  /// The five (or N) depth-camera blocks for the requested mounts — geometry at the
  /// URDF-resolved origins, config from the node parameters (PLAN-v2 §6 amendment;
  /// sensor TYPE and topic defaults measured at the pin: acceptance/T164 raw/09 —
  /// type="depth" publishes <...>/depth_image + sibling /depth_image/points).
  bool render_tof_sensor_blocks(const std::string & urdf, std::string & out,
    std::string & why_not) const
  {
    std::ostringstream os;
    for (const int i : parse_mounts(sensors_raw_)) {
      std::string pose_txt;
      if (!urdf_joint_origin(urdf, "base_to_tof_" + std::to_string(i), pose_txt, why_not)) {
        return false;
      }
      os << "<sensor name=\"tof_" << i << "\" type=\"depth\">\n"
         << "  <pose>" << pose_txt << "</pose>\n"
         << "  <update_rate>" << tof_rate_ << "</update_rate>\n"
         << "  <camera>\n"
         << "    <horizontal_fov>" << tof_hfov_ << "</horizontal_fov>\n"
         << "    <image><width>" << tof_w_ << "</width><height>" << tof_h_
         << "</height><format>R_FLOAT32</format></image>\n"
         << "    <clip><near>" << tof_near_ << "</near><far>" << tof_far_ << "</far></clip>\n"
         << "  </camera>\n"
         << "</sensor>\n";
    }
    out = os.str();
    return true;
  }

  void ensure_spawned_locked()
  {
    if (model_created_) {
      return;
    }
    if (!odom_seen_ || !urdf_valid_) {
      return;   // step 3: wait for a valid pose AND a robot description
    }
    // M3a create-attempt throttle (T160 raw/30 measured a "creates=6 mini-storm" boot at
    // the 30 Hz tick): presence is judged on the stream, so re-creating at ~2 Hz is
    // plenty and a refused definition stops hammering the server.
    const auto now = std::chrono::steady_clock::now();
    if (create_attempt_seen_ &&
      now - last_create_attempt_ < std::chrono::milliseconds(500)) {
      return;
    }
    create_attempt_seen_ = true;
    last_create_attempt_ = now;
    // create-service discovery (UserCommands): ask gz rather than assume — the world
    // server may still be coming up. (Shape measured against the vendored transport-13
    // Node.hh in the twin — the insurance build leg raw/12 caught two API guesses and
    // the fixes below follow the header, not memory: ServiceInfo -> vector<ServicePublisher>,
    // blocking Request -> (topic, req, timeout, reply, result), async Request -> a NAMED
    // std::function lvalue, EntityFactory msgs-10 -> oneof {sdf,...}, no `from_string`.)
    std::vector<gz::transport::ServicePublisher> pubs;
    gznode_.ServiceInfo(create_svc_, pubs);
    if (pubs.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "create service %s not advertised yet (world server not up?)", create_svc_.c_str());
      return;
    }
    // composed spawn pose (step 3 "Apply ... at spawn"): T_world_map × T_map_base_link.
    // World-contact posture (M3a Option B, owner ruling + lead jitter ruling; z
    // authority refined by task-165 owner order 2026-12-28 — see tick()): the SPAWN
    // (and any set_pose before the entity's first stream sample) carries z_rest_offset_
    // ON TOP of the composed z — the asserted plane is flush-biased, never penetrating:
    // the graph's base_link frame sits ON the ground plane (map z≈0, planar odometry),
    // while the model's chassis_collision bottom sits 0.025 BELOW the link origin
    // (box 0.60×0.60×0.25 at local 0 0 0.1 → z range [−0.025, +0.225]). Commanding
    // z=0 un-offset would put the box 25 mm INTO the ground — measured history:
    // acceptance/T164 raw/16 PHASE B (24 mm penetration while a z=0 stream pinned it),
    // raw/17 (flush +0.025 holds DEAD FLAT, n=2297 spread=0.00000), raw/04/raw/16 A
    // (free-settle converges to +0.025, no bounce). Once the entity streams, the
    // mirror stops asserting z at all (physics owns it — the default mower free-drops
    // from its claimed height and rests flush); the offset keeps the ASSERTION honest
    // (worlds with a different ground datum set it to 0 and carry the datum in
    // t_world_map_z).
    const Pose6 composed = compose(world_map(), latest_odom_);
    Pose6 spawn = composed;
    spawn.z += z_rest_offset_;
    initial_pose_string_ = pose_string(spawn);
    std::string sdf, why_not;
    if (!render_model(sdf, why_not)) {
      RCLCPP_ERROR(get_logger(), "model loader: %s", why_not.c_str());
      return;
    }
    gz::msgs::EntityFactory req;
    req.set_name(model_name_);
    req.set_sdf(sdf);   // msgs-10 EntityFactory: oneof from { sdf | sdf_filename | model |
                        // light | clone_name } — set_sdf selects the string branch; there is
                        // no `from_string` bool at this pin (measured proto, raw/12 leg).
    gz::msgs::Boolean reply;
    bool reply_ok = false;
    const bool called = gznode_.Request<gz::msgs::EntityFactory, gz::msgs::Boolean>(
      create_svc_, req, 2000u, reply, reply_ok);
    if (!called || !reply_ok || !reply.data()) {
      // U-5 root-cause lesson kept: `create` can answer while the server errors — the
      // pose STREAM, not this reply, is the presence gate (step 5 / U-4).
      absence_.note_create_refusal();   // F-6: counted, exposed in ~/status; the absence
                                        // watchdog edge is what surfaces it operationally
      RCLCPP_WARN(get_logger(), "create call %s (reply=%d; refusals=%llu) — presence is judged "
        "on the pose stream, and the F-6 watchdog re-drives create from the absence edge",
        called ? "returned" : "timed out", static_cast<int>(reply.data()),
        static_cast<unsigned long long>(absence_.create_refusals));
    }
    model_created_ = true;   // optimistic; the stream watchdog below re-creates if absent
    create_sent_wall_ = std::chrono::steady_clock::now();   // stream-confirmation deadline
    create_count_++;
    RCLCPP_INFO(get_logger(), "spawn requested for model '%s' at pose [%s] via %s "
      "(attempt #%llu); presence is judged ONLY by the pose stream (U-4)",
      model_name_.c_str(), initial_pose_string_.c_str(), create_svc_.c_str(),
      static_cast<unsigned long long>(create_count_));
  }

  // ---- per-tick mirror loop (step 4) ---------------------------------------------
  void tick()
  {
    std::lock_guard<std::mutex> lk(mu_);
    const auto now = std::chrono::steady_clock::now();

    // restart/rediscovery handling (step 6): the stream goes quiet, or mower samples
    // stop while we believed the entity existed => treat it as gone and recreate at
    // the CURRENT pose ("resume at the current pose").
    if (model_created_) {
      const bool stream_dead = (now - last_pose_info_ > 2s);
      if (stream_dead) {
        RCLCPP_WARN(get_logger(), "pose stream silent > 2 s — treating the entity as absent "
          "(server restart?), will rediscover and recreate at the current pose");
        model_created_ = false;
        entity_seen_in_stream_ = false;
        z_assert_done_ = false;      // resume re-asserts at the CURRENT odom plane (task-165)
        absence_.absent_streak = 0;  // silence is NOT absence — the death path owns this
        history_.clear();   // "clear the history on pause, reset"
      }
    }

    // UNCONFIRMED-CREATE RELEASE (raw/67/69 arc: after a remove, the re-drive fired but
    // STOPPED after ~2 attempts — the optimistic model_created_ latch never released a
    // second time, and the world stopped honouring EntityFactory post-load at this pin,
    // raw/70). U-4 says the pose stream is the presence gate: a create the stream never
    // confirms must keep re-driving (2 s cadence, throttled WARN), not die quietly.
    if (model_created_ && entity_last_seen_wall_ < create_sent_wall_ &&
      std::chrono::steady_clock::now() - create_sent_wall_ > std::chrono::seconds(3)) {
      model_created_ = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
        "create unconfirmed on the pose stream (> 3 s) — re-driving; the stream is the "
        "only presence gate (U-4). Persistent while the entity never appears.");
    }

    ensure_spawned_locked();
    if (!model_created_ || !odom_seen_) {
      return;
    }

    if (in_flight_) {
      // LOST-REPLY GUARD (raw/47: a five-camera world load answers create/set_pose
      // late; if the callback never fires the one-in-flight latch would deadlock the
      // mirror forever — the model free-drifts and the x/y exactness gate dies).
      if (std::chrono::steady_clock::now() - in_flight_since_ > std::chrono::milliseconds(2000)) {
        in_flight_ = false;
        setpose_timeouts_++;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "set_pose reply never arrived (in flight > 2 s) — releasing the latch "
          "(lost-reply guard; timeouts=%llu)", static_cast<unsigned long long>(setpose_timeouts_));
      } else {
        // step 4 "bound requests to one in flight and retain only the latest pose":
        // a newer odom simply overwrites the mailbox — count that as a frame the wire
        // dropped (the `dropped` column of the M2 lag table).
        dropped_overwrite_++;
        return;
      }
    }

    const Pose6 composed = compose(world_map(), latest_odom_);
    // Z AUTHORITY (task-165, owner refinement 2026-12-28 — supersedes the M3a
    // flush-plane pin of raw/16/17): XY + yaw stay kinematic — the exact M2 contract
    // is untouched — but z is ASSERT-then-RELEASE: command the claimed plane
    // (odom z + datum + z_rest_offset; +0.525 at the default start z +0.5) through the
    // proven set_pose path until the stream CONFIRMS the model at that plane (within
    // z_assert_tol), then hand z to physics — the model free-drops and contacts rest it
    // flush: the owner-visible "drops half a metre and rests" (acceptance/T165).
    // MEASURED why the assertion cannot ride create: at this pin the model's first
    // stream sample is ALREADY at the floor plane (~0.021) while the spawn line said
    // 0.525 (T165 raw/20/21, capture started at launch t=0) — the SDF <pose> branch of
    // EntityFactory does not land the assertion here; what M3a read as "spawned at
    // 30 m" (raw/47) was that era's every-tick z-PIN teleporting, not create. A
    // one-way latch keeps the hand-off honest: re-asserting during the fall would
    // fight physics (T164 raw/16 PHASE B's forced-plane pathology), and if the world
    // never confirms the plane within the budget we hand off anyway with a WARN —
    // the 40 s budget is SIZED FOR THE BOOT STORM (measured T165 raw/33/35: a
    // five-camera world answers create late and UserCommands serializes its queue —
    // 6-9 create retries each block ~2 s, and pose_mirror's own gz subscription
    // only matches once the world is fully loaded; an 8 s budget expired INSIDE the
    // storm before any assert send was processed).
    // launch survives, the numbers stay on the record. The latch resets when the
    // stream dies (resume re-asserts at the CURRENT odom plane, step 6 "resume at the
    // current pose").
    const double assert_z = composed.z + z_rest_offset_;
    const bool stream_live = applied_seen_ &&
      std::chrono::steady_clock::now() - last_pose_info_ <= 2s;
    double z_cmd = assert_z;
    if (!z_assert_done_) {
      if (stream_live && std::fabs(applied_now_.z - assert_z) <= z_assert_tol_) {
        z_assert_done_ = true;              // the world accepted the assertion
        RCLCPP_INFO(get_logger(), "z-assert CONFIRMED: stream z=%f at commanded plane "
          "%f (tol %f) — physics owns z from here", applied_now_.z, assert_z, z_assert_tol_);
      } else if (stream_live &&
        std::chrono::steady_clock::now() - first_stream_seen_wall_ > std::chrono::seconds(40)) {
        z_assert_done_ = true;              // refusal class: hand off with the record
        RCLCPP_WARN(get_logger(), "asserted plane %f never confirmed by the stream (model "
          "streams %f, asserted-sent=%llu) — handing z to physics anyway (assert budget "
          "40 s; check set_pose refusals / create storm)",
          assert_z, applied_now_.z, static_cast<unsigned long long>(z_assert_sends_));
      }
      ++z_assert_sends_;
      if (z_assert_sends_ == 1 || (z_assert_sends_ % 30) == 0) {
        RCLCPP_INFO(get_logger(), "z-assert phase: stream z=%f -> commanding %f "
          "(send #%llu, stream_live=%d, stream_seen_age=%.2fs)", applied_now_.z, assert_z,
          static_cast<unsigned long long>(z_assert_sends_), static_cast<int>(stream_live),
          applied_seen_ ? std::chrono::duration<double>(
            std::chrono::steady_clock::now() - last_pose_info_).count() : -1.0);
      }
    }
    if (z_assert_done_ && stream_live) {
      z_cmd = applied_now_.z;               // physics-owned
    }
    gz::msgs::Pose msg;
    msg.set_name(model_name_);
    msg.mutable_position()->set_x(composed.x);
    msg.mutable_position()->set_y(composed.y);
    msg.mutable_position()->set_z(z_cmd);  // physics-owned after first live sample
    msg.mutable_orientation()->set_x(composed.qx);
    msg.mutable_orientation()->set_y(composed.qy);
    msg.mutable_orientation()->set_z(composed.qz);
    msg.mutable_orientation()->set_w(composed.qw);

    SentPose sp;
    sp.seq = ++sent_seq_;
    sp.ros_stamp = latest_odom_stamp_;
    sp.sent_wall = now;
    sp.pose = composed;
    sp.pose.z = z_cmd;             // history stores what was ACTUALLY commanded —
                                   // the dz report stays a true physical residual
                                   // (verification itself judges XY+yaw only; z was
                                   // never a verdict, M2 rule — now it measures the
                                   // settle, not the deliberate offset).
    history_.push_back(sp);
    while (history_.size() > history_cap_) {
      history_.pop_front();
    }

    in_flight_ = true;
    in_flight_since_ = std::chrono::steady_clock::now();
    // Async Request at this pin takes the callback as a std::function LVALUE ref
    // (transport-13 Node.hh, measured raw/12 leg) — hence the named object.
    std::function<void(const gz::msgs::Boolean &, const bool)> cb =
      [this](const gz::msgs::Boolean & reply, const bool result) {
        std::lock_guard<std::mutex> lk(mu_);
        in_flight_ = false;
        if (!result || !reply.data()) {
          setpose_fail_++;
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "set_pose reply failed (result=%d data=%d) — step 4 Boolean-reply check only; "
            "verification still rides the pose stream", static_cast<int>(result),
            static_cast<int>(reply.data()));
        }
      };
    const bool started = gznode_.Request<gz::msgs::Pose, gz::msgs::Boolean>(
      set_pose_svc_, msg, cb);
    if (!started) {
      in_flight_ = false;
      setpose_fail_++;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "set_pose request could not start (%s)",
        set_pose_svc_.c_str());
    }
  }

  // ---- status/readiness exposure (OpenMower-Gazebo §1 mirror row: "expose readiness
  //      and age for sensor publication") ------------------------------------------
  void publish_status()
  {
    std::lock_guard<std::mutex> lk(mu_);
    const auto now = std::chrono::steady_clock::now();
    std_msgs::msg::Bool ready;
    ready.data = model_created_ && applied_seen_ && (now - last_pose_info_) < 1s;
    ready_pub_->publish(ready);
    std_msgs::msg::Float64 age;
    age.data = applied_seen_ ? std::chrono::duration<double>(now - last_pose_info_).count() : -1.0;
    age_pub_->publish(age);
    std::ostringstream os;
    os << "odom_rx=" << odom_rx_
       << " odom_rej(frame=" << odom_rejected_frame_ << ",impossible=" << odom_rejected_bad_ << ")"
       << " sent=" << sent_seq_
       << " dropped_overwrite=" << dropped_overwrite_
       << " setpose_fail=" << setpose_fail_
       << " creates=" << create_count_
       << " stream_msgs=" << gz_stream_msgs_
       << " verify(seen=" << verify_seen_ << ",match=" << verify_match_
       << ",mismatch=" << verify_mismatch_ << ",streak=" << verify_streak_ << ")"
       << " last_dxy_m=" << last_verify_dxy_ << " last_dyaw_rad=" << last_verify_dyaw_
       << " last_dz_m=" << last_verify_dz_ << " max_dz_m=" << max_dz_observed_
       << " lag_ms=" << last_lag_ms_ << " max_lag_ms=" << max_lag_ms_
       << " presence(streak=" << absence_.absent_streak << ",events=" << absence_.absent_events
       << ",refusals=" << absence_.create_refusals << ")"
       << " applied_pairs=" << applied_pair_published_
       << " gz_sim_t=" << gz_sim_time_;
    std_msgs::msg::String s;
    s.data = os.str();
    status_pub_->publish(s);
  }

  // ---- small helpers --------------------------------------------------------------
  Pose6 world_map() const
  {
    Pose6 w;
    w.x = tx_;
    w.y = ty_;
    w.z = tz_;
    const double h = yaw_off_ * 0.5;
    w.qx = 0.0;
    w.qy = 0.0;
    w.qz = std::sin(h);
    w.qw = std::cos(h);
    return w;
  }

  static std::string pose_string(const Pose6 & p)
  {
    // gz SDF <pose> = "x y z roll pitch yaw". Roll/pitch are computed honestly from
    // the quaternion (plan §3 says mount roll/pitch are zero; we still do not assume).
    const double sinr_cosp = 2.0 * (p.qw * p.qx + p.qy * p.qz);
    const double cosr_cosp = 1.0 - 2.0 * (p.qx * p.qx + p.qy * p.qy);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);
    double sinp = 2.0 * (p.qw * p.qy - p.qz * p.qx);
    sinp = std::min(1.0, std::max(-1.0, sinp));
    const double pitch = std::asin(sinp);
    const double yaw = yaw_of(p);
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%.4f %.4f %.4f %.5f %.5f %.5f",
      p.x, p.y, p.z, roll, pitch, yaw);
    return std::string(buf);
  }

  // ---- state -----------------------------------------------------------------------
  std::mutex mu_;
  std::string odom_topic_, world_, model_name_, template_path_, initial_pose_string_, sensors_raw_;
  std::string set_pose_svc_, create_svc_, pose_info_topic_;
  double rate_hz_{30.0}, tx_{0.0}, ty_{0.0}, tz_{0.0}, yaw_off_{0.0};
  double verify_xy_tol_{0.05}, verify_yaw_tol_{0.08};
  // task-165 assert-then-release (tick z-authority): how close the stream must report
  // the model to the asserted plane before physics owns z; RTF-scaled fall during the
  // command round trip is ~5 mm at the product cadence, tolerance 0.05 m.
  double z_assert_tol_{0.05};
  bool z_assert_done_{false};
  uint64_t z_assert_sends_{0};
  std::chrono::steady_clock::time_point first_stream_seen_wall_{};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr rd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr applied_pub_, applied_gz_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr age_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_, status_timer_;   // create_wall_timer -> WallTimer<X>,
                                                       // stored at the TimerBase handle

  gz::transport::Node gznode_;

  // ROS-side input state
  std::string robot_description_;
  bool urdf_valid_{false}, odom_seen_{false};
  Pose6 latest_odom_{};
  rclcpp::Time latest_odom_stamp_{0, 0, RCL_ROS_TIME};

  // mirror / accounting state
  bool model_created_{false}, entity_seen_in_stream_{false}, applied_seen_{false};
  uint64_t sent_seq_{0}, create_count_{0};
  uint64_t odom_rx_{0}, odom_rejected_frame_{0}, odom_rejected_bad_{0};
  uint64_t dropped_overwrite_{0}, setpose_fail_{0}, gz_stream_msgs_{0};
  uint64_t verify_seen_{0}, verify_match_{0}, verify_mismatch_{0}, verify_streak_{0};
  uint64_t applied_pair_published_{0};
  double last_verify_dxy_{0.0}, last_verify_dyaw_{0.0}, last_verify_dz_{0.0}, max_dz_observed_{0.0};
  double last_lag_ms_{0.0}, max_lag_ms_{0.0};
  Pose6 applied_now_{};
  double applied_sim_time_{0.0};
  double gz_sim_time_{0.0};
  bool gz_sim_time_set_{false};
  bool in_flight_{false};
  std::chrono::steady_clock::time_point in_flight_since_{};
  std::chrono::steady_clock::time_point create_sent_wall_{};
  std::chrono::steady_clock::time_point entity_last_seen_wall_{};
  std::uint64_t setpose_timeouts_{0};
  std::deque<SentPose> history_;
  static constexpr size_t history_cap_ = 300;
  std::chrono::steady_clock::time_point last_pose_info_{};

  // M3a: F-6 presence tracker (pure logic lives in mower_gazebo/presence.hpp, gtest-
  // covered in EVERY environment) and the create-attempt throttle.
  mower_gazebo::AbsenceTracker absence_;
  std::uint64_t presence_threshold_{30};
  bool create_attempt_seen_{false};
  std::chrono::steady_clock::time_point last_create_attempt_{};

  // M3a sensor config (declared parameters; §6 amendment defaults).
  int tof_w_{54}, tof_h_{42};
  double tof_hfov_{0.9599}, tof_near_{0.05}, tof_far_{9.0}, tof_rate_{10.0};
  double z_rest_offset_{0.025};  // parameter-owned; default = the primitive's own half-gap
};

}  // namespace mower_gazebo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mower_gazebo::PoseMirror>());
  rclcpp::shutdown();
  return 0;
}
