// uss_slowdown_costmap: TTC-based ultrasonic slowdown for the autonomous drive.
//
// Complementary to uss_slowdown (raw per-sensor ranges). This node reads the
// fused uss_costmap grid and, on every grid update, measures the distance from
// the robot FOOTPRINT to the FIRST occupied cell in front of the robot, then
// predicts the time-to-collision (TTC) with the current MEASURED velocity
// (forward motion only — the robot has no rear sensors). When TTC <
// ttc_threshold it slows the autonomous command through the same twist_mux
// input as uss_slowdown (/uss_vel, priority 70) so the two
// nodes are mutually exclusive; a hard stop is issued when the in-front
// distance drops below stop_distance.
//
// "In front": the robot forward direction, within a lateral corridor matching
// the footprint width (+ corridor_margin). Side/rear obstacles do not trigger
// a slowdown; backward motion is never checked.
//
// Footprint source (global frame): primarily the uss_costmap's transformed
// footprint topic (~footprint_topic) — the costmap re-transforms and
// republishes it every cycle with the current robot pose, so the node tracks
// whatever footprint the costmap is configured with, no re-anchoring needed.
// Falls back to the robot-frame rectangle from the ~robot_front/~robot_rear/
// ~robot_width params placed at the current TF pose while the topic is
// missing, stale (~footprint_timeout), or degenerate.
//
// Diagnostics published every update (so bags carry the trace): /uss_costmap_ttc
// (s) and /uss_costmap_front_dist (m), 1e3 = clear / not closing.
// /uss_slowdown_costmap/local_footprint (PolygonStamped, global frame) is the
// node's own param footprint, republished at ~local_footprint_rate (default
// 20 Hz) at the current TF pose for RViz overlay against the costmap's
// footprint topic.
//
// Gate (same as uss_slowdown): override only in HIGH_LEVEL_STATE_AUTONOMOUS with
// mower_logic sensor_behavior == 2 and a fresh /nav_vel.
//
// Modeled on uss_slowdown.cpp (same package).

// ── ROS 2 port (H5, h5-brief §3.3 + coordinator config-plane ruling 2026-12-09) ──
// The one non-mechanical change is the config gate source: the ROS 1
// dynamic_reconfigure::Client(:434 at the pre-port file) is replaced by an rclcpp
// AsyncParametersClient on /mower_logic plus a /parameter_events subscription — the same
// H1-blessed shape as mower_comms.cpp (single-sourced 61-name table via the now-exported
// mower_logic include/), async-only per mower_logic README:265-273. The gate logic
// (sensor_behavior == 2) is untouched. This node reads no other parameters from the store;
// reconfigCB keeps only the cfg copy, as in the original.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <std_msgs/msg/float32.hpp>
#include <mower_msgs/msg/high_level_status.hpp>
#include "mower_logic/MowerLogicConfig.h"

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/utils.h>
// Jazzy split (measured at acceptance/H5/raw/19: undefined reference tf2::fromMsg(…Quaternion…)
// when only tf2/tf2_ros are imported): tf2::getYaw's impl/utils.hpp only DECLARES
// fromMsg(geometry_msgs::msg::Quaternion, tf2::Quaternion); the inline definition lives in
// tf2_geometry_msgs. Including it is the port's mechanical requirement, not a design choice.
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <future>
#include <string>
#include <vector>

// ---- tuning params (private) ----
static double ttc_threshold;      // s; slow down below this TTC
static double stop_distance;      // m; hard stop when in-front distance < this
static double min_speed;          // m/s; below this the robot is not "closing"
static int    occupied_threshold; // grid value >= this counts as occupied
static double corridor_margin;    // m; extra lateral half-width around the footprint
static double grid_timeout;       // s
static double local_footprint_rate; // Hz; timer that republishes local_footprint at TF pose
static double measured_vel_timeout; // s
static double footprint_timeout;  // s; stale costmap footprint -> param fallback
static double robot_front;        // m; front edge distance from the base_link origin
static double robot_rear;         // m; rear edge distance from the base_link origin
static double robot_width;        // m; total robot width
static const  double NAV_VEL_TIMEOUT = 2.0;  // s (nav publishes ~1 Hz)

static std::string grid_topic;
static std::string footprint_topic;
static std::string measured_vel_topic;
static std::string nav_vel_topic;
static std::string global_frame = "map";
static std::string base_frame   = "base_link";

static const double CLEAR_SENTINEL = 1000.0;  // "no obstacle in front"

// ---- state ----
static nav_msgs::msg::OccupancyGrid grid;      // latest grid
static rclcpp::Time grid_time(0, 0, RCL_ROS_TIME);

static double meas_vx = 0.0;
static rclcpp::Time measured_vel_time(0, 0, RCL_ROS_TIME);
static bool measured_vel_valid = false;

static geometry_msgs::msg::Twist last_nav_vel;
static rclcpp::Time last_nav_vel_time(0, 0, RCL_ROS_TIME);

static geometry_msgs::msg::PolygonStamped footprint_msg;  // latest costmap footprint (map frame)
static rclcpp::Time footprint_time(0, 0, RCL_ROS_TIME);
static bool have_footprint = false;

static uint8_t hl_state = mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_NULL;
static mower_logic::MowerLogicConfig cfg;
static rclcpp::Node::SharedPtr node;

// config plane (ruling): same shape as mower_comms.cpp — async client + /parameter_events
// filter; kept in-file (no new header) so the package's file set stays on the §1 allow-list.
static std::shared_ptr<rclcpp::AsyncParametersClient> reconfigClient;
static rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr logic_param_events_sub;
static rclcpp::TimerBase::SharedPtr config_retry_timer;
static std::atomic<bool> logic_config_fetched{false};

static tf2_ros::Buffer::SharedPtr tf_buffer;
static std::shared_ptr<tf2_ros::TransformListener> tf_listener;

static rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr uss_vel_pub;
static rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ttc_pub;
static rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr front_dist_pub;
static rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr local_footprint_pub;

// handles hoisted so every exit path can release before rclcpp::shutdown() (H4 rc-134).
static rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub;
static rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr foot_sub;
static rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr meas_sub;
static rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub;
static rclcpp::Subscription<mower_msgs::msg::HighLevelStatus>::SharedPtr state_sub;
static rclcpp::TimerBase::SharedPtr footprint_timer;

struct Pt { double x, y; };

// Distance from the footprint to the nearest occupied cell in front of motion,
// or CLEAR_SENTINEL if none. `corners` = footprint corners in the global frame,
// `motion` = unit direction of travel in the global frame.
static double frontDistance(const nav_msgs::msg::OccupancyGrid &g,
                            const std::vector<Pt> &corners,
                            double ux, double uy)
{
  if (corners.empty()) return CLEAR_SENTINEL;

  double cx = 0.0, cy = 0.0;
  for (const auto &p : corners) { cx += p.x; cy += p.y; }
  cx /= static_cast<double>(corners.size());
  cy /= static_cast<double>(corners.size());

  const double nx = -uy, ny = ux;  // left normal of the motion direction

  double front_edge = -1e9;
  double lat_min = 1e9, lat_max = -1e9;
  for (const auto &p : corners) {
    double rx = p.x - cx, ry = p.y - cy;
    front_edge = std::max(front_edge, rx * ux + ry * uy);
    double lat = rx * nx + ry * ny;
    lat_min = std::min(lat_min, lat);
    lat_max = std::max(lat_max, lat);
  }
  double half_w = 0.5 * (lat_max - lat_min) + corridor_margin;

  const double res = g.info.resolution;
  const double ox = g.info.origin.position.x;
  const double oy = g.info.origin.position.y;
  const int W = static_cast<int>(g.info.width);
  const int H = static_cast<int>(g.info.height);
  const auto &d = g.data;

  double best = CLEAR_SENTINEL;
  for (int r = 0; r < H; ++r) {
    const double wy = oy + (r + 0.5) * res;
    const double ry = wy - cy;
    const double lat_r = ry * ny;                    // row-common part of lat
    const int row_off = r * W;
    for (int c = 0; c < W; ++c) {
      const int8_t v = d[row_off + c];
      if (v < occupied_threshold) continue;
      const double wx = ox + (c + 0.5) * res;
      const double rx = wx - cx;
      const double a = rx * ux + ry * uy;            // along motion
      if (a <= front_edge) continue;                 // not in front
      const double lat = rx * nx + lat_r;            // perpendicular
      if (fabs(lat) > half_w) continue;              // outside corridor
      const double dist = a - front_edge;
      if (dist < best) best = dist;
    }
  }
  return best;
}

// The robot-frame rectangle from ~robot_front/~robot_rear/~robot_width placed
// at the given pose (global frame). Shared by the fallback corridor geometry
// and the local_footprint publisher.
static void localFootprintCorners(double px, double py, double yaw,
                                  std::vector<Pt> &out)
{
  out.clear();
  const double cw = std::cos(yaw), sw = std::sin(yaw);
  const double hw = 0.5 * robot_width;
  auto place = [&](double lx, double ly) {
    out.push_back({px + lx * cw - ly * sw, py + lx * sw + ly * cw});
  };
  place(robot_front, hw);
  place(robot_front, -hw);
  place(-robot_rear, -hw);
  place(-robot_rear, hw);
}

// Local-footprint publisher: republish the param rectangle at the current TF
// pose at ~local_footprint_rate, so RViz sees the node's own footprint track
// the robot between the 5 Hz grid updates. Deliberately separate from the
// grid-rate decision compute below.
static void publishLocalFootprint()
{
  rclcpp::Time now = node->get_clock()->now();
  if (now.nanoseconds() == 0) return;  // sim time not started yet
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_buffer->lookupTransform(global_frame, base_frame, tf2::TimePointZero);
  } catch (std::exception &) {
    return;
  }
  std::vector<Pt> corners;
  localFootprintCorners(t.transform.translation.x, t.transform.translation.y,
                        tf2::getYaw(t.transform.rotation), corners);
  geometry_msgs::msg::PolygonStamped local_fp;
  local_fp.header.stamp = now;
  local_fp.header.frame_id = global_frame;
  for (const auto &p : corners) {
    geometry_msgs::msg::Point32 pt;
    pt.x = p.x; pt.y = p.y;
    local_fp.polygon.points.push_back(pt);
  }
  local_footprint_pub->publish(local_fp);
}

static void computeAndMaybeOverride()
{
  rclcpp::Time now = node->get_clock()->now();
  if (now.nanoseconds() == 0) return;  // sim time not started yet

  // measured velocity (base_link). Differential drive: the publisher fills
  // linear.x and angular.z only. The slowdown acts on forward motion only.
  double vx = 0.0;
  if (measured_vel_valid && (now - measured_vel_time).seconds() <= measured_vel_timeout) {
    vx = meas_vx;
  }

  // robot pose in the global frame (position + yaw)
  double px = 0.0, py = 0.0, yaw = 0.0;
  bool have_tf = false;
  try {
    geometry_msgs::msg::TransformStamped t =
        tf_buffer->lookupTransform(global_frame, base_frame, tf2::TimePointZero);
    px = t.transform.translation.x; py = t.transform.translation.y;
    yaw = tf2::getYaw(t.transform.rotation);
    have_tf = true;
  } catch (std::exception &) {
    have_tf = false;
  }

  // fallback footprint source: the param rectangle at the current pose
  // (the local_footprint topic itself is published by the 20 Hz timer)
  std::vector<Pt> local_corners;
  if (have_tf) localFootprintCorners(px, py, yaw, local_corners);

  // footprint used for the forward corridor. PRIMARY: the costmap's
  // transformed footprint topic (fresh, non-degenerate, right frame) — the
  // same pose the grid was built from, republished every costmap cycle.
  // FALLBACK: the local rectangle above.
  std::vector<Pt> corners;
  bool from_topic = false;
  if (have_footprint &&
      (now - rclcpp::Time(footprint_msg.header.stamp)).seconds() <= footprint_timeout &&
      footprint_msg.header.frame_id == global_frame &&
      footprint_msg.polygon.points.size() >= 3) {
    // a zero-area polygon (all points collapsed) would give a degenerate
    // corridor — treat it as unusable
    double area = 0.0;
    const auto &pts = footprint_msg.polygon.points;
    for (size_t i = 0; i < pts.size(); ++i) {
      const auto &p = pts[i];
      const auto &q = pts[(i + 1) % pts.size()];
      area += p.x * q.y - q.x * p.y;
    }
    if (fabs(area) > 1e-6) {
      from_topic = true;
      for (const auto &p : pts) corners.push_back({p.x, p.y});
    }
  }
  if (!from_topic) corners = local_corners;

  // log the initial source and every switch (rare; guarded against
  // flapping at the timeout edge) — a silently running fallback is bad
  static bool src_logged = false;
  static bool last_from_topic = false;
  static rclcpp::Time last_src_log(0, 0, RCL_ROS_TIME);
  if ((!src_logged || from_topic != last_from_topic) &&
      now - last_src_log > rclcpp::Duration::from_seconds(1.0)) {
    if (from_topic)
      RCLCPP_INFO(node->get_logger(), "[uss_slowdown_costmap] footprint source: costmap topic (%zu points)",
                  footprint_msg.polygon.points.size());
    else
      RCLCPP_INFO(node->get_logger(), "[uss_slowdown_costmap] footprint source: local params (topic %s)",
                  have_footprint ? "stale/degenerate" : "not received");
    src_logged = true;
    last_from_topic = from_topic;
    last_src_log = now;
  }

  // distance to the first occupied cell in front of the robot (forward only —
  // there are no rear sensors, so backward motion is never checked). Reported
  // whenever we have geometry, at any speed (the low-speed hard stop below
  // relies on it). TTC: only while moving forward faster than min_speed.
  double dist = CLEAR_SENTINEL;
  double ttc = CLEAR_SENTINEL;
  if (have_tf && corners.size() >= 3) {
    const double ux = std::cos(yaw), uy = std::sin(yaw);
    dist = frontDistance(grid, corners, ux, uy);
    ttc = (dist < CLEAR_SENTINEL && vx > min_speed) ? dist / vx : CLEAR_SENTINEL;
  }

  // diagnostics (always, so bags carry the trace)
  std_msgs::msg::Float32 ttc_msg;   ttc_msg.data = static_cast<float>(ttc);
  std_msgs::msg::Float32 dist_msg;  dist_msg.data = static_cast<float>(dist);
  ttc_pub->publish(ttc_msg);
  front_dist_pub->publish(dist_msg);

  bool run_comand = true;

  // gate: only override the autonomous command (same as uss_slowdown)
  if ((now - grid_time).seconds() > grid_timeout) return;              // grid stale
  if (hl_state != mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_AUTONOMOUS) run_comand = false;
  if (cfg.sensor_behavior != 2) run_comand = false;
  if ((now - last_nav_vel_time).seconds() > NAV_VEL_TIMEOUT) return;   // nav stale

  if (dist < stop_distance) {
    // HARD STOP — keep publishing so the mux holds it
    if(run_comand) {
      geometry_msgs::msg::Twist stop;
      uss_vel_pub->publish(stop);
    }
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 500, "[uss_slowdown_costmap] %sSTOP: in-front dist %.2f m < %.2f m",
                         run_comand ? "" : "SIM ", dist, stop_distance);
    return;
  }

  if (vx <= min_speed) return;                    // not closing forward

  if (ttc < ttc_threshold) {
    // GRADED TAPER — scale the nav command so TTC is brought back to the threshold
    double target = dist / ttc_threshold;
    double s = std::min(1.0, target / std::max(std::fabs(last_nav_vel.linear.x), 1e-3));
    geometry_msgs::msg::Twist out = last_nav_vel;
    out.linear.x  *= s;
    out.angular.z *= s;
    if(run_comand) {
      uss_vel_pub->publish(out);
    }
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 500, "[uss_slowdown_costmap] %staper: dist %.2f m ttc %.2f s -> scale %.2f",
                         run_comand ? "" : "SIM ", dist, ttc, s);
  }
  // else clear: publish nothing -> twist_mux timeout releases /uss_vel
}

static void onGrid(nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  grid = *msg;
  grid_time = rclcpp::Time(msg->header.stamp);
  computeAndMaybeOverride();  // the decision runs on grid updates
}

static void onMeasuredVel(geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  // differential drive: only linear.x (and angular.z) are ever filled
  meas_vx = msg->twist.linear.x;
  measured_vel_time = rclcpp::Time(msg->header.stamp);
  measured_vel_valid = true;
}

static void onNavVel(geometry_msgs::msg::Twist::SharedPtr msg)
{
  last_nav_vel = *msg;
  last_nav_vel_time = node->get_clock()->now();  // Twist has no header
}

static void onFootprint(geometry_msgs::msg::PolygonStamped::SharedPtr msg)
{
  footprint_msg = *msg;
  footprint_time = rclcpp::Time(msg->header.stamp);
  have_footprint = true;
}

static void onState(mower_msgs::msg::HighLevelStatus::SharedPtr msg)
{
  hl_state = msg->state;
}

static void reconfigCB(const mower_logic::MowerLogicConfig &c)
{
  cfg = c;
}

// Fetch the cfg names from /mower_logic (async; the executor runs the reply) — the gate only
// consumes sensor_behavior, but the batch mirrors the ruling's shape and keeps the cfg whole in
// case the gate grows. Empty answer = store not up yet; the retry timer tries again, no blocking.
static void requestLogicConfig() {
  std::vector<std::string> names;
  names.reserve(mower_logic::parameterCount());
  for (const auto &p : mower_logic::intParams()) names.push_back(p.name);
  for (const auto &p : mower_logic::dblParams()) names.push_back(p.name);
  for (const auto &p : mower_logic::boolParams()) names.push_back(p.name);
  for (const auto &p : mower_logic::strParams()) names.push_back(p.name);
  reconfigClient->get_parameters(names, [](std::shared_future<std::vector<rclcpp::Parameter>> fut) {
    // the async client hands the ANSWER as a future (rclcpp GetParametersCallback — measured
    // at compile: the const-vector& form does not bind); .get() here runs on the executor thread
    // after the service reply, never on the caller — the shape stays async-only (README:265-273).
    const std::vector<rclcpp::Parameter> params = fut.get();
    if (params.empty()) {
      RCLCPP_WARN_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 10000,
          "[uss_slowdown_costmap] /mower_logic parameter service answered empty — config not fetched yet");
      return;
    }
    mower_logic::MowerLogicConfig next;  // in-class defaults
    for (const auto &v : params) {
      if (v.get_name() == "sensor_behavior" && v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        next.sensor_behavior = static_cast<int>(v.as_int());
      // (the remaining 60 names ride along unused; only the gate field is consumed here, the
      // same as the ROS 1 client which also delivered the whole config to a one-field consumer)
    }
    logic_config_fetched.store(true);
    reconfigCB(next);
  });
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  node = std::make_shared<rclcpp::Node>("uss_slowdown_costmap");

  rclcpp::Node &paramNh = *node;  // the ROS 1 private handle maps to the node itself

  node->declare_parameter("ttc_threshold", 1.0);
  ttc_threshold = node->get_parameter("ttc_threshold").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] ttc_threshold sec = " << ttc_threshold);
  node->declare_parameter("stop_distance", 0.30);
  stop_distance = node->get_parameter("stop_distance").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] stop_distance = " << stop_distance);
  node->declare_parameter("min_speed", 0.05);
  min_speed = node->get_parameter("min_speed").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] min_speed = " << min_speed);
  node->declare_parameter("occupied_threshold", 90);
  occupied_threshold = static_cast<int>(node->get_parameter("occupied_threshold").as_int());
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] occupied_threshold = " << occupied_threshold);
  node->declare_parameter("corridor_margin", 0.05);
  corridor_margin = node->get_parameter("corridor_margin").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] corridor_margin = " << corridor_margin);
  node->declare_parameter("grid_timeout", 0.5);
  grid_timeout = node->get_parameter("grid_timeout").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] grid_timeout = " << grid_timeout);
  node->declare_parameter("local_footprint_rate", 20.0);
  local_footprint_rate = node->get_parameter("local_footprint_rate").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] local_footprint_rate = " << local_footprint_rate);
  node->declare_parameter("footprint_timeout", 0.5);
  footprint_timeout = node->get_parameter("footprint_timeout").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] footprint_timeout = " << footprint_timeout);
  node->declare_parameter("measured_vel_timeout", 0.3);
  measured_vel_timeout = node->get_parameter("measured_vel_timeout").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] measured_vel_timeout = " << measured_vel_timeout);
  node->declare_parameter("robot_front", 0.39);
  robot_front = node->get_parameter("robot_front").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] robot_front = " << robot_front);
  node->declare_parameter("robot_rear", 0.33);
  robot_rear = node->get_parameter("robot_rear").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] robot_rear = " << robot_rear);
  node->declare_parameter("robot_width", 0.66);
  robot_width = node->get_parameter("robot_width").as_double();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] robot_width = " << robot_width);
  node->declare_parameter("grid_topic", std::string("/uss_costmap/costmap/costmap"));
  grid_topic = node->get_parameter("grid_topic").as_string();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] grid_topic = " << grid_topic);
  node->declare_parameter("footprint_topic", std::string("/uss_costmap/costmap/footprint"));
  footprint_topic = node->get_parameter("footprint_topic").as_string();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] footprint_topic = " << footprint_topic);
  node->declare_parameter("measured_vel_topic", std::string("/mower/measured_vel"));
  measured_vel_topic = node->get_parameter("measured_vel_topic").as_string();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] measured_vel_topic = " << measured_vel_topic);
  node->declare_parameter("nav_vel_topic", std::string("/nav_vel"));
  nav_vel_topic = node->get_parameter("nav_vel_topic").as_string();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] nav_vel_topic = " << nav_vel_topic);
  node->declare_parameter("global_frame", std::string("map"));
  global_frame = node->get_parameter("global_frame").as_string();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] global_frame = " << global_frame);
  node->declare_parameter("base_frame", std::string("base_link"));
  base_frame = node->get_parameter("base_frame").as_string();
  RCLCPP_INFO_STREAM(paramNh.get_logger(), "[uss_slowdown_costmap] base_frame = " << base_frame);

  uss_vel_pub       = node->create_publisher<geometry_msgs::msg::Twist>("/uss_vel", 1);
  ttc_pub           = node->create_publisher<std_msgs::msg::Float32>("/uss_costmap_ttc", 10);
  front_dist_pub    = node->create_publisher<std_msgs::msg::Float32>("/uss_costmap_front_dist", 10);
  local_footprint_pub = node->create_publisher<geometry_msgs::msg::PolygonStamped>("/uss_slowdown_costmap/local_footprint", 10);

  grid_sub   = node->create_subscription<nav_msgs::msg::OccupancyGrid>(grid_topic, 1, onGrid);
  foot_sub   = node->create_subscription<geometry_msgs::msg::PolygonStamped>(footprint_topic, 1, onFootprint);
  meas_sub   = node->create_subscription<geometry_msgs::msg::TwistStamped>(measured_vel_topic, 5, onMeasuredVel);
  nav_sub    = node->create_subscription<geometry_msgs::msg::Twist>(nav_vel_topic, 10, onNavVel);
  state_sub  = node->create_subscription<mower_msgs::msg::HighLevelStatus>("/mower_logic/current_state", 10, onState);

  // mower_logic config (sensor_behavior gate): the parameter-client form of the same surface
  // (ruling 2026-12-09). cfg starts from the struct's in-class defaults — the __getDefault__()
  // equivalent — until the store answers.
  reconfigClient = std::make_shared<rclcpp::AsyncParametersClient>(node, "/mower_logic");
  logic_param_events_sub = node->create_subscription<rcl_interfaces::msg::ParameterEvent>(
      "/parameter_events", rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_parameter_events)),
      [](const rcl_interfaces::msg::ParameterEvent &event) {
        if (event.node != "/mower_logic") return;
        for (const auto &p : event.changed_parameters) {
          if (p.name == "sensor_behavior") { requestLogicConfig(); break; }
        }
      });
  requestLogicConfig();
  config_retry_timer = node->create_wall_timer(std::chrono::seconds(5), []() {
    if (!logic_config_fetched.load()) requestLogicConfig();
  });

  tf_buffer  = std::make_shared<tf2_ros::Buffer>(node->get_clock(), tf2::durationFromSec(10.0));
  tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

  RCLCPP_INFO(node->get_logger(), "[uss_slowdown_costmap] started (waiting for grid + measured vel + TF)");

  // republish the local footprint at the current TF pose at ~20 Hz so it
  // tracks the robot in RViz between the 5 Hz grid updates; the decision
  // compute itself stays on the grid updates (onGrid)
  footprint_timer = node->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / local_footprint_rate)),
      publishLocalFootprint);

  rclcpp::spin(node);

  // H4 rc-134 discipline: release every endpoint, then the node, before shutdown.
  footprint_timer->cancel();
  config_retry_timer->cancel();
  logic_param_events_sub.reset();
  state_sub.reset();
  nav_sub.reset();
  meas_sub.reset();
  foot_sub.reset();
  grid_sub.reset();
  tf_listener.reset();
  tf_buffer.reset();
  reconfigClient.reset();
  local_footprint_pub.reset();
  front_dist_pub.reset();
  ttc_pub.reset();
  uss_vel_pub.reset();
  node.reset();
  rclcpp::shutdown();

  return 0;
}
