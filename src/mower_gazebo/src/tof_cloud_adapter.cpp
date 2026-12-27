// tof_cloud_adapter — the D-4 frame/topic adapter (epic-3 M3a, board task-164).
//
// WHY this node exists (PLAN-v2 D-3/D-4, both MEASURED inputs at the pin — acceptance/
// T164 raw/09): the vendored gz depth camera publishes organized clouds whose ROS-side
// frame_id the bridge sets to the GZ ENTITY PATH `mower/base_link/tof_<i>`, on the gz
// private topic `…/sensor/tof_<i>/depth_image/points`; the costmap contract (D-3) wants
// `/mower/tof_<i>/points` with frame_id `tof_<i>`. nav2's ObstacleLayer cannot rename
// frames, and ros_gz_bridge is deliberately a dumb converter (T155 §5) — so rename +
// re-stamp live HERE, one small relay, gz-free (pure rclcpp/sensor_msgs: the adapter
// compiles and runs in every environment that has the bridge's output).
//
// The stamping rule is the §2.6 contract, D-4 wording: "stamp = ROS stamp of the latest
// pose_mirror-applied pose at or before the gz capture instant" — implemented by the
// gtest-covered helpers in mower_gazebo/stamp_match.hpp. Unmatched (capture precedes the
// whole history) and stale frames are DROPPED with counters; a sim-clock reversal clears
// the pairing history (plan §2.6 "clear on reversal").
//
// Recorded measured correction (raw/09): the bridge passes is_dense=True even when ~half
// the packed points are NaN (gz packs NaN for no-hit pixels and sets the flag anyway).
// D-3 pins "invalid = NaN, is_dense false" — the adapter sets is_dense=false on every
// relayed frame (the flag is a lie at this pin; the correction is logged once).
//
// No geometry is re-projected: positions pass through byte-identical (organized 42×54
// AND the transient flat-packed frames raw/09 shows — both relay as-is; consumers only
// ever read points).

#include <algorithm>
#include <cstdint>
#include <deque>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "mower_gazebo/stamp_match.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include "rclcpp/rclcpp.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>

namespace mower_gazebo
{

class TofCloudAdapter : public rclcpp::Node
{
public:
  TofCloudAdapter()
  : Node("tof_cloud_adapter")
  {
    world_ = declare_parameter<std::string>("world_name", "obstacles");
    model_ = declare_parameter<std::string>("model_name", "mower");
    sensors_raw_ = declare_parameter<std::string>("sensors", "0,1,2,3,4");
    stale_tol_ = declare_parameter<double>("stale_tol_s", 1.0);
    // The applied-pose pair — pose_mirror publishes BOTH per applied sample, in this
    // order (measured: pose_mirror.cpp applied_pub_ then applied_gz_pub_).
    applied_topic_ = declare_parameter<std::string>("applied_pose_topic", "/pose_mirror/applied_pose");
    applied_gz_topic_ = declare_parameter<std::string>("applied_pose_gz_topic", "/pose_mirror/applied_pose_gz");
    if (stale_tol_ < 0.0) {
      RCLCPP_WARN(get_logger(), "stale_tol_s < 0 — clamped to 0 (every unmatched drop is "
        "then also stale-flagged); check the parameter");
      stale_tol_ = 0.0;
    }
    stale_tol_ns_ = static_cast<std::int64_t>(stale_tol_ * 1e9);

    // QoS MEASURED at this pin (raw/45-47 forensics): ros_gz_bridge 1.0.25 publishes the
    // bridged clouds RELIABLE (raw/09's probe received on reliable subscriptions), and the
    // hz/CLI probes are reliable too — a BEST-EFFORT end never pairs with a RELIABLE peer,
    // which is what made raw/44/47 coverage 0/5. Reliable keep_last(5) end to end; nav2's
    // best-effort SensorDataQoS subscribers still match a reliable publisher.
    for (const int i : parse_mounts(sensors_raw_)) {
      const std::size_t k = mounts_.size();
      mounts_.push_back(i < 0 ? 0 : i);   // malformed tokens land as tof_0 AND are named
                                          // in the raw topic below — visible, not hidden
      // gz default topic naming (raw/09 MEASURED — do not fight it): the bridge keeps the
      // same name on the ROS side.
      std::ostringstream raw_t;
      raw_t << "/world/" << world_ << "/model/" << model_
            << "/link/base_link/sensor/tof_" << i << "/depth_image/points";
      std::ostringstream out_t;
      out_t << "/mower/tof_" << i << "/points";                       // D-3 wire name
      pubs_.push_back(create_publisher<sensor_msgs::msg::PointCloud2>(out_t.str(), rclcpp::QoS(5)));
      subs_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
        raw_t.str(), rclcpp::QoS(5),
        [this, k](const sensor_msgs::msg::PointCloud2::SharedPtr m) {
          on_cloud(*m, k);
        }));
      names_.push_back(out_t.str());
      relayed_.push_back(0);
    }

    auto qos_applied = rclcpp::QoS(10).reliable();  // pose_mirror publishers: QoS(10)
    applied_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      applied_topic_, qos_applied,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr m) {
        ros_side_.push_back(to_ns(m->header.stamp));
        pair_and_trim();
      });
    applied_gz_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      applied_gz_topic_, qos_applied,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr m) {
        const std::int64_t g = to_ns(m->header.stamp);
        if (reversal_detected(latest_gz_ns_, g)) {
          RCLCPP_WARN(get_logger(),
            "gz sim clock REVERSED (%.3f -> %.3f s) — clearing applied-pose pairing history",
            static_cast<double>(latest_gz_ns_) / 1e9, static_cast<double>(g) / 1e9);
          hist_.clear();
          ros_side_.clear();
          gz_side_.clear();
          reversal_resets_++;
        }
        latest_gz_ns_ = std::max(latest_gz_ns_, g);
        gz_side_.push_back(g);
        pair_and_trim();
      });

    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", rclcpp::QoS(1));
    status_timer_ = create_wall_timer(std::chrono::seconds(2), [this]() { publish_status(); });

    std::ostringstream os;
    for (std::size_t k = 0; k < names_.size(); ++k) {
      os << (k ? " " : "") << names_[k];
    }
    RCLCPP_INFO(get_logger(), "tof_cloud_adapter: relaying %zu clouds  frame_id -> tof_<i>  "
      "stamp := latest applied pose at/before capture  out: %s",
      names_.size(), os.str().c_str());
  }

private:
  static std::int64_t to_ns(const builtin_interfaces::msg::Time & t)
  {
    return static_cast<std::int64_t>(t.sec) * 1000000000LL + static_cast<std::int64_t>(t.nanosec);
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
          req.push_back(-1);   // malformed: subscribe anyway, report in status
        }
      }
    }
    return req;
  }

  void pair_and_trim()
  {
    pair_apply_stream(ros_side_, gz_side_, hist_, hist_cap_);
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2 & in, std::size_t pub_idx)
  {
    const std::int64_t capture_ns = to_ns(in.header.stamp);
    if (is_stale(hist_, capture_ns, stale_tol_ns_)) {
      ++dropped_stale_;
      return;
    }
    std::int64_t ros_ns = 0;
    if (!stamp_at_or_before(hist_, capture_ns, ros_ns)) {
      ++dropped_unmatched_;   // capture precedes the whole retained history — never guess
      return;
    }
    auto out = std::make_unique<sensor_msgs::msg::PointCloud2>(in);  // data/fields as-is
    out->header.frame_id = "tof_" + std::to_string(mounts_[pub_idx]);   // D-4 rewrite
    out->header.stamp = rclcpp::Time(ros_ns, RCL_ROS_TIME);             // §2.6 re-stamp
    if (out->is_dense) {
      if (!dense_corrected_) {
        RCLCPP_INFO(get_logger(),
          "is_dense corrected true->false on first relayed frame (measured raw/09: gz packs "
          "NaN for no-hit pixels yet the bridge passes is_dense=true; D-3 pins is_dense=false)");
        dense_corrected_ = true;
      }
      out->is_dense = false;
    }
    last_out_ns_ = to_ns(out->header.stamp);   // BEFORE the move (raw/55 ASan caught the
    pubs_[pub_idx]->publish(std::move(out));   // use-after-move: SIGSEGV after first relay)
    ++relayed_[pub_idx];
  }

  void publish_status()
  {
    std::ostringstream os;
    os << "tof_cloud_adapter hist=" << hist_.size()
       << " unpaired(ros=" << ros_side_.size() << ",gz=" << gz_side_.size() << ")"
       << " relayed=";
    std::uint64_t tot = 0;
    for (std::size_t k = 0; k < relayed_.size(); ++k) {
      os << (k ? "/" : "") << relayed_[k];
      tot += relayed_[k];
    }
    os << " (total " << tot << ")"
       << " drop(unmatched=" << dropped_unmatched_ << ",stale=" << dropped_stale_ << ")"
       << " reversals=" << reversal_resets_
       << " last_out_ns=" << last_out_ns_;
    std_msgs::msg::String s;
    s.data = os.str();
    status_pub_->publish(s);
  }

  std::string world_, model_, sensors_raw_, applied_topic_, applied_gz_topic_;
  double stale_tol_{1.0};
  std::int64_t stale_tol_ns_{1000000000};

  std::vector<int> mounts_;      // parallel to pubs_ (filled by ctor loop below)
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> pubs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subs_;
  std::vector<std::string> names_;
  std::vector<std::uint64_t> relayed_;
  std::uint64_t dropped_unmatched_{0}, dropped_stale_{0}, reversal_resets_{0};
  bool dense_corrected_{false};
  std::int64_t last_out_ns_{0};

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr applied_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr applied_gz_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::deque<std::int64_t> ros_side_, gz_side_;
  std::deque<AppliedPair> hist_;
  std::int64_t latest_gz_ns_{0};
  static constexpr std::size_t hist_cap_ = 600;
};

}  // namespace mower_gazebo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mower_gazebo::TofCloudAdapter>());
  rclcpp::shutdown();
  return 0;
}
