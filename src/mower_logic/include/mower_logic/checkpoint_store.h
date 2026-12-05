// mower_logic checkpoint store — ROS 2 (ament) port, task-278.
//
// WHAT THIS IS
//   The mowing behaviour saves "where I got to in this area" so a restart (power loss, emergency,
//   the app being restarted) resumes instead of starting the area again. The reference wrote it as a
//   ROS 1 bag: bag.open("checkpoint.bag", Write); bag.write("checkpoint", now, cp); bag.close().
//
// WHY IT MOVED
//   The ROS 1 `rosbag` C++ API does not exist on Jazzy (measured: no ros-jazzy-rosbag; the tree has
//   rosbag2_cpp / rosbag2_transport / rosbag2-storage-default-plugins instead). plan §12.4 ruled the
//   replacement: rosidl-port the CheckPoint message and use the rosbag2 C++ API, "with the choice
//   recorded at the mower_logic port task". This is that record.
//
// THE ON-DISK FORMAT CHANGED, AND THAT IS PRODUCT-VISIBLE — stated plainly
//   * Reference: ONE file named `checkpoint.bag`, ROS 1 bag format, message type
//     `mower_logic/CheckPoint`, topic `checkpoint`.
//   * This port: a rosbag2 STORAGE DIRECTORY named `checkpoint` — a `metadata.yaml` plus one or more
//     chunk files (mcap by default on Jazzy) — topic `checkpoint`, type `mower_logic::msg::CheckPoint`.
//   * A `checkpoint.bag` written by the reference is NOT read by this port, and this port's store is
//     not readable by the reference. There is no format bridge and none is claimed.
//   * What happens on the first mowing session after the cutover on a machine that has an old
//     `checkpoint.bag`: restore_checkpoint() finds no `checkpoint` store, logs it, and the area is
//     started from the beginning — the same code path as a corrupt or missing checkpoint, which the
//     reference already had. The mower re-plans and re-mows the area; nothing is written to the old
//     file and nothing deletes it.
//   * The old file is therefore inert, not migrated. If the owner wants the old checkpoint honoured
//     across the upgrade, that is a separate change (read the ROS 1 bag once and seed the new store)
//     and it is not in this port.
//
// The topic name and the message field names are unchanged, so the recorded CONTENT is the same
// contract; only the container moved.

#ifndef MOWER_LOGIC_CHECKPOINT_STORE_H
#define MOWER_LOGIC_CHECKPOINT_STORE_H

#include <rclcpp/rclcpp.hpp>

#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <memory>
#include <string>
#include <filesystem>
#include <system_error>

#include "mower_logic/msg/check_point.hpp"

namespace mower_logic {

// The store name. The reference's file was `checkpoint.bag`; rosbag2 writes a directory, so the
// name has no extension. Kept as one constant so the README and the code cannot disagree.
inline const std::string& checkpointStoreUri() {
  static const std::string uri = "checkpoint";
  return uri;
}

inline const char* checkpointTopic() {
  return "checkpoint";
}

inline bool writeCheckpoint(const mower_logic::msg::CheckPoint& cp, const rclcpp::Time& stamp) {
  try {
    // THE STORE IS REPLACED, NOT APPENDED, AND IT HAS TO BE.
    // The reference's `bag.open("checkpoint.bag", bagmode::Write)` truncated the file in place, and
    // `MowingBehavior::checkpoint()` re-opens that same path on every checkpoint. That is legal on
    // ROS 1 — measured in the pinned ROS 1 reference image fc4fe13be727: three successive
    // `rosbag.Bag(path, "w")` opens on one path all succeed. rosbag2 is not like that. Its Writer
    // refuses an existing store directory:
    //     [checkpoint] failed to write checkpoint: Bag directory already exists (checkpoint),
    //     can't overwrite existing bag
    // which is what this branch's own M6 harness printed on the second write
    // (team/epic/epic-1-ros2/artifacts/task-278/m6-roundtrip-*.log). Since `checkpoint()` ignores
    // the return value, the effect on the product is silent: exactly one checkpoint is written per
    // fresh environment, every later one fails, and a restart resumes at the pose index of the
    // FIRST checkpoint of the first session rather than the last position reached.
    // Removing the store first is the smallest change that restores the reference's semantics. The
    // gap between removing and writing is the same gap the reference already had — truncating the
    // file discards the old content immediately too — so this does not open a new one.
    std::error_code ec;
    if (std::filesystem::exists(checkpointStoreUri(), ec) && !ec) {
      std::filesystem::remove_all(checkpointStoreUri(), ec);
      if (ec) {
        RCLCPP_ERROR(rclcpp::get_logger("mower_logic"), "[checkpoint] could not replace %s: %s",
                     checkpointStoreUri().c_str(), ec.message().c_str());
        return false;
      }
    }

    rosbag2_cpp::Writer writer;
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = checkpointStoreUri();
    // storage_id left empty: the storage plugin default of the installed rosbag2 is used, which is
    // what `ros2 bag record` uses on this image. Recorded rather than hard-coded so the store the
    // product writes and the store the tooling reads are the same thing.
    writer.open(storage_options);
    writer.write(cp, checkpointTopic(), stamp);
    writer.close();  // measured: rosbag2_cpp::Writer exposes open()/close(), not reset()
    return true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("mower_logic"), "[checkpoint] failed to write %s: %s", checkpointStoreUri().c_str(),
                 e.what());
    return false;
  }
}

// Returns the last checkpoint on the topic, or nullptr if there is no store, the store cannot be
// opened, or it holds no CheckPoint. The reference treated all three the same way — "start at the
// very beginning" — and so does this.
inline std::shared_ptr<mower_logic::msg::CheckPoint> readCheckpoint() {
  try {
    rosbag2_cpp::Reader reader;
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = checkpointStoreUri();
    reader.open(storage_options);

    rosbag2_storage::StorageFilter filter;
    filter.topics = {checkpointTopic()};
    reader.set_filter(filter);

    std::shared_ptr<mower_logic::msg::CheckPoint> last;
    while (reader.has_next()) {
      auto msg = reader.read_next<mower_logic::msg::CheckPoint>();
      last = std::make_shared<mower_logic::msg::CheckPoint>(msg);
    }
    return last;
  } catch (const std::exception& e) {
    RCLCPP_INFO(rclcpp::get_logger("mower_logic"), "[checkpoint] no readable checkpoint at %s: %s",
                checkpointStoreUri().c_str(), e.what());
    return nullptr;
  }
}

}  // namespace mower_logic

#endif  // MOWER_LOGIC_CHECKPOINT_STORE_H
