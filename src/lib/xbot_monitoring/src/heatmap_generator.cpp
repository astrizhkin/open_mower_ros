//
// Created by Clemens Elflein on 22.11.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// ROS 2 (rclcpp) port — task-281.
//
// ONE DECLARED PRODUCT CHANGE LIVES IN THIS FILE, and it is a data change rather than a code
// change, so it is stated here as well as in the commit message and in the task report:
//
//   The heatmap archive format changes from a rosbag1 file to a rosbag2 one.
//
//   rosbag1 does not exist on Jazzy, and Jazzy's grid_map_ros implements the two calls this file
//   already used — GridMapRosConverter::saveToBag / loadFromBag — over rosbag2_cpp. The path
//   string is unchanged (`<map.name>_<sensor_id>.bag`, topic `gridmap`), but what lands on disk at
//   that path is a rosbag2 storage directory (metadata.yaml + .db3), not a single-file rosbag1 bag.
//   Consequences an operator has to be told, not shown:
//     * a heatmap archive written by the ROS 1 mower is NOT readable by this node; the first load
//       after the switch logs "Grid heatmap load error … sensor <id>" and continues with an empty
//       heatmap, so accumulated intensity history restarts.
//     * any off-mower tool that copied the .bag and opened it with rosbag1 tooling has to be
//       updated to rosbag2 (rosbag2_convert, or just sqlite3/mcap inspection).
//   This is plan §3.4's data-migration item, and it is the same shape as the mower_logic
//   checkpoint-file decision: the port cannot keep the format, so the format change is declared.
//
// The format change is the only DATA change. One BEHAVIOUR in the save path was not parity and was
// restored on the save side, because it silently changed what the archive is: Jazzy's rosbag2
// refuses an output that already exists, so the fixed name <mapName>_<sensor_id>.bag could be
// written ONCE per boot and every later save failed into a log line — while era rosbag1 opened that
// same name with bagmode::Write, which truncates, i.e. replaced it on every save. Since load()
// copies the archive back at map-geometry time, the era's heatmap survived reboots as an
// ACCUMULATING record and this branch's did not advance past its first save. save() now writes to a
// temporary name and moves the result into the fixed name; load() is untouched. Both halves are
// measured (era truncation: two rosbag1 opens of one name leave 1 message; the refusal and the
// swap: acceptance/T118/harness/save_cycle_probe.cpp). See the comment inside save().
//
// Everything else in this file is a substitution: the ROS topics, the grid_map layers
// (intensity/elevation/count), the `heatmap/<sensor_id>` latched publisher (now
// transient_local), the 0.2 m default resolution, the `id=resolution` suffix syntax, the 600 s
// save cadence and the parameter name `sensor_ids` (still required: absent -> exit 1) are as
// before. The two commented-out rosbag blocks are kept: they document the alternative that was
// rejected, and their subject is now exactly the format that changed above.
//
#include <filesystem>

#include <rclcpp/rclcpp.hpp>
#include "xbot_msgs/msg/sensor_info.hpp"
#include "xbot_msgs/msg/sensor_data_double.hpp"
#include "xbot_msgs/msg/absolute_pose.hpp"
#include "xbot_msgs/msg/map.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "grid_map_core/GridMap.hpp"
#include "grid_map_ros/GridMapRosConverter.hpp"
#include <boost/algorithm/algorithm.hpp>
#include <boost/algorithm/string/erase.hpp>
#include <boost/algorithm/string/split.hpp>
#include <boost/algorithm/string/classification.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

// `n` keeps the ROS 1 file's name for the node handle so the call sites stay recognisable.
rclcpp::Node::SharedPtr n;

xbot_msgs::msg::AbsolutePose last_pose{};
// sensor_id -> (map, publisher, last_save_time, resolution)
std::unordered_map<std::string, std::tuple<grid_map::GridMap,
                                           rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr,
                                           rclcpp::Time,
                                           double>> pubsub_map{};
xbot_msgs::msg::Map lastMap{};
bool has_map = false;

// RCL_ROS_TIME because the comparison below uses the node clock; rclcpp refuses to compare times
// taken from different clock types, and the default-constructed rclcpp::Time is not the same clock
// as the one the node reports. (Not constexpr: rclcpp::Time has no constant constructor.)
const rclcpp::Time kZeroSaveTime(0, 0, RCL_ROS_TIME);

bool save(const std::string &mapName, const std::string &sensor_id, grid_map::GridMap &gridMap) {
    RCLCPP_INFO_STREAM(n->get_logger(), "[heatmap_generator] Save heatmap "<<mapName<<" for sensor "<<sensor_id);
    // NAMES. The era wrote the archive with rosbag1's bagmode::Write — opening for Write truncates,
    // so every save replaced the previous archive at the same fixed name. The call site is unchanged
    // from the era file (HW_0.1.X_FLAT:src/lib/xbot_monitoring/src/heatmap_generator.cpp:32) and its
    // commented block at :46 says the mode; this file keeps the same block below for the same reason.
    // Jazzy's rosbag2 refuses an output that already exists instead — "Bag directory already exists
    // (%s), can't overwrite existing bag", a string that lives in librosbag2_cpp.so, not in
    // libgrid_map_ros.so — and grid_map_ros 2.2.2 gives no way round it: saveToBag(gridMap,
    // pathToBag, topic) takes no storage options (GridMapRosConverter.hpp:293) and
    // rosbag2_cpp::Writer::open is documented "The bagfile must not exist", with no overwrite field
    // in rosbag2_storage::StorageOptions and no --overwrite in the CLI either. So the era's
    // BEHAVIOUR is restored around the call rather than inside it: write to a temporary name in the
    // SAME directory (same filesystem, so the move is a rename, not a copy), then move it into the
    // fixed name that load() reads. The fixed name is never a write target, so a failed save leaves
    // the operator's previous archive exactly as it was — which the era's truncate-first order did
    // not offer.
    const std::string bagName = mapName + "_" + sensor_id + ".bag";
    const std::string tmpName = bagName + ".tmp";
    const std::string oldName = bagName + ".old";
    std::error_code ec;
    // The temp and superseded names are FIXED rather than timestamped, so an interrupted save (a
    // container removed mid-write, a kill during the move) cannot pile up litter across a 600 s
    // cadence. They are not both worthless, though: the temp is loadable by nothing and is swept,
    // but during the span between the two swaps further down — microseconds wide, bounded by two
    // rename syscalls — the fixed name is empty and the superseded name holds a COMPLETE archive,
    // so a kill in that window leaves the last good archive at .old. A lone .old is therefore
    // restored before it is swept; only a superseded one (fixed name present too) is swept. With
    // handled failures the fixed name is never empty, which is what the failure paths below keep
    // true; the restore is what makes the same claim survive a crash in that span. Both names also
    // fall outside the `map_om_*.bag` shape an operator prunes by (xbot_monitoring README,
    // ros_home row), which is exactly why the sweep belongs here and not in a runbook.
    if (std::filesystem::exists(tmpName, ec)) {
        RCLCPP_WARN_STREAM(n->get_logger(), "[heatmap_generator] Removing leftover temporary heatmap archive "<<tmpName);
        std::filesystem::remove_all(tmpName, ec);
        if (ec) {
            RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Grid heatmap save error, cannot remove "<<tmpName<<": "<<ec.message());
            return false;
        }
    }
    if (std::filesystem::exists(oldName, ec) && !std::filesystem::exists(bagName, ec)) {
        // The crash shape named above: nothing at the fixed name and a complete archive at .old.
        // Put it back where load() reads it before sweeping, so this file's self-repair covers its
        // own leftovers, not only the two upgraded-machine shapes handled below.
        RCLCPP_WARN_STREAM(n->get_logger(), "[heatmap_generator] Restoring heatmap archive "<<oldName<<" to "<<bagName<<" — a previous save was interrupted between the swaps");
        std::filesystem::rename(oldName, bagName, ec);
        if (ec) {
            RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Grid heatmap save error, cannot restore "<<oldName<<" to "<<bagName<<": "<<ec.message());
            return false;
        }
    }
    if (std::filesystem::exists(oldName, ec)) {
        RCLCPP_WARN_STREAM(n->get_logger(), "[heatmap_generator] Removing leftover superseded heatmap archive "<<oldName);
        std::filesystem::remove_all(oldName, ec);
        if (ec) {
            RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Grid heatmap save error, cannot remove "<<oldName<<": "<<ec.message());
            return false;
        }
    }
    try {
        if (!grid_map::GridMapRosConverter::saveToBag(gridMap, tmpName, "gridmap")) {
            RCLCPP_ERROR(n->get_logger(), "[heatmap_generator] Grid heatmap save error");
            std::filesystem::remove_all(tmpName, ec);
            return false;
        }
        // One rename is not enough: rename(2) will not move a directory onto a non-empty directory
        // (measured on this exact pair: error_code 39, "Directory not empty"). So the superseded
        // output is moved aside first and deleted only after the new one is in place. That also
        // covers the two shapes the fixed name can legitimately be found in on an upgraded machine:
        // the era's rosbag1 SINGLE FILE (which the storage layer cannot even write over: "cannot
        // create directories: Not a directory"), and a half-written directory from a save that died
        // part-way. Both are moved aside; neither is ever something a fresh write must succeed
        // against, so saving recovers on its own from both.
        if (std::filesystem::exists(bagName, ec)) {
            if (!std::filesystem::is_directory(bagName, ec)) {
                RCLCPP_WARN_STREAM(n->get_logger(), "[heatmap_generator] Replacing non-directory heatmap archive "<<bagName<<" (rosbag1-era single-file shape; not readable by rosbag2)");
            } else if (!std::filesystem::exists(bagName + "/metadata.yaml", ec)) {
                // A complete rosbag2 directory always carries metadata.yaml (the writer puts it in
                // last), so this names the half-written shape only — a normal replacement stays
                // silent. The load() side already refused it ("disk I/O error"); without this line
                // the repair itself passed without a word.
                RCLCPP_WARN_STREAM(n->get_logger(), "[heatmap_generator] Replacing heatmap archive directory "<<bagName<<" without rosbag2 metadata (half-written shape; not readable by rosbag2)");
            }
            std::filesystem::rename(bagName, oldName, ec);
            if (ec) {
                RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Grid heatmap save error, cannot move "<<bagName<<" aside: "<<ec.message());
                std::filesystem::remove_all(tmpName, ec);
                return false;
            }
        }
        std::filesystem::rename(tmpName, bagName, ec);
        if (ec) {
            RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Grid heatmap save error, cannot move the new archive into place at "<<bagName<<": "<<ec.message());
            if (std::filesystem::exists(oldName, ec)) std::filesystem::rename(oldName, bagName, ec);   // put back what was there
            std::filesystem::remove_all(tmpName, ec);
            return false;
        }
        if (std::filesystem::exists(oldName, ec)) {
            std::filesystem::remove_all(oldName, ec);
            if (ec) RCLCPP_WARN_STREAM(n->get_logger(), "[heatmap_generator] Heatmap saved, but the superseded archive "<<oldName<<" could not be removed: "<<ec.message());
        }
        return true;
    } catch (const std::exception &e) {
        // saveToBag does not guard I/O itself and throws on write errors (disk full, invalid path...).
        // On ROS 1 the specific type was rosbag::BagException and it had its own catch clause; rosbag1
        // is not on Jazzy, and rosbag2's storage exceptions derive from std::runtime_error, so this one
        // clause now covers both the storage errors and everything else. Same observable behaviour:
        // log with what() and report failure to the caller — the caller does not treat it as fatal.
        // What changes is how often it is reached: writing to a name that must not already exist is
        // what made this clause fire on every save after the first, and that is now gone.
        RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Grid heatmap save exception for "<<mapName<<" sensor "<<sensor_id<<": "<<e.what());
        std::filesystem::remove_all(tmpName, ec);   // never leave a half-written archive at the temp name
        return false;
    }
    //rosbag::Bag bag;
    //ros::Time min_time = ros::TIME_MIN;
    //bag.open(mapName + "_" + sensor_id + ".bag", rosbag::bagmode::Write);
    //bag.write("pointcloud2", min_time, mapmsg);
    //bag.close();
}

bool load(const std::string &mapName, const std::string &sensor_id,grid_map::GridMap &gridMap) {
    RCLCPP_INFO_STREAM(n->get_logger(), "[heatmap_generator] Load heatmap "<<mapName<<" for sensor "<<sensor_id);
    try {
        bool res = grid_map::GridMapRosConverter::loadFromBag(mapName + "_" + sensor_id + ".bag","gridmap",gridMap);
        if(!res) {
            RCLCPP_ERROR(n->get_logger(), "[heatmap_generator] Grid heatmap load error");
            return false;
        }
        if(gridMap.getLayers().empty()){
            // loadFromBag also returns true (with an empty map) if the bag exists but has no "gridmap" topic
            RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Grid heatmap load error: no gridmap data in bag for "<<mapName<<" sensor "<<sensor_id);
            return false;
        }
        return true;
    } catch(const std::exception &e) {
        // See save(): on ROS 1 a corrupt/truncated bag threw a rosbag::BagException subclass and had its
        // own clause. rosbag2's errors land here instead, and the behaviour an operator sees is the same
        // one the comment described — including for a rosbag1 archive written before this port, which
        // rosbag2 refuses to open. That is the declared format change in the header of this file.
        RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Grid heatmap load exception for "<<mapName<<" sensor "<<sensor_id<<": "<<e.what());
        return false;
    }

    // rosbag::Bag bag;
    // try {
    //     bag.open(mapName + "_" + sensor_id + ".bag");
    // } catch (rosbag::BagIOException &e) {
    //     ROS_WARN_STREAM("[heatmap_generator] Error opening stored heatmap "<<mapName<<" for sensor "<<sensor_id);
    //     return;
    // }
    // rosbag::View view(bag, rosbag::TopicQuery("pointcloud2"));
    // for (rosbag::MessageInstance const m : view) {
    //     sensor_msgs::PointCloud2Ptr pointCloud2 = m.instantiate<sensor_msgs::PointCloud2>();
    // }
}

void onMap(const xbot_msgs::msg::Map &mapInfo) {
    // The xbot_msgs fields were renamed when that package was ported (mapWidth -> map_width and
    // friends). The comparison is the same one the ROS 1 file made.
    if(!has_map || lastMap.map_center_y != mapInfo.map_center_y || lastMap.map_center_x != mapInfo.map_center_x ||
                   lastMap.map_width != mapInfo.map_width || lastMap.map_height != mapInfo.map_height ||
                   lastMap.name != mapInfo.name) {
        RCLCPP_INFO(n->get_logger(), "[heatmap_generator] Updated heatmap geometry.");
        for(auto & [key,value] : pubsub_map) {
            try {
                grid_map::GridMap &sensorMap = std::get<0>(value);
                double resolution = std::get<3>(value);
                sensorMap.setGeometry(grid_map::Length(mapInfo.map_width, mapInfo.map_height), resolution,
                                            grid_map::Position(mapInfo.map_center_x, mapInfo.map_center_y));
                grid_map::GridMap loadMap;
                if(load(mapInfo.name, key, loadMap)){
                    RCLCPP_INFO_STREAM(n->get_logger(), "[heatmap_generator] Copying "<<(int)loadMap.getLayers().size()<<" layers from loaded heatmap "<<mapInfo.name<<" sensor "<<key);
                    for (grid_map::GridMapIterator iterator(loadMap); !iterator.isPastEnd(); ++iterator) {
                        const grid_map::Index index(*iterator);
                        grid_map::Position indexPos;
                        loadMap.getPosition(index, indexPos);
                        for(auto &layerName : loadMap.getLayers()){
                            float val = loadMap.at(layerName, index);
                            if(!std::isnan(val)){
                                //ROS_INFO_STREAM("[heatmap_generator] Copy from loaded map "<<mapInfo.name<<" sensor "<<key<<" layer "<<layerName<<" at pos "<<indexPos.x()<<","<<indexPos.y()<<" value "<<val);
                                sensorMap.atPosition(layerName, indexPos) = val;
                            }
                        }
                    }
                } else {
                    RCLCPP_WARN_STREAM(n->get_logger(), "[heatmap_generator] Unable to load heatmap "<<mapInfo.name<<" sensor "<<key);
                }
            } catch(const std::exception &e) {
                // atPosition/getPosition throw on out-of-range positions (shrunk/moved map) or missing layers;
                // an exception escaping a ROS callback calls std::terminate, so catch and skip this sensor here
                RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Could not update heatmap geometry for "<<mapInfo.name<<" sensor "<<key<<": "<<e.what());
            }
        }
        has_map = true;
        lastMap = mapInfo;
    }
}

void onSensorData(const std::string& sensor_id, const xbot_msgs::msg::SensorDataDouble::ConstSharedPtr &msg) {
    if(!has_map) {
        return;
    }
    auto & [map, publisher, last_save, resolution] = pubsub_map[sensor_id];
    try {
        grid_map::Position pos(last_pose.pose.pose.position.x, last_pose.pose.pose.position.y);
        float oldValue = map.atPosition("intensity", pos);
        if(std::isnan(oldValue)) oldValue = 0;
        float oldCount = map.atPosition("count", pos);
        if(std::isnan(oldCount)) oldCount = 0;

        float newValue = (oldValue * oldCount + msg->data) / (oldCount + 1);
        map.atPosition("intensity", pos) = newValue;
        map.atPosition("elevation", pos) = sensor_id == "om_height" ? newValue : 0;
        map.atPosition("count", pos) = oldCount + 1;
        //ROS_INFO_STREAM("[heatmap_generator] "<<sensor_id << " count=" << map.atPosition("count", pos) << " intensity=" << map.atPosition("intensity", pos) << " elevation="<<map.atPosition("elevation", pos));
    } catch (std::exception &e) {
        // error inserting into map, skip it
        RCLCPP_WARN_STREAM(n->get_logger(), "[heatmap_generator] Could not add point to heatmap: " << e.what());
        return;
    }

    sensor_msgs::msg::PointCloud2 mapmsg;
    grid_map::GridMapRosConverter::toPointCloud(map, map.getLayers(), "elevation", mapmsg);
    publisher->publish(mapmsg);
    rclcpp::Time now = n->get_clock()->now();
    if(now > last_save + rclcpp::Duration::from_seconds(600.0)) {
        save(lastMap.name, sensor_id, map);
        last_save = now;
    }
}

void onRobotPos(const xbot_msgs::msg::AbsolutePose::ConstSharedPtr &msg) {
    last_pose = *msg;
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    n = rclcpp::Node::make_shared("heatmap_generator");

    std::vector<std::string> sensor_ids;
    std::string sensor_ids_string;
    // Required parameter, as on ROS 1: absent (or empty) -> say what to set and exit 1. It is
    // declared with an empty default precisely so that "not provided" and "provided empty" get the
    // same, single, actionable message instead of an rclcpp exception on get_parameter.
    n->declare_parameter("sensor_ids", rclcpp::ParameterValue(std::string("")));
    sensor_ids_string = n->get_parameter("sensor_ids").as_string();
    if(sensor_ids_string.empty()) {
        RCLCPP_ERROR(n->get_logger(), "[heatmap_generator] Please specify sensor_ids for heatmap generation as comma separated list.");
        rclcpp::shutdown();
        return 1;
    }

    boost::erase_all(sensor_ids_string, " ");
    boost::split ( sensor_ids, sensor_ids_string, boost::is_any_of(","));

    // Subscribe to robot position
    auto pose_sub = n->create_subscription<xbot_msgs::msg::AbsolutePose>(
        "xbot_positioning/xb_pose", rclcpp::QoS(10), onRobotPos);

    // Subscribe to map info. Transient_local: this input was latched in ROS 1 and mower_map_service
    // now offers it that way, and a volatile subscriber would never receive the retained map —
    // the node would sit with no geometry forever.
    auto map_sub = n->create_subscription<xbot_msgs::msg::Map>(
        "xbot_monitoring/map", rclcpp::QoS(1).transient_local(),
        [](const xbot_msgs::msg::Map::ConstSharedPtr msg) { onMap(*msg); });

    std::vector<rclcpp::Subscription<xbot_msgs::msg::SensorDataDouble>::SharedPtr> sensorSubscribers{};
    for(const auto & entry : sensor_ids)
    {
        // Parse optional resolution suffix: "sensor_id" or "sensor_id=resolution"
        std::string sensor_id = entry;
        double resolution = 0.2;  // default
        auto eq_pos = entry.find('=');
        if(eq_pos != std::string::npos) {
            sensor_id = entry.substr(0, eq_pos);
            try {
                resolution = std::stod(entry.substr(eq_pos + 1));
            } catch(const std::exception &e) {
                RCLCPP_ERROR_STREAM(n->get_logger(), "[heatmap_generator] Invalid resolution in sensor_ids entry '"<<entry<<"', skipping: "<<e.what());
                continue;
            }
        }

        RCLCPP_INFO_STREAM(n->get_logger(), "[heatmap_generator] Generating heatmap for sensor " << sensor_id
                            << " resolution=" << resolution << "m");

        // Add layer to map
        grid_map::GridMap map{};
        map.add("intensity");
        map.add("elevation");
        map.add("count");
        map.setFrameId("map");
        // Create a publisher for the heatmap — latched in ROS 1, so transient_local here
        auto p = n->create_publisher<sensor_msgs::msg::PointCloud2>("heatmap/"+sensor_id,
                                                                   rclcpp::QoS(10).transient_local());
        // Subscribe to sensor data
        auto s = n->create_subscription<xbot_msgs::msg::SensorDataDouble>(
            "xbot_monitoring/sensors/" + sensor_id + "/data", rclcpp::QoS(10),
            [sensor_id](const xbot_msgs::msg::SensorDataDouble::ConstSharedPtr &msg) {
                onSensorData(sensor_id, msg);
            });
        // store in map, so that they don't get deconstructed
        pubsub_map[sensor_id] = std::make_tuple(std::move(map), std::move(p), kZeroSaveTime, resolution);
        sensorSubscribers.push_back(std::move(s));
    }

    // rclcpp::spin returns when the context is invalidated (SIGINT), which is this node's shutdown
    // path; there is no hand-rolled loop left to resume after the handler ran.
    rclcpp::spin(n);
    rclcpp::shutdown();
    return 0;
}
