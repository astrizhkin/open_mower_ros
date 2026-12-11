//
// Created by Clemens Elflein on 22.11.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// ROS 2 (rclcpp) port — task-281.
//
// THE CONTRACT THIS FILE MUST NOT MOVE
//   The inbound ROS side is internal. The OUTBOUND side — MQTT topic names, the `{"d": …}` BSON
//   wrapper, the retained set, and every JSON key below — is a product contract with two live
//   consumers: OpenMowerApp/lib/io/mqtt_connection.dart subscribes to actions/bson, map/bson,
//   map_overlay/bson, sensor_infos/bson, robot_state/bson, sensors/+/bson, parameterState/bson,
//   and striga_cli/ros/botctrl.py reads the /json twin. Those keys are written here as string
//   literals, so an upstream field rename in xbot_msgs does NOT move them — and this port keeps
//   them byte-identical. The full pre-port contract table is at
//   team/epic/epic-1-ros2/artifacts/task-281/65e5dc2-contract-before-port-dev-281-2026-12-06.md.
//   Not one topic name, key, retain flag or QoS choice on the MQTT side changed.
//
// WHAT HAD TO BE REDONE, BECAUSE THE MECHANISM DOES NOT EXIST ON JAZZY
//   * sensor discovery: `ros::master::getTopics` has no rclcpp equivalent — the node now reads its
//     own graph cache (`get_topic_names_and_types()`) from a 10 Hz wall timer. Same regex, same
//     interval, same topics, same "keep the info subscription alive" behaviour.
//   * the /mower_logic config seam: dynamic_reconfigure is not on Jazzy, and `mower_logic`'s own
//     port declares its 61 parameters as ROS 2 parameters. The seam is now the parameter API.
//     The ARBITRATION RULE is preserved deliberately: `setParameter` reads the whole live
//     parameter set, changes the four app-facing fields and writes the WHOLE set back. Writing
//     only the four would silently turn last-whole-blob-wins into last-individual-parameter-wins,
//     which plan §4 names as the most likely builds-and-passes-but-misbehaves defect here.
//   * latched inputs (`xbot_monitoring/map`, the two `*/global_plan` topics, the sensor `/info`
//     topics) are transient_local subscriptions, matching what the ported producers now offer
//     (mower_map_service, ftc_local_planner, monitoring). Subscribing volatile to a
//     transient_local publisher does not receive the retained sample, so the app would come up
//     with no map — that is why this is a QoS decision and not a default.
//
// SHUTDOWN ORDERING (measured in both interrupt timings — see the task's evidence)
//   Every bounded wait in this file is sliced and re-checks the context, and no ROS entity is
//   created without first checking that the context is still valid. That is the fix for the
//   mechanism task-275 recorded: a node interrupted while waiting, resuming after rclcpp
//   invalidated the context and creating entities on it, which aborts on an uncaught error.
//   MQTT is also disconnected BEFORE the ROS node is torn down, because Paho's callback threads
//   publish into ROS entities; the reverse order can publish through destroyed publishers.
//
#include <filesystem>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <boost/regex.hpp>

#include "xbot_msgs/msg/sensor_info.hpp"
#include "xbot_msgs/msg/action_info.hpp"
#include "xbot_msgs/msg/map.hpp"
#include "xbot_msgs/msg/sensor_data_string.hpp"
#include "xbot_msgs/msg/sensor_data_double.hpp"
#include "xbot_msgs/msg/robot_state.hpp"
#include "xbot_msgs/msg/action_data.hpp"
#include "xbot_msgs/srv/register_actions_srv.hpp"
#include "xbot_msgs/msg/map_overlay.hpp"
#include "xbot_msgs/msg/map_overlay_polygon.hpp"

#include <mqtt/async_client.h>
#include <nlohmann/json.hpp>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav_msgs/msg/path.hpp"

#include "e3_lib/msg/e3_kv_input.hpp"
#include "e3_lib/srv/schedule_e3_kv.hpp"
#include "e3_lib/e3parser.h"

//#define SEND_VEL_COMD

using json = nlohmann::json;

void publish_sensor_metadata();
void publish_map();
void publish_map_overlay();
void publish_actions();
void publish_version();

// Parameter coercion. Defined further down, next to the reason they exist; declared here because
// the MQTT callback below is the first user of them.
bool coerceBool(const rclcpp::Parameter &v, bool &out);
bool coerceInt(const rclcpp::Parameter &v, int64_t &out);
bool coerceDouble(const rclcpp::Parameter &v, double &out);

// Stores registered actions (prefix to vector<action>)
std::map<std::string, std::vector<xbot_msgs::msg::ActionInfo>> registered_actions;
std::vector<xbot_msgs::msg::ActionInfo> last_registered_actions;
std::string last_actions_node;

// E3 command key → action_id mapping
std::map<uint16_t, std::string> e3_key_to_action;

// E3 service client (schedule transmission via bridge)
rclcpp::Client<e3_lib::srv::ScheduleE3KV>::SharedPtr e3_schedule_client;

// Maps a topic to a subscriber.
std::map<std::string, rclcpp::Subscription<xbot_msgs::msg::SensorInfo>::SharedPtr> active_subscribers;
std::map<std::string, xbot_msgs::msg::SensorInfo> found_sensors;
std::vector<rclcpp::Subscription<xbot_msgs::msg::SensorDataDouble>::SharedPtr> double_data_subscribers;
std::vector<rclcpp::Subscription<xbot_msgs::msg::SensorDataString>::SharedPtr> string_data_subscribers;

// `n` keeps the ROS 1 file's name for the node handle so the call sites stay recognisable.
// It is created in main() before anything logs or subscribes, and the shutdown path resets it
// only after the executor thread has joined.
rclcpp::Node::SharedPtr n;

// The discovery timer and the executor thread live here because the one teardown path in this
// file has to reach them from every exit point (see shutdownCleanly).

// The MQTT Client
std::shared_ptr<mqtt::async_client> client_;

std::mutex mqtt_callback_mutex;

// Publisher for cmd_vel and commands
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
rclcpp::Publisher<std_msgs::msg::String>::SharedPtr action_pub;
rclcpp::Publisher<xbot_msgs::msg::ActionData>::SharedPtr action_ext_pub;

// Every entity this node creates is named here, and every one of them is destroyed in
// shutdownCleanly() BEFORE rclcpp::shutdown(). That is not tidiness: a measured run left the
// entities to static destruction and the node aborted with
//     terminate called after throwing an instance of 'std::system_error'
//       what():  Invalid argument
// after rclcpp::shutdown() had already returned, i.e. while the handles were being destroyed
// against a context that was gone (node exit 134, core dumped). Owning them by name and
// releasing them in order is what makes the exit clean.

// The /mower_logic config seam. "mower_logic" without a leading slash: the parameter client
// resolves it against this node's namespace, and both launch files start this node at the root,
// which is the same endpoint ROS 1 hard-coded as "/mower_logic".
constexpr const char *kMowerLogicNode = "mower_logic";
// The parameter client on /mower_logic. ASYNC, deliberately: rclcpp's SyncParametersClient runs
// each call on a private SingleThreadedExecutor it builds around the same node handle, and a node
// that is already being spun by another executor cannot be added to a second one. Measured with
// the sync client, the first parameter call after startup took the process down:
//     terminate called after throwing an instance of 'std::runtime_error'
//       what():  Node '/xbot_monitoring' has already been added to an executor.
// The async client sends the request and the response is delivered by this node's own executor;
// the waits below are sliced and re-check the context, the same discipline as call_schedule_e3kv.
std::shared_ptr<rclcpp::AsyncParametersClient> mower_logic_params;
rclcpp::TimerBase::SharedPtr discovery_timer;
std::thread executor_thread;
rclcpp::Service<xbot_msgs::srv::RegisterActionsSrv>::SharedPtr register_action_service;
rclcpp::Subscription<e3_lib::msg::E3KVInput>::SharedPtr rx_e3kv_sub;
rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub;
rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan2_sub;
rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan1_sub;
rclcpp::Subscription<xbot_msgs::msg::MapOverlay>::SharedPtr map_overlay_sub;
rclcpp::Subscription<xbot_msgs::msg::Map>::SharedPtr map_sub;
rclcpp::Subscription<xbot_msgs::msg::RobotState>::SharedPtr robot_state_sub;

// One wait slice for every sliced wait in this file. Short enough that a shutdown ends a wait in
// well under a second; the rationale is mower_logic's service_call.h, which this mirrors.
constexpr auto kWaitSlice = std::chrono::milliseconds(100);
constexpr auto kParamTimeout = std::chrono::milliseconds(2000);

static inline rclcpp::Logger lg() {
  return n->get_logger();
}

#ifdef SEND_VEL_COMD
geometry_msgs::msg::Twist last_cmd_vel;
#endif

bool publish_json = false;

// Owner rule (task-93, design 2026-12-10): E3KV scheduling talks to the radio bridge, which
// only exists on the split-radio hardware path; the launch tree derives `e3kv_enabled` and
// turns it off where there is no bridge (simulation). While false, the node must neither
// touch the schedule service nor log an attempt it did not make. The node default is TRUE —
// hardware behavior, including the failure WARNs, is unchanged.
bool e3kv_enabled = true;

// properties for external mqtt
bool external_mqtt_enable = false;
std::string external_mqtt_username = "";
std::string external_mqtt_password = "";
std::string external_mqtt_hostname = "";
std::string external_mqtt_topic_prefix = "";
std::string external_mqtt_port = "";
std::string version_string = "";

// The publish helpers run on Paho callback threads and on ROS callback threads. `client_` is
// null in the window between node setup and the MQTT connect — the ROS 1 file could not reach
// that window because it connected MQTT before it created any ROS subscription, which is the
// startup race MQTT.md lists as an open defect. The order is fixed here (entities first), so the
// null check is what keeps the fixed order safe: state that arrives before the broker is up is
// dropped, and the retained set is re-published by MqttCallback::connected() the moment it is.
void try_publish(std::string topic, std::string data, bool retain = false) {
    if(publish_json) {
        if (!client_) {
            return;
        }
        try {
            if (retain) {
                // QOS 1 so that the data actually arrives at the client at least once.
                client_->publish(external_mqtt_topic_prefix + topic, data, 1, true);
            } else {
                client_->publish(external_mqtt_topic_prefix + topic, data);
            }
        } catch (const mqtt::exception &e) {
            RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] Error publish json: " << e.what());
        }
    }
}

void try_publish_binary(std::string topic, const void *data, size_t size, bool retain = false) {
    if (!client_) {
        return;
    }
    try {
        if (retain) {
            // QOS 1 so that the data actually arrives at the client at least once.
            client_->publish(external_mqtt_topic_prefix + topic, data, size, 1, true);
        } else {
            client_->publish(external_mqtt_topic_prefix + topic, data, size);
        }
    } catch (const mqtt::exception &e) {
        RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] Error publish bson: " << e.what());
    }
}

void try_publish_all(std::string topic, json& object, bool retain = false) {
    // dump() and to_bson() throw nlohmann::json::exception, which is NOT an mqtt::exception, so the
    // guards inside try_publish()/try_publish_binary() cannot catch them. An encoding failure would
    // escape through whichever ROS callback called us, and rclcpp does not catch exceptions out of a
    // callback: the executor thread dies and the bridge goes silent with no log line (task-12 found
    // the same class of fault in xbot_positioning). Contain it: drop the sample, say so.
    try {
        if(publish_json) {
            try_publish(topic+"/json", object.dump(), retain);
        }
        json data;
        data["d"] = object;
        auto bson = json::to_bson(data);
        try_publish_binary(topic + "/bson", bson.data(), bson.size(), retain);
    } catch (const json::exception &e) {
        RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] Error encoding " << topic << " for publish: " << e.what());
    }
}

// ── E3 helpers ──────────────────────────────────────────────────────────────

// One ScheduleE3KV call, and the shape of every blocking call in this node.
//   * The service is not there: fail fast, without waiting. That is the reference's behaviour —
//     mower_logic's service_call.h records, from the Noetic source, that ROS 1's
//     ServiceClient::call() returned false immediately when the client could not reach a server,
//     and the callers here log "Failed to schedule …" exactly as they did on ROS 1.
//   * The service is there: wait in slices and re-check the context and the server between them.
//     A blocking `.get()` would also deadlock, because the response is delivered by the
//     executor; this node therefore runs a two-thread executor (see main), the rclcpp equivalent
//     of ROS 1's AsyncSpinner plus a callback that waits for another callback's response.
//   * A shutdown, or a server that vanishes mid-call, ends the wait with `false` rather than an
//     exception escaping onto a callback thread.
// Sliced wait on a parameter-client future: ends on shutdown rather than on a wall clock alone,
// so an interrupt during a parameter round trip unwinds like every other wait here.
// Bounded, interruptible wait on a parameter-client future. Jazzy's AsyncParametersClient takes
// no per-call timeout — the timeout the ROS 1 dynamic_reconfigure client had is enforced here
// instead, and the wait also ends on shutdown, which the ROS 1 version could not do.
template <typename FutureT>
bool waitFuture(FutureT &future, std::chrono::nanoseconds timeout = kParamTimeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (future.wait_for(kWaitSlice) == std::future_status::timeout) {
        if (!rclcpp::ok()) {
            return false;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
    }
    return true;
}

// Outcome of one schedule call through the choke point. The senders tie their failure WARNs
// to FAILED; DISABLED carries the owner-rule silence (task-93) to a branch that logs nothing,
// so "attempt failed" and "attempt suppressed by configuration" stay distinguishable in the
// log without inventing a fake service response.
enum class E3KvCall { SCHEDULED, FAILED, DISABLED };

static E3KvCall call_schedule_e3kv(const e3_lib::srv::ScheduleE3KV::Request::SharedPtr &request,
                                   std::string *response_message = nullptr) {
    // One guard for both senders (send_e3kv and send_robot_state_telemetry): every E3KV
    // scheduling path in this node runs through this choke point, so the owner-rule
    // suppression is written once and any future sender inherits it instead of re-deriving
    // it. Returning DISABLED rather than FAILED is what makes the senders' WARNs stay tied
    // to real attempts — a disabled path makes no attempt, so nothing logs. With the node
    // default (true) every line this function can emit is the line it emitted before.
    if (!e3kv_enabled) {
        return E3KvCall::DISABLED;
    }
    if (!e3_schedule_client || !rclcpp::ok()) {
        return E3KvCall::FAILED;
    }
    if (!e3_schedule_client->service_is_ready()) {
        return E3KvCall::FAILED;
    }
    try {
        auto future = e3_schedule_client->async_send_request(request);
        while (future.wait_for(kWaitSlice) == std::future_status::timeout) {
            if (!rclcpp::ok() || !e3_schedule_client || !e3_schedule_client->service_is_ready()) {
                return E3KvCall::FAILED;
            }
        }
        if (response_message) {
            *response_message = future.get()->message;
        }
        return E3KvCall::SCHEDULED;
    } catch (const std::exception &e) {
        RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] E3KV call failed: " << e.what());
        return E3KvCall::FAILED;
    }
}

static void send_e3kv(const e3_lib::msg::E3KVInput &kv_msg) {
    auto request = std::make_shared<e3_lib::srv::ScheduleE3KV::Request>();
    request->kvs.push_back(kv_msg);
    std::string message;
    switch (call_schedule_e3kv(request, &message)) {
        case E3KvCall::SCHEDULED:
            RCLCPP_DEBUG_STREAM(lg(), "[xbot_monitoring] E3KV scheduled: key=0x" << std::hex << kv_msg.key
                                                                                << " -> " << message);
            break;
        case E3KvCall::FAILED:
            RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] Failed to schedule E3KV: key=0x" << std::hex << kv_msg.key);
            break;
        case E3KvCall::DISABLED:
            break;  // silent by the task-93 owner rule — see the guard in call_schedule_e3kv
    }
}

// ── E3 RobotState telemetry keys (0x08xx range) ────────────────────────────

namespace e3_telemetry {
    constexpr uint16_t KEY_POSITION       = 0x0800; // 3x float32 [x, y, z]
    constexpr uint16_t KEY_ORIENTATION    = 0x0801; // 4x float32 [x, y, z, w]
    constexpr uint16_t KEY_BATTERY_PCT    = 0x0802; // uint8 0-100
    constexpr uint16_t KEY_GPS_PCT        = 0x0803; // uint8 0-100
    constexpr uint16_t KEY_IS_CHARGING    = 0x0804; // bool
    constexpr uint16_t KEY_EMERGENCY      = 0x0805; // uint32 (HL << 16 | LL)
    constexpr uint16_t KEY_ACTION_PROGRESS= 0x0806; // uint8 0-100
    constexpr uint16_t KEY_CURRENT_STATE  = 0x0807; // uint8 raw state
    constexpr uint16_t KEY_CURRENT_JOB    = 0x0808; // 3x int16 [area, path, pose_index]
}

static void send_robot_state_telemetry(const xbot_msgs::msg::RobotState::ConstSharedPtr &msg) {
    if (!e3_schedule_client) return;

    auto request = std::make_shared<e3_lib::srv::ScheduleE3KV::Request>();
    request->kvs.reserve(10);

    auto make_kv = [](uint16_t key, uint8_t data_unit, const std::vector<uint8_t> &payload) {
        e3_lib::msg::E3KVInput kv;
        kv.key = key;
        kv.cmd_type = static_cast<uint8_t>(e3::SET);
        kv.data_unit = data_unit;
        kv.payload = payload;
        return kv;
    };

    // 0x0800: 3D position [x, y, z] as 3x float32
    {
        float pos[3] = {
            static_cast<float>(msg->robot_odom_3d.pose.pose.position.x),
            static_cast<float>(msg->robot_odom_3d.pose.pose.position.y),
            static_cast<float>(msg->robot_odom_3d.pose.pose.position.z)
        };
        request->kvs.push_back(make_kv(e3_telemetry::KEY_POSITION,
            static_cast<uint8_t>(e3::FLOAT32),
            std::vector<uint8_t>(reinterpret_cast<const uint8_t*>(pos),
                                 reinterpret_cast<const uint8_t*>(pos) + sizeof(pos))));
    }

    // 0x0801: Orientation quaternion [x, y, z, w] as 4x float32
    {
        float quat[4] = {
            static_cast<float>(msg->robot_odom_3d.pose.pose.orientation.x),
            static_cast<float>(msg->robot_odom_3d.pose.pose.orientation.y),
            static_cast<float>(msg->robot_odom_3d.pose.pose.orientation.z),
            static_cast<float>(msg->robot_odom_3d.pose.pose.orientation.w)
        };
        request->kvs.push_back(make_kv(e3_telemetry::KEY_ORIENTATION,
            static_cast<uint8_t>(e3::FLOAT32),
            std::vector<uint8_t>(reinterpret_cast<const uint8_t*>(quat),
                                 reinterpret_cast<const uint8_t*>(quat) + sizeof(quat))));
    }

    // 0x0802: Battery percentage (uint8)
    {
        uint8_t val = msg->battery_percentage;
        request->kvs.push_back(make_kv(e3_telemetry::KEY_BATTERY_PCT,
            static_cast<uint8_t>(e3::BYTE), std::vector<uint8_t>{val}));
    }

    // 0x0803: GPS percentage (uint8, 0-100)
    {
        uint8_t val = static_cast<uint8_t>(msg->gps_percentage * 100.0f);
        request->kvs.push_back(make_kv(e3_telemetry::KEY_GPS_PCT,
            static_cast<uint8_t>(e3::BYTE), std::vector<uint8_t>{val}));
    }

    // 0x0804: Is charging (bool)
    {
        uint8_t val = msg->is_charging ? 1 : 0;
        request->kvs.push_back(make_kv(e3_telemetry::KEY_IS_CHARGING,
            static_cast<uint8_t>(e3::BOOL), std::vector<uint8_t>{val}));
    }

    // 0x0805: Emergency bitmask (uint32: HL << 16 | LL)
    {
        uint32_t em_bits = (static_cast<uint32_t>(msg->emergency_high_level) << 16) |
                           static_cast<uint32_t>(msg->emergency_low_level);
        request->kvs.push_back(make_kv(e3_telemetry::KEY_EMERGENCY,
            static_cast<uint8_t>(e3::INT32),
            std::vector<uint8_t>(reinterpret_cast<const uint8_t*>(&em_bits),
                                 reinterpret_cast<const uint8_t*>(&em_bits) + sizeof(em_bits))));
    }

    // 0x0806: Action progress (uint8)
    {
        uint8_t val = msg->current_action_progress;
        request->kvs.push_back(make_kv(e3_telemetry::KEY_ACTION_PROGRESS,
            static_cast<uint8_t>(e3::BYTE), std::vector<uint8_t>{val}));
    }

    // 0x0807: Current state (raw uint8)
    {
        uint8_t val = msg->state;
        request->kvs.push_back(make_kv(e3_telemetry::KEY_CURRENT_STATE,
            static_cast<uint8_t>(e3::BYTE), std::vector<uint8_t>{val}));
    }

    // 0x0808: Current job [area, path, pose_index] as 3x int16
    {
        int16_t job[3] = {msg->current_area, msg->current_path, msg->current_pose_index};
        request->kvs.push_back(make_kv(e3_telemetry::KEY_CURRENT_JOB,
            static_cast<uint8_t>(e3::INT16),
            std::vector<uint8_t>(reinterpret_cast<const uint8_t*>(job),
                                 reinterpret_cast<const uint8_t*>(job) + sizeof(job))));
    }

    if (call_schedule_e3kv(request) == E3KvCall::FAILED) {
        RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] Failed to schedule robot_state E3KV telemetry ("
                                 << request->kvs.size() << " keys)");
    }
}

class MqttCallback : public mqtt::callback {

    void connected(const mqtt::string &string) override {
        RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] MQTT Connected");
        publish_sensor_metadata();
        publish_map();
        publish_map_overlay();
        publish_actions();
        publish_version();

        // BEGIN: Deprecated code (1/2)
        // Earlier implementations subscribed to "/action" and "prefix//action" topics, we do it to not break stuff as well.
        client_->subscribe(this->mqtt_topic_prefix + "/teleop", 0);
        client_->subscribe(this->mqtt_topic_prefix + "/command", 0);
        client_->subscribe(this->mqtt_topic_prefix + "/action", 0);
        // END: Deprecated code (1/2)

        client_->subscribe(this->mqtt_topic_prefix + "teleop", 0);
        client_->subscribe(this->mqtt_topic_prefix + "command", 0);
        client_->subscribe(this->mqtt_topic_prefix + "action", 0);
        client_->subscribe(this->mqtt_topic_prefix + "actionJson", 0);
    }

    void connection_lost(const std::string &cause) override {
        // Observability for the failure mode this node is prone to. Before this line the only MQTT
        // line the node ever printed was "MQTT Connected", so a stalled or frozen connection left
        // nothing to grep — task-96's silent death had zero log lines to work from. The client
        // retries on its own (set_automatic_reconnect(true) at :771; the pinned library's retry
        // pacing defaults of 1 s -> 60 s were checked against the image), so the presence of this
        // line says the machinery is alive, and its absence across a stall says it is parked.
        RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] MQTT connection lost: "
                              << (cause.empty() ? "no cause reported by the client" : cause));
    }

public:

    void setMqttClient(std::shared_ptr<mqtt::async_client> c, const std::string &mqtt_topic_prefix) {
        this->client_ = std::move(c);
        this->mqtt_topic_prefix = mqtt_topic_prefix;
    }
    void message_arrived(mqtt::const_message_ptr ptr) override {
        if(ptr->get_topic() == this->mqtt_topic_prefix + "teleop") {
            try {
                json json = json::from_bson(ptr->get_payload().begin(), ptr->get_payload().end());
                geometry_msgs::msg::Twist t;
                t.linear.x = json["vx"];
                t.angular.z = json["vz"];
                if (cmd_vel_pub) {
                    cmd_vel_pub->publish(t);
                }
            } catch (const json::exception &e) {
                RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] Error decoding /teleop bson: " << e.what());
            }
        } else if(ptr->get_topic() == this->mqtt_topic_prefix + "actionJson") {
            RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] Got json action: " + ptr->get_payload());
            json actionJson = json::parse(ptr->get_payload_str());
            if (!actionJson.contains("action")) {
                RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] No required 'action' json property " << actionJson);
                return;
            }
            std::string action_id = actionJson["action"];

            if(action_id == "setParameter") {
                if(!actionJson.contains("config") || !mower_logic_params) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter missing 'config' or client not initialized");
                    return;
                }
                const auto &params = actionJson["config"];

                // 1. read the whole live parameter set of /mower_logic.
                auto listed_future = mower_logic_params->list_parameters({}, 0);
                std::vector<std::string> names;
                if (!waitFuture(listed_future)) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: no answer from /mower_logic "
                                              "(shut down or timed out) — not writing anything");
                    return;
                }
                try {
                    names = listed_future.get().names;
                } catch (const std::exception &e) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: could not read the parameter names "
                                              "of /mower_logic: " << e.what() << " — not writing anything");
                    return;
                }
                if (names.empty()) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: could not read the parameter "
                                              "names of /mower_logic (no answer within the timeout) — not writing anything");
                    return;
                }
                auto values_future = mower_logic_params->get_parameters(names);
                std::vector<rclcpp::Parameter> values;
                if (!waitFuture(values_future)) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: /mower_logic did not answer the "
                                              "read of " << names.size() << " parameters — not writing anything");
                    return;
                }
                try {
                    values = values_future.get();
                } catch (const std::exception &e) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: parameter read failed: " << e.what());
                    return;
                }
                if (values.empty()) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: could not read the parameters of "
                                              "/mower_logic — not writing anything");
                    return;
                }

                // 2. change only the four app-facing fields, on the topic they were declared with.
                //    The types are the ones mower_logic declares (its own MowerLogicConfig.h carries
                //    them from cfg/MowerLogic.cfg), because a ROS 2 parameter of the wrong type
                //    is refused by the server rather than coerced.
                size_t applied = 0;
                auto apply = [&](const char *name, const rclcpp::Parameter &wanted) {
                    if (!params.contains(name)) {
                        return;
                    }
                    bool found = false;
                    for (auto &existing : values) {
                        if (existing.get_name() == name) {
                            existing = wanted;
                            found = true;
                            applied++;
                            break;
                        }
                    }
                    if (!found) {
                        // Do not invent a parameter the server never declared: on ROS 1 the generated
                        // config struct made that impossible, so a missing name here is a real
                        // disagreement and has to be visible.
                        RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] setParameter: /mower_logic does not have "
                                                 "parameter '" << name << "' — skipped");
                    }
                };
                if (params.contains("mower_power"))
                    apply("mower_power", rclcpp::Parameter("mower_power", params["mower_power"].get<double>()));
                if (params.contains("sensor_behavior"))
                    apply("sensor_behavior", rclcpp::Parameter("sensor_behavior",
                                                               static_cast<int64_t>(params["sensor_behavior"].get<int>())));
                if (params.contains("perimeter_dry_run"))
                    apply("perimeter_dry_run", rclcpp::Parameter("perimeter_dry_run", params["perimeter_dry_run"].get<bool>()));
                if (params.contains("dock_station_at_home"))
                    apply("dock_station_at_home", rclcpp::Parameter("dock_station_at_home", params["dock_station_at_home"].get<bool>()));

                // 3. write the WHOLE set back. This is the reference's arbitration rule:
                //    dynamic_reconfigure's setConfiguration took the entire config, so the last writer
                //    of the blob wins wholesale. Writing back only the four changed fields would change
                //    that to last-individual-parameter-wins without anyone deciding it (plan §4).
                std::vector<rclcpp::Parameter> to_write;
                to_write.reserve(values.size());
                for (const auto &p: values) {
                    // rclcpp's own parameters are not part of the mower's config surface, and the ROS 1
                    // blob never contained them. Writing them back would be a new side effect.
                    if (p.get_name() == "use_sim_time" || p.get_name().rfind("qos_overrides.", 0) == 0) {
                        continue;
                    }
                    to_write.push_back(p);
                }
                auto results_future = mower_logic_params->set_parameters(to_write);
                std::vector<rcl_interfaces::msg::SetParametersResult> results;
                if (!waitFuture(results_future)) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: /mower_logic did not answer the "
                                              "write of " << to_write.size() << " parameters");
                    return;
                }
                try {
                    results = results_future.get();
                } catch (const std::exception &e) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: parameter write failed: " << e.what());
                    return;
                }
                if (results.empty()) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] setParameter: /mower_logic did not answer the "
                                              "write of " << to_write.size() << " parameters");
                    return;
                }
                size_t refused = 0;
                for (size_t i = 0; i < results.size(); i++) {
                    if (!results[i].successful) {
                        refused++;
                        RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] setParameter: /mower_logic refused '"
                                                 << (i < to_write.size() ? to_write[i].get_name() : std::string("?"))
                                                 << "': " << results[i].reason);
                    }
                }
                RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] Parameter update sent to mower_logic ("
                                         << applied << " field(s) changed, " << to_write.size()
                                         << " written whole, " << refused << " refused)");
            } else if(action_id == "getParameter") {
                if(!mower_logic_params) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] getParameter client not initialized");
                    return;
                }
                // The ROS 1 answer came from a mirror the reconfigure server had pushed. There is no
                // push on the parameter API, so this reads the live store at the moment of the request
                // (a mirror can be stale; a live read cannot). The payload keys and their JSON types are
                // unchanged, which is what the app's casts depend on
                // (mower_settings_controller.dart casts sensor_behavior as int and perimeter_dry_run
                // as bool), so a value the launch tree handed over as a string is coerced here rather
                // than forwarded as a string.
                const std::vector<std::string> wanted = {"mower_power", "sensor_behavior", "perimeter_dry_run",
                                                         "dock_station_at_home"};
                auto values_future = mower_logic_params->get_parameters(wanted);
                std::vector<rclcpp::Parameter> values;
                if (!waitFuture(values_future)) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] getParameter: /mower_logic did not answer");
                    return;
                }
                try {
                    values = values_future.get();
                } catch (const std::exception &e) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] getParameter: read failed: " << e.what());
                    return;
                }
                if (values.size() != wanted.size()) {
                    RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] getParameter: got " << values.size() << " of "
                                              << wanted.size() << " parameters from /mower_logic");
                    return;
                }
                json response_config;
                for (const auto &p: values) {
                    const std::string &name = p.get_name();
                    if (name == "mower_power") {
                        double as_double = 0.0;
                        if (!coerceDouble(p, as_double)) {
                            RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] getParameter: mower_power is not a number "
                                                     "(`/mower_logic` says " << p.get_type_name() << ")");
                            continue;
                        }
                        response_config["mower_power"] = as_double;
                    } else if (name == "sensor_behavior") {
                        int64_t as_int = 0;
                        if (!coerceInt(p, as_int)) {
                            RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] getParameter: sensor_behavior is not an "
                                                     "integer (`/mower_logic` says " << p.get_type_name() << ")");
                            continue;
                        }
                        response_config["sensor_behavior"] = as_int;
                    } else if (name == "perimeter_dry_run") {
                        bool as_bool = false;
                        if (!coerceBool(p, as_bool)) {
                            RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] getParameter: perimeter_dry_run is not a "
                                                     "bool (`/mower_logic` says " << p.get_type_name() << ")");
                            continue;
                        }
                        response_config["perimeter_dry_run"] = as_bool;
                    } else if (name == "dock_station_at_home") {
                        bool as_bool = false;
                        if (!coerceBool(p, as_bool)) {
                            RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] getParameter: dock_station_at_home is not a "
                                                     "bool (`/mower_logic` says " << p.get_type_name() << ")");
                            continue;
                        }
                        response_config["dock_station_at_home"] = as_bool;
                    }
                }
                json response_obj = {{"node", "mower_logic"}, {"config", response_config}};
                try_publish_all("parameterState",response_obj,true);
            } else {
                // Default: forward as ActionData (existing behavior)
                xbot_msgs::msg::ActionData action_msg;
                action_msg.action_id = action_id;
                if(actionJson.contains("parameters")) {
                  action_msg.parameters = actionJson["parameters"];
                }
                if (action_ext_pub) {
                    action_ext_pub->publish(action_msg);
                }
            }
        } else if(ptr->get_topic() == this->mqtt_topic_prefix + "action") {
            RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] Got action: " + ptr->get_payload());
            std_msgs::msg::String action_msg;
            action_msg.data = ptr->get_payload_str();
            if (action_pub) {
                action_pub->publish(action_msg);
            }
        } else if(ptr->get_topic() == this->mqtt_topic_prefix + "/action") {
            // BEGIN: Deprecated code (2/2)
            RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] Got action on deprecated topic! Change your topic names!: " + ptr->get_payload());
            std_msgs::msg::String action_msg;
            action_msg.data = ptr->get_payload_str();
            if (action_pub) {
                action_pub->publish(action_msg);
            }
            // END: Deprecated code (2/2)
        }
    }
private:
    std::shared_ptr<mqtt::async_client> client_;
    std::string mqtt_topic_prefix = "";
};

MqttCallback mqtt_callback;

json map;
json map_overlay;
bool has_map = false;
bool has_map_overlay = false;

bool setupMqttClient() {
    // setup mqtt client for app use
    {
        // MQTT connection options
        mqtt::connect_options connect_options_;

        // basic client connection options
        connect_options_.set_automatic_reconnect(true);
        connect_options_.set_clean_session(true);
        connect_options_.set_keep_alive_interval(1000);
        connect_options_.set_max_inflight(10);

        std::string mqtt_uri;
        // create MQTT client
        if(external_mqtt_enable){
            if(!external_mqtt_username.empty()) {
                connect_options_.set_user_name(external_mqtt_username);
                connect_options_.set_password(external_mqtt_password);
            }
            // create MQTT client
            mqtt_uri = "tcp" + std::string("://") + external_mqtt_hostname +
                            std::string(":") + external_mqtt_port;
        }else{
            mqtt_uri = "tcp" + std::string("://") + "127.0.0.1" +
                            std::string(":") + std::to_string(1883);
        }

        try {
            client_ = std::make_shared<mqtt::async_client>(
                    mqtt_uri, "xbot_monitoring");
            mqtt_callback.setMqttClient(client_, external_mqtt_topic_prefix);
            client_->set_callback(mqtt_callback);

            client_->connect(connect_options_);

        } catch (const mqtt::exception &e) {
            // ROS 1 called exit(EXIT_FAILURE) from here. Same outcome — the node exits non-zero —
            // but unwound, so the executor thread and the ROS entities are not left running under
            // a process that is leaving.
            RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] Client could not be initialized: " << e.what());
            return false;
        }
    }
    return true;
}

void publish_version() {
    json version = {
            {"version", version_string}
    };
    try_publish_all("version",version, true);
}

void publish_sensor_metadata() {
    // Take the mutex only to COPY the sensor set; build and publish WITHOUT holding it.
    // mqtt_callback_mutex is also taken by MqttCallback::connected() (:469 -> here), which runs on a
    // Paho callback thread, and this function ends in client_->publish() — so the old shape held an
    // application lock INSIDE the Paho client. That is the one edge in this node where the two
    // worlds' locks can nest, and a cycle through it parks both an rclcpp executor thread and
    // Paho's receive loop (which is the thread that would have noticed the lost connection).
    // Copy-then-publish keeps the published set internally consistent, which the old shared-iteration
    // shape did not guarantee anyway.
    std::map<std::string, xbot_msgs::msg::SensorInfo> sensors;
    {
        std::lock_guard<std::mutex> lk(mqtt_callback_mutex);
        if (found_sensors.empty())
            return;
        sensors = found_sensors;
    }

    json sensor_info;
    for (const auto &kv: sensors) {
        json info;
        info["sensor_id"] = kv.second.sensor_id;
        info["sensor_name"] = kv.second.sensor_name;

        switch (kv.second.value_type) {
            case xbot_msgs::msg::SensorInfo::TYPE_STRING: {
                info["value_type"] = "STRING";
                break;
            }
            case xbot_msgs::msg::SensorInfo::TYPE_DOUBLE: {
                info["value_type"] = "DOUBLE";
                break;
            }
            default: {
                info["value_type"] = "UNKNOWN";
                break;
            }


        }

        switch (kv.second.value_description) {
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE: {
                info["value_description"] = "TEMPERATURE";
                break;
            }
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_VELOCITY: {
                info["value_description"] = "VELOCITY";
                break;
            }
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_ACCELERATION: {
                info["value_description"] = "ACCELERATION";
                break;
            }
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_VOLTAGE: {
                info["value_description"] = "VOLTAGE";
                break;
            }
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_CURRENT: {
                info["value_description"] = "CURRENT";
                break;
            }
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_PERCENT: {
                info["value_description"] = "PERCENT";
                break;
            }
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_RPM: {
                info["value_description"] = "REVOLUTIONS";
                break;
            }
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_DEGREE: {
                info["value_description"] = "DEGREE";
                break;
            }
            case xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_SIGNAL: {
                info["value_description"] = "SIGNAL";
                break;
            }
            default: {
                info["value_description"] = "UNKNOWN";
                break;
            }
        }

        info["unit"] = kv.second.unit;
        // task-97: SensorInfo.bool fields were uint8_t in ROS 1 (roscpp codegen) and were numbers
        // on the ROS 1 wire (same capture family as robot_state_callback). Keep ints.
        info["has_min_max"] = static_cast<int>(kv.second.has_min_max);
        info["min_value"] = kv.second.min_value;
        info["max_value"] = kv.second.max_value;
        info["has_critical_low"] = static_cast<int>(kv.second.has_critical_low);
        info["lower_critical_value"] = kv.second.lower_critical_value;
        info["has_critical_high"] = static_cast<int>(kv.second.has_critical_high);
        info["upper_critical_value"] = kv.second.upper_critical_value;
        info["e3_key"] = kv.second.e3_key;
        sensor_info.push_back(info);
    }
    try_publish_all("sensor_infos",sensor_info,true);
}

void subscribe_to_sensor(std::string topic) {
    // The caller holds no lock; found_sensors is written under mqtt_callback_mutex by the
    // info callback, which is the same discipline the ROS 1 file used.
    auto &sensor = found_sensors[topic];

    RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] Subscribing to sensor data for sensor with name: " << sensor.sensor_name);

    std::string data_topic = "xbot_monitoring/sensors/" + sensor.sensor_id + "/data";

    switch (sensor.value_type) {
        case xbot_msgs::msg::SensorInfo::TYPE_DOUBLE: {
            auto s = n->create_subscription<xbot_msgs::msg::SensorDataDouble>(data_topic, rclcpp::QoS(10),
                    [&info = sensor](const xbot_msgs::msg::SensorDataDouble::ConstSharedPtr &msg) {
                if(publish_json) {
                    try_publish("sensors/" + info.sensor_id + "/data", std::to_string(msg->data));
                }

                json data;
                data["d"] = msg->data;
                auto bson = json::to_bson(data);
                try_publish_binary("sensors/" + info.sensor_id + "/bson", bson.data(), bson.size());

                // Schedule E3KV transmission for sensors with an assigned E3 key
                if (info.e3_key != 0 && e3_schedule_client) {
                    float val = static_cast<float>(msg->data);
                    e3_lib::msg::E3KVInput kv_msg;
                    kv_msg.key = info.e3_key;
                    kv_msg.cmd_type = static_cast<uint8_t>(e3::SET);
                    kv_msg.data_unit = static_cast<uint8_t>(e3::FLOAT32);
                    kv_msg.payload.assign(
                        reinterpret_cast<const uint8_t*>(&val),
                        reinterpret_cast<const uint8_t*>(&val) + sizeof(val));
                    send_e3kv(kv_msg);
                }
            });
            double_data_subscribers.push_back(s);
            break;
        }
        case xbot_msgs::msg::SensorInfo::TYPE_STRING: {
            auto s = n->create_subscription<xbot_msgs::msg::SensorDataString>(data_topic, rclcpp::QoS(10),
                    [&info = sensor](const xbot_msgs::msg::SensorDataString::ConstSharedPtr &msg) {

                if(publish_json) {
                    try_publish("sensors/" + info.sensor_id + "/data", msg->data);
                }

                json data;
                data["d"] = msg->data;
                auto bson = json::to_bson(data);
                try_publish_binary("sensors/" + info.sensor_id + "/bson", bson.data(), bson.size());
            });
            string_data_subscribers.push_back(s);
            break;
        }
        default: {
            RCLCPP_ERROR_STREAM(lg(), "[xbot_monitoring] Inavlid Sensor Data Type: " << (int) sensor.value_type);
        }
    }
}

void robot_state_callback(const xbot_msgs::msg::RobotState::ConstSharedPtr &msg) {
    // Build a JSON and publish it
    json j;

    // task-97 JSON/BSON type parity (protocol = the ROS 1 wire the OpenMowerApp was built
    // against). roscpp generated msg `bool` fields as C++ uint8_t, so the ROS 1 era emitted
    // JSON numbers and BSON int32 for emergency/is_charging/pose.heading_valid: verbatim
    // runtime capture on striga-omdebug (OM_SOFTWARE_VERSION=b1fc5c8) shows
    // "emergency":1,"is_charging":1,"heading_valid":1 (team/epic/epic-1-ros2/acceptance/T97).
    // rclcpp generates `bool`, which nlohmann serializes as true/false and BSON boolean 0x08 -
    // that broke the app's `> 0` parses (mqtt_connection.dart:158-160 on robot_state/bson).
    // The msg definitions are byte-identical across eras; only the generated C++ type moved.
    // Cast explicitly at the JSON build sites; both twins (json + the bson built from the same
    // object below) then carry ints exactly as ROS 1 did. parameterState's booleans are native
    // C++ bool in BOTH eras (dynamic_reconfigure struct / rclcpp params) and stay true/false.
    j["battery_percentage"] = msg->battery_percentage;
    j["gps_percentage"] = msg->gps_percentage;
    j["current_action_progress"] = msg->current_action_progress;
    j["current_state"] = msg->current_state;
    j["current_sub_state"] = msg->current_sub_state;
    j["current_area"] = msg->current_area;
    j["current_path"] = msg->current_path;
    j["current_pose_index"] = msg->current_pose_index;
    j["emergency"] = static_cast<int>(msg->emergency);
    j["is_charging"] = static_cast<int>(msg->is_charging);
    j["pose"]["x"] = msg->robot_pose.pose.pose.position.x;
    j["pose"]["y"] = msg->robot_pose.pose.pose.position.y;
    j["pose"]["heading"] = msg->robot_pose.vehicle_heading;
    j["pose"]["pos_accuracy"] = msg->robot_pose.position_accuracy;
    j["pose"]["heading_accuracy"] = msg->robot_pose.orientation_accuracy;
    j["pose"]["heading_valid"] = static_cast<int>(msg->robot_pose.orientation_valid);
#ifdef SEND_VEL_COMD
    j["cmd_vel"]["x"] = last_cmd_vel.linear.x;
    j["cmd_vel"]["rz"] = last_cmd_vel.angular.z;
#endif

    try_publish_all("robot_state",j,false);
    send_robot_state_telemetry(msg);
}

#ifdef SEND_VEL_COMD
void cmd_vel_callback(const geometry_msgs::msg::Twist::ConstSharedPtr &msg) {
    last_cmd_vel = *msg;
}
#endif

void publish_actions() {
    json actions = json::array();
    /*for(const auto &kv : registered_actions) {
        for(const auto &action : kv.second) {
            json action_info;
            action_info["action_id"] = kv.first + "/" + action.action_id;
            action_info["action_name"] = action.action_name;
            action_info["enabled"] = action.enabled;
            actions.push_back(action_info);
        }
    }*/
    for(const auto &action : last_registered_actions) {
        json action_info;
        action_info["action_id"] = last_actions_node + "/" + action.action_id;
        action_info["action_name"] = action.action_name;
        // task-97: ActionInfo.enabled was uint8_t in ROS 1 ("enabled":1 on the wire; the app
        // parses action["enabled"] > 0 at mqtt_connection.dart:197). Keep int.
        action_info["enabled"] = static_cast<int>(action.enabled);
        actions.push_back(action_info);
    }

    try_publish_all("actions", actions, true);
}

void publish_map() {
    if(!has_map)
        return;
    try_publish_all("map",map, true);
}

void publish_map_overlay() {
    if(!has_map_overlay)
        return;
    
    //retain false and QoS = 0 important because map overlay flood the MQTT during area recording

    try_publish_all("map_overlay",map_overlay, false);
}

void map_callback(const xbot_msgs::msg::Map::ConstSharedPtr &msg) {
    // Build a JSON and publish it
    json j;

    // The JSON KEYS are the product contract and are literals on purpose. xbot_msgs renamed the
    // fields (mapWidth -> map_width and friends) when it was ported; the payload the app parses
    // (mqtt_connection.dart reads obj["d"]["meta"]["mapWidth"]) is unchanged. Do not "tidy" the
    // left-hand side to match the right-hand one.
    j["docking_pose"]["x"] = msg->dock_x;
    j["docking_pose"]["y"] = msg->dock_y;
    j["docking_pose"]["heading"] = msg->dock_heading;

    j["meta"]["mapWidth"] = msg->map_width;
    j["meta"]["mapHeight"] = msg->map_height;
    j["meta"]["mapCenterX"] = msg->map_center_x;
    j["meta"]["mapCenterY"] = msg->map_center_y;


    json areas_j;
    for(const auto &area : msg->areas) {
        json area_j;
        area_j["name"] = area.name;
        area_j["area_type"] = area.area_type;
        {
            json outline_poly_j;
            for (const auto &pt: area.area.points) {
                json p_j;
                p_j["x"] = pt.x;
                p_j["y"] = pt.y;
                outline_poly_j.push_back(p_j);
            }
            area_j["outline"] = outline_poly_j;
        }
        areas_j.push_back(area_j);
    }

    j["areas"] = areas_j;

    map = j;
    has_map = true;

    publish_map();
}

void convert_to_json_and_publish_map_overlay(const xbot_msgs::msg::MapOverlay &mapOverlay) {
    // Build a JSON and publish it
    json polys;
    for(const auto &poly : mapOverlay.polygons) {
        if(poly.polygon.points.size() < 2)
            continue;
        json poly_j;
        {
            json outline_poly_j;
            for (const auto &pt: poly.polygon.points) {
                json p_j;
                p_j["x"] = pt.x;
                p_j["y"] = pt.y;
                outline_poly_j.push_back(p_j);
            }
            poly_j["poly"] = outline_poly_j;
            // task-97: MapOverlayPolygon.closed was uint8_t in ROS 1 ("is_closed":1 on the wire;
            // the app parses poly["is_closed"] > 0 at mqtt_connection.dart:141). Keep int.
            poly_j["is_closed"] = static_cast<int>(poly.closed);
            poly_j["line_width"] = poly.line_width;
            poly_j["color"] = poly.color;
        }
        polys.push_back(poly_j);
    }

    json j;
    j["polygons"] = polys;
    map_overlay = j;
    has_map_overlay = true;

    publish_map_overlay();
}

void map_overlay_callback(const xbot_msgs::msg::MapOverlay::ConstSharedPtr &msg) {
    convert_to_json_and_publish_map_overlay(*msg);
}

void plan_callback(const nav_msgs::msg::Path::ConstSharedPtr &msg) {
    xbot_msgs::msg::MapOverlay mapOverlay;
    // push a new poly to the visualization overlay
    {
        xbot_msgs::msg::MapOverlayPolygon poly_viz;
        poly_viz.closed = false;
        poly_viz.line_width = 0.1;
        poly_viz.color = "blue";
        mapOverlay.polygons.push_back(poly_viz);
    }
    auto &poly_viz = mapOverlay.polygons.back();
    for(auto &pose : msg->poses) {
        geometry_msgs::msg::Point32 pt;
        pt.x = pose.pose.position.x;
        pt.y = pose.pose.position.y;
        pt.z = pose.pose.position.z;
        poly_viz.polygon.points.push_back(pt);
    }
    convert_to_json_and_publish_map_overlay(mapOverlay);
}

void goal_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg) {
    RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] goal received, implement display "
                             << msg->pose.position.x << "," << msg->pose.position.y);
}

static void send_e3_actions_list() {
    // Collect all registered E3 keys from actions
    std::vector<uint16_t> keys;
    for (const auto& [prefix, actions] : registered_actions) {
        for (const auto& a : actions) {
            if (a.e3_key != 0 && a.enabled) keys.push_back(a.e3_key);
        }
    }
    if (keys.empty()) return;

    std::vector<uint8_t> payload;
    for (uint16_t k : keys) {
        payload.push_back((k >> 8) & 0xFF);
        payload.push_back(k & 0xFF);
    }
    e3_lib::msg::E3KVInput kv_msg;
    kv_msg.key = 0x0100;//Status ACTION_LIST
    kv_msg.cmd_type = static_cast<uint8_t>(e3::SET);
    kv_msg.data_unit = static_cast<uint8_t>(e3::BYTE);
    kv_msg.payload = payload;
    send_e3kv(kv_msg);
    RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] Actions list sent: " << keys.size() << " keys to ESPHome");
}

static void on_rx_e3kv(const e3_lib::msg::E3KVInput::ConstSharedPtr &msg) {
    // Dispatch incoming commands (ESPHome → mower_logic)
    if (msg->cmd_type == static_cast<uint8_t>(e3::SET) && msg->key >= 0x0200 && msg->key <= 0x02FF) {
        auto it = e3_key_to_action.find(msg->key);
        if (it != e3_key_to_action.end()) {
            std_msgs::msg::String action_msg;
            action_msg.data = it->second;
            if (action_pub) {
                action_pub->publish(action_msg);
            }
            RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] E3 command: key=0x" << std::hex << msg->key
                                      << " -> action_id=" << it->second);
        } else {
            RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] E3 command: key=0x" << std::hex << msg->key
                                      << " (no action mapping)");
        }
    }
}

void registerActions(const std::shared_ptr<rmw_request_id_t> request_header,
                     const std::shared_ptr<xbot_msgs::srv::RegisterActionsSrv::Request> req,
                     std::shared_ptr<xbot_msgs::srv::RegisterActionsSrv::Response> res) {
    (void)request_header;

    RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] new actions registered: " << req->node_prefix << " registered "
                             << req->actions.size() << " actions.");

    registered_actions[req->node_prefix] = req->actions;
    last_registered_actions = req->actions;
    last_actions_node = req->node_prefix;

    // Rebuild E3 key → action_id mapping
    e3_key_to_action.clear();
    for (const auto& [prefix, actions] : registered_actions) {
        for (const auto& a : actions) {
            if (a.e3_key != 0) {
                e3_key_to_action[a.e3_key] = a.action_id;
            }
        }
    }

    // Notify ESPHome of available action keys
    send_e3_actions_list();

    publish_actions();
}

// ── parameter coercion ──────────────────────────────────────────────────────
//
// Why these exist at all: the launch tree substitutes its parameters from the environment, and
// an environment substitution is always a string. A strictly typed ROS 2 declaration rejects
// that at declaration time, which is how task-278's mower_logic port found the same wall
// (`parameter 'automatic_mode' has invalid type …`, exit code -6). So the parameters are
// declared with their real type and `dynamic_typing`, and read through these helpers, which
// coerce a string to the declared type and SAY SO in the log. Silent acceptance and death are
// both worse than a loud coercion.

bool coerceBool(const rclcpp::Parameter &v, bool &out) {
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
        out = v.as_bool();
        return true;
    }
    if (v.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        return false;
    }
    const std::string text = v.as_string();
    // The same word set as mower_logic's coerceBool / om_env.truthy.
    if (text == "true" || text == "True" || text == "1") {
        out = true;
        return true;
    }
    if (text == "false" || text == "False" || text == "0") {
        out = false;
        return true;
    }
    return false;
}

bool coerceInt(const rclcpp::Parameter &v, int64_t &out) {
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        out = v.as_int();
        return true;
    }
    if (v.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        return false;
    }
    try {
        out = std::stoll(v.as_string());
        return true;
    } catch (const std::exception &) {
        return false;
    }
}

bool coerceDouble(const rclcpp::Parameter &v, double &out) {
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        out = v.as_double();
        return true;
    }
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        out = static_cast<double>(v.as_int());
        return true;
    }
    if (v.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        return false;
    }
    try {
        out = std::stod(v.as_string());
        return true;
    } catch (const std::exception &) {
        return false;
    }
}

// Declare with the type the parameter has in the contract, but tolerate the launch tree's
// string spelling (see the coercion note above).
rcl_interfaces::msg::ParameterDescriptor dynamicDescriptor() {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.dynamic_typing = true;
    d.read_only = false;
    return d;
}

std::string readStringParameter(const std::string &name, const std::string &def) {
    auto value = n->get_parameter(name);
    if (value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
        return def;
    }
    if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] parameter '" << name << "' is " << value.get_type_name()
                                  << ", not a string — using " << def);
        return def;
    }
    return value.as_string();
}

bool readBoolParameter(const std::string &name, bool def) {
    auto value = n->get_parameter(name);
    if (value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
        return def;
    }
    bool out = def;
    if (!coerceBool(value, out)) {
        RCLCPP_WARN_STREAM(lg(), "[xbot_monitoring] parameter '" << name << "' is not a bool ("
                                  << value.get_type_name() << ") — using " << (def ? "true" : "false"));
        return def;
    }
    if (value.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
        RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] parameter '" << name << "' arrived as the string \""
                                 << value.as_string() << "\" — read as " << (out ? "true" : "false"));
    }
    return out;
}

// The sensor-discovery loop, once per tick. ROS 1 asked the master for the topic list at 10 Hz
// from main()'s while(ros::ok()) loop; rclcpp has no master, so the node asks its own graph
// cache from a wall timer on the same interval, with the same regex and the same topics.
// `create_subscription` below is the exact place task-275's mechanism A bites: a timer callback
// that wakes after the context was invalidated and builds an entity aborts on an uncaught error,
// so the context check is the first statement, not a nicety.
void discovery_tick() {
    if (!rclcpp::ok() || !n) {
        return;
    }
    static const boost::regex topic_regex("/xbot_monitoring/sensors/.*/info");

    std::map<std::string, std::vector<std::string>> topics;
    try {
        topics = n->get_topic_names_and_types();
    } catch (const std::exception &e) {
        // The graph cache can throw while the context is going away. That is a shutdown, not a
        // fault: say nothing louder than debug and let the next check end the timer.
        RCLCPP_DEBUG_STREAM(lg(), "[xbot_monitoring] topic list unavailable: " << e.what());
        return;
    }

    for (const auto &item: topics) {
        if (!boost::regex_match(item.first, topic_regex) || active_subscribers.count(item.first) != 0)
            continue;

        if (!rclcpp::ok()) {
            return;
        }

        RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] Found new sensor topic " << item.first);
        active_subscribers[item.first] = n->create_subscription<xbot_msgs::msg::SensorInfo>(
            item.first, rclcpp::QoS(1).transient_local(),
            [topic = item.first](const xbot_msgs::msg::SensorInfo::ConstSharedPtr &msg) {
                RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] Got sensor info for sensor on topic " << msg->sensor_name
                                          << " on topic " << topic);
                auto exist = found_sensors.count(topic);

                // Sensor already known and sensor-info equals?
                if(exist != 0 && found_sensors[topic] == *msg)
                    return;

                {
                    // Sensor is new or sensor-info differ from the buffered one
                    std::unique_lock<std::mutex> lk(mqtt_callback_mutex);
                    found_sensors[topic] = *msg;  // Save the (new|changed) sensor info
                }

                // Let the info subscription alive for dynamic threshold changes
                //active_subscribers.erase(topic);  // Stop subscribing to infos

                if (exist == 0) {
                    subscribe_to_sensor(topic);  // Subscribe for data
                }

                // Republish (new|changed) sensor info
                // NOTE: If a sensor name or id changes, the related data topic wouldn't change!
                //       But do we dynamically change a sensor name or id?
                publish_sensor_metadata();
            }
        );
    }
}

// The one teardown path, used by every exit. ORDER AND OWNERSHIP MATTER HERE, and an earlier
// version of this function crashed the node on shutdown (measured: `terminate called after
// throwing an instance of 'std::system_error' what(): Invalid argument` after the
// "interrupted while waiting" line) because it destroyed the node and the parameter client by
// hand before rclcpp::shutdown(). rclcpp's own teardown is what the other ports on this branch
// rely on (mower_logic's main ends in rclcpp::shutdown(); return 0; with the same global node
// handle): stop the callbacks, join the executor, shut rclcpp down, and let the global handles
// go at normal scope exit. Resetting them early is the bug, not the fix.
void shutdownCleanly() {
    // MQTT first: Paho's callback threads publish into ROS entities, so they must stop before the
    // ROS side goes away.
    try {
        if (client_) {
            client_->disconnect(std::chrono::milliseconds(1000));
        }
    } catch (const mqtt::exception &e) {
        RCLCPP_DEBUG_STREAM(lg(), "[xbot_monitoring] MQTT disconnect: " << e.what());
    }
    if (discovery_timer) {
        discovery_timer->cancel();
    }
    if (executor_thread.joinable()) {
        executor_thread.join();
    }
    // Entities first, then the parameter client and the node, then rclcpp::shutdown(). Every one
    // of these is a handle into a context that shutdown invalidates.
    if (register_action_service) register_action_service.reset();
    if (robot_state_sub) robot_state_sub.reset();
    if (map_sub) map_sub.reset();
    if (map_overlay_sub) map_overlay_sub.reset();
    if (plan1_sub) plan1_sub.reset();
    if (plan2_sub) plan2_sub.reset();
    if (goal_sub) goal_sub.reset();
    if (rx_e3kv_sub) rx_e3kv_sub.reset();
    for (auto &kv : active_subscribers) kv.second.reset();
    active_subscribers.clear();
    for (auto &s_ : double_data_subscribers) s_.reset();
    double_data_subscribers.clear();
    for (auto &s_ : string_data_subscribers) s_.reset();
    string_data_subscribers.clear();
    if (cmd_vel_pub) cmd_vel_pub.reset();
    if (action_pub) action_pub.reset();
    if (action_ext_pub) action_ext_pub.reset();
    if (e3_schedule_client) e3_schedule_client.reset();
    if (mower_logic_params) mower_logic_params.reset();
    if (n) n.reset();
    rclcpp::shutdown();
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    n = rclcpp::Node::make_shared("xbot_monitoring");
    has_map = false;
    has_map_overlay = false;

    const auto descriptor = dynamicDescriptor();
    n->declare_parameter("software_version", rclcpp::ParameterValue(std::string("UNKNOWN VERSION")), descriptor);
    n->declare_parameter("publish_json", rclcpp::ParameterValue(false), descriptor);
    // task-93 owner rule: default TRUE keeps the hardware path exactly as it was; the launch
    // tree hands false to this node where no radio bridge exists (simulation).
    n->declare_parameter("e3kv_enabled", rclcpp::ParameterValue(true), descriptor);
    n->declare_parameter("external_mqtt_enable", rclcpp::ParameterValue(false), descriptor);
    n->declare_parameter("external_mqtt_topic_prefix", rclcpp::ParameterValue(std::string("")), descriptor);
    n->declare_parameter("external_mqtt_hostname", rclcpp::ParameterValue(std::string("")), descriptor);
    // A string, as in the ROS 1 file: the deployment sends OM_MQTT_PORT as text and the value is
    // concatenated into an MQTT URI. "11883" in striga.env is NOT a number here, and the
    // documented oddity that it does not match the deployed broker's 1883 is kept-and-reported,
    // not fixed (owner ruling, plan §MQTT).
    n->declare_parameter("external_mqtt_port", rclcpp::ParameterValue(std::string("1883")), descriptor);
    n->declare_parameter("external_mqtt_username", rclcpp::ParameterValue(std::string("")), descriptor);
    n->declare_parameter("external_mqtt_password", rclcpp::ParameterValue(std::string("")), descriptor);

    version_string = readStringParameter("software_version", "UNKNOWN VERSION");
    if(version_string.empty()) {
        version_string = "UNKNOWN VERSION";
    }

    publish_json = readBoolParameter("publish_json", false);
    e3kv_enabled = readBoolParameter("e3kv_enabled", true);

    external_mqtt_enable = readBoolParameter("external_mqtt_enable", false);
    external_mqtt_topic_prefix = readStringParameter("external_mqtt_topic_prefix", "");
    if(!external_mqtt_topic_prefix.empty() && external_mqtt_topic_prefix.back() != '/') {
        // append the /
        external_mqtt_topic_prefix = external_mqtt_topic_prefix+"/";
    }

    external_mqtt_hostname = readStringParameter("external_mqtt_hostname", "");
    external_mqtt_port = readStringParameter("external_mqtt_port", "1883");
    external_mqtt_username = readStringParameter("external_mqtt_username", "");
    external_mqtt_password = readStringParameter("external_mqtt_password", "");

    if(external_mqtt_enable) {
        RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] Using extnernal MQTT broker: " << external_mqtt_hostname
                                 << ":" << external_mqtt_port << " with topic prefix: " + external_mqtt_topic_prefix);
    }

    // ── ROS entities first, MQTT second ───────────────────────────────────────────────────
    // The ROS 1 file connected MQTT before it created a single publisher, and MQTT.md records the
    // consequence as an open defect: an inbound action or teleop message in that window published
    // through a default-constructed publisher. On rclcpp the same ordering can publish through an
    // unconstructed publisher pointer. Subscriptions and publishers are therefore created here,
    // and the publish helpers tolerate `client_ == nullptr` for the window in between.
    register_action_service = n->create_service<xbot_msgs::srv::RegisterActionsSrv>("xbot/register_actions", registerActions);

    // QoS matches the ported producers, because a durability mismatch is an incompatible QoS and
    // a volatile subscriber never sees a transient_local publisher's retained sample. The three
    // latched inputs are the ones MQTT.md warns are snapshots: map (mower_map_service), and the
    // two global_plan topics (ftc_local_planner).
    robot_state_sub = n->create_subscription<xbot_msgs::msg::RobotState>(
        "xbot_monitoring/robot_state", rclcpp::QoS(10), robot_state_callback);
    map_sub = n->create_subscription<xbot_msgs::msg::Map>(
        "xbot_monitoring/map", rclcpp::QoS(10).transient_local(), map_callback);
#ifdef SEND_VEL_COMD
    auto cmd_vel_sub = n->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", rclcpp::QoS(10), cmd_vel_callback);
#endif
    map_overlay_sub = n->create_subscription<xbot_msgs::msg::MapOverlay>(
        "xbot_monitoring/map_overlay", rclcpp::QoS(10), map_overlay_callback);

    // The two plan subscriptions: the CURRENT FOLLOWED PATH feed for the app's `map_overlay`.
    // ROS 1 (HW_0.1.X line) subscribed "move_base_flex/FTCPlanner/global_plan" and
    // "move_base_flex/DockingFTCPlanner/global_plan". The `move_base_flex/` prefix was never
    // typed for its own sake — it was the name of the ROS 1 navigation host node (the mbf
    // costmap nav ran in the /move_base_flex namespace), i.e. the private-handle case of the
    // wire-name rule in the repository-root AGENTS.md, and that host name does not exist on
    // Jazzy. Re-derived consumer side (task-107): the replacement publishes under the nav2
    // controller_server PLUGIN INSTANCE id — FTCPlanner::configure() takes `name` = the id from
    // params/nav2_controller_server.yaml `controller_plugins` and ftc_planner.cpp creates
    // name_ + "/global_plan" relative to controller_server (namespace "") — so the live wire
    // names are /FTCPlanner/global_plan and /DockingFTCPlanner/global_plan. Relative literals
    // on the root-namespace xbot_monitoring node resolve to exactly those names, the same
    // resolution the ROS 1 root-handle literals had. Proof of the drift: acceptance/T107
    // raw/before-* at ros2_dev @ c8af393 — pub=1 on the live names (retained sample 129 poses),
    // pub=0 + sub=1 on the stale ones, and map_overlay ABSENT on the MQTT wire during MOWING.
    // goal_sub below KEEPS the ROS 1 name deliberately: its handler is a warning-only stub in
    // both eras, and the port graph carries no current_goal producer at all (acceptance/T107
    // before-capture: pub=0 on this name, /controller_server/current_goal answered "Unknown
    // topic") — reported drifted, not repaired.
    plan1_sub = n->create_subscription<nav_msgs::msg::Path>(
        "DockingFTCPlanner/global_plan", rclcpp::QoS(1).transient_local(), plan_callback);
    plan2_sub = n->create_subscription<nav_msgs::msg::Path>(
        "FTCPlanner/global_plan", rclcpp::QoS(1).transient_local(), plan_callback);
    goal_sub = n->create_subscription<geometry_msgs::msg::PoseStamped>(
        "move_base_flex/current_goal", rclcpp::QoS(10), goal_callback);

    cmd_vel_pub = n->create_publisher<geometry_msgs::msg::Twist>("xbot_monitoring/remote_cmd_vel", rclcpp::QoS(1));
    action_pub = n->create_publisher<std_msgs::msg::String>("xbot/action", rclcpp::QoS(1));
    action_ext_pub = n->create_publisher<xbot_msgs::msg::ActionData>("xbot/action_ext", rclcpp::QoS(1));

    e3_schedule_client = n->create_client<e3_lib::srv::ScheduleE3KV>("/radio_bridge/schedule_e3kv");
    rx_e3kv_sub = n->create_subscription<e3_lib::msg::E3KVInput>(
        "/xbot_radio/rx_e3kv", rclcpp::QoS(10), on_rx_e3kv);

    // Two threads, not one. The E3 calls above block waiting for a response, and in rclcpp a
    // response is delivered by the executor — so a single-threaded executor deadlocks the moment a
    // callback makes a service call. This is the rclcpp equivalent of ROS 1's AsyncSpinner(1) plus
    // a non-blocking transport, and it is the same choice mower_logic's port recorded in
    // include/mower_logic/service_call.h.
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(n);
    executor_thread = std::thread([&executor] {
        executor.spin();
    });

    // The discovery timer replaces main()'s while(ros::ok()) + ros::Rate(10.0) loop. A wall timer
    // on the node stops when the context goes away, which is the second half of the shutdown fix:
    // there is no hand-rolled loop left to wake up after the signal handler ran.
    discovery_timer = n->create_wall_timer(std::chrono::milliseconds(100), discovery_tick);

    // The config seam. ROS 1 built a dynamic_reconfigure::Client here, and its constructor
    // BLOCKED until /mower_logic's configure service existed. The wait is kept — dropping it would
    // change what a start against a not-yet-up mower_logic does — but sliced and re-checked, so a
    // signal inside it unwinds instead of resuming on an invalidated context (task-275 mechanism A).
    mower_logic_params = std::make_shared<rclcpp::AsyncParametersClient>(n, kMowerLogicNode);
    while (rclcpp::ok() && !mower_logic_params->wait_for_service(kWaitSlice)) {
        // waiting for /mower_logic's parameter services; nothing to do but re-check
    }
    if (!rclcpp::ok()) {
        // Interrupted inside that wait. This is one of the two measured shutdown timings.
        RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] interrupted while waiting for /mower_logic — exiting");
        shutdownCleanly();
        return 0;
    }

    // MQTT last (see the ordering note above).
    if (!setupMqttClient()) {
        // ROS 1: exit(EXIT_FAILURE) from inside setupMqttClient. Same exit status, unwound.
        shutdownCleanly();
        return 1;
    }

    if (!rclcpp::ok()) {
        // A signal landed inside the MQTT connect (Paho blocks there until it connects or times
        // out). Do not publish through the callbacks that connect() may already have armed.
        RCLCPP_INFO_STREAM(lg(), "[xbot_monitoring] interrupted during the MQTT connect — exiting");
        shutdownCleanly();
        return 0;
    }

    // Up and running. SIGINT invalidates the context; this loop ends, and so does the executor
    // thread's spin().
    while (rclcpp::ok()) {
        std::this_thread::sleep_for(kWaitSlice);
    }

    shutdownCleanly();
    return 0;
}
