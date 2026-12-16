#ifndef ODRIVE_CAN_NODE_HPP
#define ODRIVE_CAN_NODE_HPP

// ROS 2 (Jazzy) port — hardware-ladder §5 step H3, brief h3-brief-2026-12-08.md §2/§3.2.
//
// Round-trip provenance (see `team/epic/epic-1-ros2/acceptance/H3/run.md`): this module was ROS
// 2 upstream (`striga/scratch-h3-orig/ros_odrive`, pristine ROS 2 state
// `6386bf7871ec495c74f9a6d37de1fd6fa3bfdece`), down-ported to ROS 1 in `a30a1be…`, and H3 ports
// it back. The shape below is the ROS 2 original's: an `rclcpp::Node` subclass holding its own
// publishers/subscription/services, not a class handed a node. The three places H3 deliberately
// does not follow the original are marked at their sites (the node_id range check, the third
// EpollEvent teardown, and the fail-fast/exit-code rule of review carry-in C11).
//
// WIRE NAMES, re-derived (AGENTS.md "Wire names"): the ROS 1 copy hung the five endpoints off
// `ros::NodeHandle nh_(node_name)` with `node_name == "ODriveCanNode"`, so the wire names were
// `/ODriveCanNode/{controller_status,odrive_status,control_message,request_axis_state,clear_errors}`.
// That prefix was not a hand-typed literal and not a launch remap: it was the constructor's node
// name, which is also how the ROS 2 original produced the same names (`main.cpp` at 6386bf7
// constructs `ODriveCanNode("ODriveCanNode")` and spins it). The port therefore keeps the node
// name `ODriveCanNode`, and the relative literals below resolve to the same five wire names.
// Nothing in this tree asks for them today: the ROS 1 node line is commented out
// (`launch/include/_odrive_can4x4.launch:8`), the ROS 2 launch starts the ros_control node
// instead, and the pinned hardware list `EXPECTED_NODES.hardware.txt` — with the launch-side
// instruments at team/epic/epic-1-ros2/tools/, outside this repository since 2026-12-16 — lists only
// `odrive_driver` and
// `controller_spawner` — so this is a fidelity decision, not a repair of a live break.

#include <rclcpp/rclcpp.hpp>

#include "odrive_can/msg/control_message.hpp"
#include "odrive_can/msg/controller_status.hpp"
#include "odrive_can/msg/o_drive_status.hpp"
#include "odrive_can/srv/axis_state.hpp"
#include "socket_can.hpp"
#include "std_srvs/srv/empty.hpp"

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>

#include <linux/can.h>

using std::placeholders::_1;
using std::placeholders::_2;

using ODriveStatus = odrive_can::msg::ODriveStatus;
using ControllerStatus = odrive_can::msg::ControllerStatus;
using ControlMessage = odrive_can::msg::ControlMessage;

using AxisState = odrive_can::srv::AxisState;
using Empty = std_srvs::srv::Empty;

class ODriveCanNode : public rclcpp::Node {
public:
    explicit ODriveCanNode(const std::string& node_name);
    bool init(EpollEventLoop* event_loop);
    void deinit();

private:
    void recv_callback(const can_frame& frame);
    void subscriber_callback(const ControlMessage::SharedPtr msg);
    void service_callback(const AxisState::Request::SharedPtr request,
        AxisState::Response::SharedPtr response);
    void service_clear_errors_callback(const Empty::Request::SharedPtr request,
        Empty::Response::SharedPtr response);
    void request_state_callback();
    void request_clear_errors_callback();
    void ctrl_msg_callback();
    inline bool verify_length(const std::string& name, uint8_t expected, uint8_t length);

    uint16_t node_id_ = 0;
    bool axis_idle_on_shutdown_ = false;
    SocketCanIntf can_intf_ = SocketCanIntf();

    short int ctrl_pub_flag_ = 0;
    std::mutex ctrl_stat_mutex_;
    ControllerStatus ctrl_stat_ = ControllerStatus();
    rclcpp::Publisher<ControllerStatus>::SharedPtr ctrl_publisher_;

    short int odrv_pub_flag_ = 0;
    std::mutex odrv_stat_mutex_;
    ODriveStatus odrv_stat_ = ODriveStatus();
    rclcpp::Publisher<ODriveStatus>::SharedPtr odrv_publisher_;

    EpollEvent sub_evt_;
    std::mutex ctrl_msg_mutex_;
    ControlMessage ctrl_msg_ = ControlMessage();
    rclcpp::Subscription<ControlMessage>::SharedPtr subscriber_;

    EpollEvent srv_evt_;
    uint32_t axis_state_ = 0;
    std::mutex axis_state_mutex_;
    std::condition_variable fresh_heartbeat_;
    rclcpp::Service<AxisState>::SharedPtr service_;

    EpollEvent srv_clear_errors_evt_;
    rclcpp::Service<Empty>::SharedPtr service_clear_errors_;
};

#endif  // ODRIVE_CAN_NODE_HPP
