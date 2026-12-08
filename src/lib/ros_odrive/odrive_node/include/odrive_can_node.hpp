#ifndef ODRIVE_CAN_NODE_HPP
#define ODRIVE_CAN_NODE_HPP

// ROS 2 (Jazzy) port — hardware-ladder §5 step H3, brief h3-brief-2026-12-08.md §1/§3.2.
//
// WIRE NAMES, re-derived (AGENTS.md "Wire names"): the ROS 1 class was constructed as
// `ODriveCanNode("ODriveCanNode")` and every endpoint below was created on `nh_`, a NodeHandle
// built with the namespace literal "ODriveCanNode" (`odrive_can_node.cpp:31` at base), while
// `ros::init(argc, argv, "odrive_can")` set the *node* name (`main.cpp:7`). So the ROS 1 wire
// names were `/ODriveCanNode/controller_status`, `/ODriveCanNode/odrive_status`,
// `/ODriveCanNode/control_message`, `/ODriveCanNode/request_axis_state`,
// `/ODriveCanNode/clear_errors` — a prefix that exists nowhere as a remap, only as a property of
// the handle. rclcpp has no handle namespaces: names are relative to the node, and this node is
// named `odrive_can` (the ROS 1 node name, kept), so the same five names resolve to
// `/odrive_can/<name>`. The prefix word changes because the ROS 1 one was the *class* name, not
// the node name; no product launch line or expectation file names any of these five (measured:
// the ROS 1 odrive_can node line in `launch/include/_odrive_can4x4.launch:8` is commented out,
// and `EXPECTED_NODES.hardware.txt` carries only `odrive_driver` + `controller_spawner`), so
// there is no consumer to break — recorded here rather than silently re-spelled.
//
// The class keeps its ROS 1 shape: CAN I/O on the epoll thread, ROS graph I/O on the executor
// thread, `EpollEvent`s bridging them. No device is opened in a constructor (the D5/C11 rule:
// construction cannot half-succeed), and the one range validation added is the node_id bound
// noted at the parameter read.

#include "odrive_can/msg/control_message.hpp"
#include "odrive_can/msg/controller_status.hpp"
#include "odrive_can/msg/o_drive_status.hpp"
#include "odrive_can/srv/axis_state.hpp"
#include "socket_can.hpp"
#include "std_srvs/srv/empty.hpp"

#include <rclcpp/rclcpp.hpp>

#include <condition_variable>
#include <cstdint>
#include <utility>
#include <memory>
#include <mutex>
#include <string>

#include <linux/can.h>
#include <linux/can/raw.h>

using ControlMessage = odrive_can::msg::ControlMessage;
using ControllerStatus = odrive_can::msg::ControllerStatus;
using ODriveStatus = odrive_can::msg::ODriveStatus;
using AxisState = odrive_can::srv::AxisState;
using Empty = std_srvs::srv::Empty;

class ODriveCanNode {
public:
    explicit ODriveCanNode(rclcpp::Node::SharedPtr node);

    bool init(EpollEventLoop* event_loop);
    void deinit();

protected:
    bool send_can_frame_silent(const can_frame& frame) {
        return can_intf_.send_can_frame(frame);
    }
    bool send_can_frame_log(const can_frame& frame, const std::string& message) {
        bool success = can_intf_.send_can_frame(frame);
        if (!success) {
            RCLCPP_ERROR(rclcpp::get_logger("odrive_can"),
                "Failed to send CAN frame id=0x%x, %s", frame.can_id, message.c_str());
        }
        return success;
    }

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
    bool verify_length(const std::string& name, uint8_t expected, uint8_t length);

    rclcpp::Node::SharedPtr node_;

    uint16_t node_id_ = 0;
    bool axis_idle_on_shutdown_ = false;
    SocketCanIntf can_intf_;

    short int ctrl_pub_flag_ = 0;
    std::mutex ctrl_stat_mutex_;
    ControllerStatus ctrl_stat_;
    rclcpp::Publisher<ControllerStatus>::SharedPtr ctrl_publisher_;

    short int odrv_pub_flag_ = 0;
    std::mutex odrv_stat_mutex_;
    ODriveStatus odrv_stat_;
    rclcpp::Publisher<ODriveStatus>::SharedPtr odrv_publisher_;

    rclcpp::Subscription<ControlMessage>::SharedPtr control_sub_;
    EpollEvent sub_evt_;
    std::mutex ctrl_msg_mutex_;
    ControlMessage ctrl_msg_;

    EpollEvent srv_evt_;
    uint32_t axis_state_ = 0;
    std::mutex axis_state_mutex_;
    std::condition_variable fresh_heartbeat_;
    rclcpp::Service<AxisState>::SharedPtr service_;

    EpollEvent srv_clear_errors_evt_;
    rclcpp::Service<Empty>::SharedPtr service_clear_errors_;
};

#endif // ODRIVE_CAN_NODE_HPP
