//
// Created by Clemens Elflein on 22.11.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// ROS 2 only, on a ROS 2 branch. This file used to carry both node APIs behind
// #ifdef XBOT_ROS2; the owner ruled that a branch which is ROS 2 only has no
// business forking itself, so the ROS 1 side is gone here rather than kept
// compiling. It is not lost: it lives on the flat ROS 1 branch, which is the ROS 1
// product line. What is deliberately NOT included - xbot_msgs, mqtt/async_client.h -
// is dead in this file in either spelling: the node declares no publisher,
// subscriber or service using an xbot_msgs type and constructs no MQTT client.
//
// The product contract is unchanged and is not a thing this milestone may edit:
// websocket on 9002, BSON payload with the keys vx / vz, publishing
// xbot_remote/cmd_vel. StrigaApp depends on the wire, not on which node API is
// underneath it.
//
#include <filesystem>

#include <memory>
#include <nlohmann/json.hpp>
#include "websocketpp/server.hpp"
#include <websocketpp/config/asio_no_tls.hpp>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

typedef websocketpp::server<websocketpp::config::asio> server;
typedef server::message_ptr message_ptr;

using json = nlohmann::json;

rclcpp::Node::SharedPtr n;

// Publisher for cmd_vel
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;

// Create a server endpoint
server echo_server;

// Define a callback to handle incoming messages
void on_message(server* s, websocketpp::connection_hdl hdl, message_ptr msg) {
    try {
        json json = json::from_bson(msg->get_payload());

        // Ignore Wi-Fi radio keep-alive messages from the Flutter app
        if (json.contains("ka")) {
            return;
        }

        RCLCPP_INFO_STREAM_THROTTLE(n->get_logger(), *n->get_clock(), 500,
                                    "vx:" << json["vx"] << " vr: " << json["vz"]);
        geometry_msgs::msg::Twist t;
        t.linear.x = json["vx"];
        t.angular.z = json["vz"];
        cmd_vel_pub->publish(t);
    } catch (std::exception &e) {
        RCLCPP_ERROR_STREAM(n->get_logger(), "Exception during remote decoding: " << e.what());
    }
}

void* server_thread(void* arg) {
    try {
        // Set logging settings
        echo_server.set_access_channels(websocketpp::log::alevel::all);
        echo_server.clear_access_channels(websocketpp::log::alevel::frame_payload);

        // Initialize Asio
        echo_server.init_asio();

        // Register our message handler.
        //
        // websocketpp's own portable placeholders. The ROS 1 spelling relied on
        // boost/bind.hpp - pulled in by ros/ros.h - putting _1/_2 in the global
        // namespace; rclcpp never pulls that in, so the portable form is the only
        // one this file can use.
        echo_server.set_message_handler(websocketpp::lib::bind(&on_message,&echo_server,websocketpp::lib::placeholders::_1,websocketpp::lib::placeholders::_2));

        echo_server.set_reuse_addr(true);

        // Listen on port 9002
        echo_server.listen(websocketpp::lib::asio::ip::tcp::v4(),9002);

        // Start the server accept loop
        echo_server.start_accept();

        // Start the ASIO io_service run loop
        while(rclcpp::ok()) {
            echo_server.run_one();
        }
    } catch (websocketpp::exception const & e) {
        std::cout << e.what() << std::endl;
        exit(1);
    } catch (...) {
        std::cout << "other exception" << std::endl;
        exit(1);
    }
    // Pre-existing, not introduced by the strip: this function is declared void* and
    // used to fall off the end, which the compiler warned about (-Wreturn-type) and
    // which is undefined behaviour for a thread entry. The joiner ignores the value,
    // so returning nullptr changes no behaviour and removes the warning.
    return nullptr;
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    n = rclcpp::Node::make_shared("xbot_remote");

    // The ROS 1 build created an unused `~` NodeHandle here. The node reads no
    // parameters, so there was nothing to port - this comment is the record that it
    // existed, so the census stays honest.
    cmd_vel_pub = n->create_publisher<geometry_msgs::msg::Twist>("xbot_remote/cmd_vel", 1);

    pthread_t server_thread_handle;
    pthread_create(&server_thread_handle, nullptr, &server_thread, nullptr);

    rclcpp::spin(n);
    RCLCPP_INFO_STREAM(n->get_logger(), "Stopping websocket server");
    echo_server.stop();

    RCLCPP_INFO_STREAM(n->get_logger(), "Waiting for server thread to shutdown");
    pthread_join(server_thread_handle, nullptr);
    RCLCPP_INFO_STREAM(n->get_logger(), "Server shut down");

    return 0;
}
