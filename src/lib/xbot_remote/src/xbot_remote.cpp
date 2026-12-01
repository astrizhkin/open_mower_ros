//
// Created by Clemens Elflein on 22.11.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
#include <filesystem>

#include <memory>
#include <nlohmann/json.hpp>
#include "websocketpp/server.hpp"
#include <websocketpp/config/asio_no_tls.hpp>

#ifdef XBOT_ROS2
// ROS 2 build (M1.1). rclcpp replaces roscpp and geometry_msgs moved its Twist
// header. What is deliberately NOT here: xbot_msgs and mqtt/async_client.h. Both
// are dead in this file - the node declares no publisher, subscriber or service
// using any xbot_msgs type and constructs no MQTT client (recorded in this
// package's README and confirmed against the source) - and under ROS 2 there is no
// xbot_msgs to include, which is what keeps this milestone from having to port a
// message package first.
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#else
#include "ros/ros.h"
#include <boost/regex.hpp>
#include "xbot_msgs/SensorInfo.h"
#include "xbot_msgs/Map.h"
#include "xbot_msgs/SensorDataString.h"
#include "xbot_msgs/SensorDataDouble.h"
#include "xbot_msgs/RobotState.h"
#include <mqtt/async_client.h>
#include "geometry_msgs/Twist.h"
#include "std_msgs/String.h"
#endif

typedef websocketpp::server<websocketpp::config::asio> server;
typedef server::message_ptr message_ptr;

using json = nlohmann::json;

#ifdef XBOT_ROS2
rclcpp::Node::SharedPtr n;

// Publisher for cmd_vel
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
#else
ros::NodeHandle *n;

// Publisher for cmd_vel
ros::Publisher cmd_vel_pub;
#endif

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

#ifdef XBOT_ROS2
        RCLCPP_INFO_STREAM_THROTTLE(n->get_logger(), *n->get_clock(), 500,
                                    "vx:" << json["vx"] << " vr: " << json["vz"]);
        geometry_msgs::msg::Twist t;
#else
        ROS_INFO_STREAM_THROTTLE(0.5, "vx:" << json["vx"] << " vr: " << json["vz"]);
        geometry_msgs::Twist t;
#endif
        t.linear.x = json["vx"];
        t.angular.z = json["vz"];
#ifdef XBOT_ROS2
        cmd_vel_pub->publish(t);
#else
        cmd_vel_pub.publish(t);
#endif
    } catch (std::exception &e) {
#ifdef XBOT_ROS2
        RCLCPP_ERROR_STREAM(n->get_logger(), "Exception during remote decoding: " << e.what());
#else
        ROS_ERROR_STREAM("Exception during remote decoding: " << e.what());
#endif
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
        // The ROS 1 spelling relies on boost/bind.hpp - pulled in by ros/ros.h -
        // putting _1/_2 in the global namespace. rclcpp does not pull that in, so
        // the ROS 2 branch uses websocketpp's own portable placeholders. Same
        // handler, same binding; the ROS 1 line is left exactly as it was.
#ifdef XBOT_ROS2
        echo_server.set_message_handler(websocketpp::lib::bind(&on_message,&echo_server,websocketpp::lib::placeholders::_1,websocketpp::lib::placeholders::_2));
#else
        echo_server.set_message_handler(bind(&on_message,&echo_server,::_1,::_2));
#endif

        echo_server.set_reuse_addr(true);

        // Listen on port 9002
        echo_server.listen(websocketpp::lib::asio::ip::tcp::v4(),9002);

        // Start the server accept loop
        echo_server.start_accept();

        // Start the ASIO io_service run loop
#ifdef XBOT_ROS2
        while(rclcpp::ok()) {
#else
        while(ros::ok()) {
#endif
            echo_server.run_one();
        }
    } catch (websocketpp::exception const & e) {
        std::cout << e.what() << std::endl;
        exit(1);
    } catch (...) {
        std::cout << "other exception" << std::endl;
        exit(1);
    }
}

int main(int argc, char **argv) {
#ifdef XBOT_ROS2
    rclcpp::init(argc, argv);

    n = rclcpp::Node::make_shared("xbot_remote");

    // The ROS 1 build creates an unused `~` NodeHandle here. The node reads no
    // parameters in either build, so there is nothing to port - this comment is
    // the port of that line, so the census stays honest in both trees.
    cmd_vel_pub = n->create_publisher<geometry_msgs::msg::Twist>("xbot_remote/cmd_vel", 1);
#else
    ros::init(argc, argv, "xbot_remote");

    n = new ros::NodeHandle();
    ros::NodeHandle paramNh("~");

    cmd_vel_pub = n->advertise<geometry_msgs::Twist>("xbot_remote/cmd_vel", 1);
#endif

    pthread_t server_thread_handle;
    pthread_create(&server_thread_handle, nullptr, &server_thread, nullptr);

#ifdef XBOT_ROS2
    rclcpp::spin(n);
    RCLCPP_INFO_STREAM(n->get_logger(), "Stopping websocket server");
#else
    ros::spin();
    ROS_INFO_STREAM("Stopping websocket server");
#endif
    echo_server.stop();

#ifdef XBOT_ROS2
    RCLCPP_INFO_STREAM(n->get_logger(), "Waiting for server thread to shutdown");
#else
    ROS_INFO_STREAM("Waiting for server thread to shutdown");
#endif
    pthread_join(server_thread_handle, nullptr);
#ifdef XBOT_ROS2
    RCLCPP_INFO_STREAM(n->get_logger(), "Server shut down");
#else
    ROS_INFO_STREAM("Server shut down");
#endif

    return 0;
}
