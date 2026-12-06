//
// Created by Clemens Elflein on 22.11.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// ROS 2 (rclcpp) port — task-281.
//
// This node is launched by nothing. It is kept because it is the only written-down example of how
// a sensor reaches the product surface: a latched SensorInfo on
// `xbot_monitoring/sensors/<sensor_id>/info`, then SensorDataDouble on `…/data` at 1 Hz, which
// xbot_monitoring discovers and puts on the wire as `sensors/<sensor_id>/bson`. A sensor
// integrator reading this file learns the protocol; that is worth one compiled binary.
//
// The port is a substitution, with one QoS decision: the ROS 1 info publisher was latched
// (`advertise(…, 1, true)`), so it is `transient_local` here — otherwise a xbot_monitoring that
// starts after this node would never see the sensor description, and the sensor would be absent
// from `sensor_infos/bson` forever.
//
#include <rclcpp/rclcpp.hpp>
#include "xbot_msgs/msg/sensor_info.hpp"
#include "xbot_msgs/msg/sensor_data_double.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("xbot_sensor_example");

    xbot_msgs::msg::SensorInfo my_info;

    my_info.has_critical_high = false;
    my_info.has_critical_low = false;
    my_info.has_min_max = true;
    my_info.min_value = -5;
    my_info.max_value = 105.0;
    my_info.value_type = xbot_msgs::msg::SensorInfo::TYPE_DOUBLE;
    my_info.value_description = xbot_msgs::msg::SensorInfo::VALUE_DESCRIPTION_TEMPERATURE;
    my_info.unit = "deg C";
    my_info.sensor_id = "some_temperature";
    my_info.sensor_name = "Some Temperature";

    rclcpp::Publisher<xbot_msgs::msg::SensorInfo>::SharedPtr sensor_info_publisher =
        node->create_publisher<xbot_msgs::msg::SensorInfo>(
            "xbot_monitoring/sensors/" + my_info.sensor_id + "/info", rclcpp::QoS(1).transient_local());
    rclcpp::Publisher<xbot_msgs::msg::SensorDataDouble>::SharedPtr sensor_data_publisher =
        node->create_publisher<xbot_msgs::msg::SensorDataDouble>(
            "xbot_monitoring/sensors/" + my_info.sensor_id + "/data", rclcpp::QoS(1));
    sensor_info_publisher->publish(my_info);

    xbot_msgs::msg::SensorDataDouble data;

    rclcpp::WallRate sensorRate(1.0);
    int i = 0;
    while(rclcpp::ok()) {
        // Generate some data here
        data.stamp = node->get_clock()->now();
        data.data = (std::sin((i++) / 10.0) + 0.5) * 50.0;

        // Publish the data
        sensor_data_publisher->publish(data);
        sensorRate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
