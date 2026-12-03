/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2025 Andrey Strizhkin
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef CONTACT_SENSOR_LAYER_CONTACT_SENSOR_LAYER_H_
#define CONTACT_SENSOR_LAYER_CONTACT_SENSOR_LAYER_H_

#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "contact_sensor_layer/msg/contact.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace contact_sensor_layer
{

/**
 * @class ContactSensorLayer
 * @brief Takes a contact signal (bumper) and populates the costmap with it
 *
 * ROS 2 port (task-193, plan §11.4/§12.6). Until this port the package built its
 * message interface ONLY, because the plugin's host — a costmap layer API — had no
 * Jazzy equivalent in this tree. The host is now nav2 1.3.14's
 * `nav2_costmap_2d::CostmapLayer`; the message on the wire is unchanged
 * (`contact_sensor_layer/msg/Contact`), which is the whole reason the interfaces were
 * built in the first place: the sim comms node publishes `mower/bumper` with that type.
 *
 * The parameter mechanism is the one §4b ruled for the whole tree: parameters are
 * declared on the node that owns the costmap and read once in `onInitialize()`; the
 * `dynamic_reconfigure` server is gone (no Jazzy release), and `cfg/ContactSensorLayer.cfg`
 * stays in the tree as the record of the parameter set.
 */
class ContactSensorLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  /**
   * @brief A constructor
   */
  ContactSensorLayer();

  /**
   * @brief A destructor
   */
  ~ContactSensorLayer() override;

  /**
   * @brief Initialization process of layer on startup
   */
  void onInitialize() override;

  /**
   * @brief Update the bounds of the master costmap by this layer's update dimensions
   */
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  /**
   * @brief Update the costs in the master costmap in the window
   */
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i,
    int min_j, int max_i, int max_j) override;

  /**
   * @brief Reset this costmap
   */
  void reset() override;

  /**
   * @brief Deactivate the layer
   */
  void deactivate() override;

  /**
   * @brief Activate the layer
   */
  void activate() override;

  /**
   * @brief If clearing operations should be processed on this layer or not.
   *
   * False: this layer only ever fills unknown cells and raises them to LETHAL — it
   * never lowers a cell that already has a value. (nav2 1.3.14's host does not call
   * this; it is a leftover of the ROS 1 API where it gated track_unknown_space. It is
   * stated here because the base class requires it and the answer is a fact about the
   * layer, not a placeholder.)
   */
  bool isClearable() override;

private:
  /**
   * @brief Declare one parameter on the owning node, under this layer's name.
   *
   * The three parameters of cfg/ContactSensorLayer.cfg are declared WITHOUT bounds:
   * the `.cfg` declared none for any of them, and plan §11.4 rules that "adding bounds
   * is a decision for the layer-port task, not a transcription". This port does not
   * make that decision; it transcribes.
   */
  template<typename ParameterT>
  void declarePlain(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & param_name,
    const ParameterT & default_value,
    const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.name = param_name;
    descriptor.description = description;
    nav2_util::declare_parameter_if_not_declared(
      node, getFullName(param_name), rclcpp::ParameterValue(default_value), descriptor);
    local_params_.insert(param_name);
  }

  /**
   * @brief Publish this layer's OWN grid on <layer>/costmap (the `debug_publisher`
   * diagnostic). nav2's Costmap2DPublisher takes a nav2_util::LifecycleNode::WeakPtr,
   * which a layer's base-typed node_ does not convert to — see the same note in
   * range_sensor_layer.
   */
  void publishDebugCostmap();

  /**
   * @brief Handle an incoming Contact message to populate into costmap
   */
  void bufferIncomingContactMsg(const contact_sensor_layer::msg::Contact::SharedPtr contact_message);

  /**
   * @brief Processes all sensors into the costmap buffered from callbacks
   */
  void updateCostmap();

  /**
   * @brief Update the actual costmap with the values processed
   */
  void updateCostmap(contact_sensor_layer::msg::Contact & contact_message);

  /**
   * @brief Process general incoming contact data.
   */
  void processContactMsg(contact_sensor_layer::msg::Contact & contact_message);

  /**
   * @brief Reset the angle min/max x, and min/max y values
   */
  void resetRange();

  /**
   * @brief Apply the sensor model of the layer for contact sensors
   */
  inline double sensor_model(double r, double phi, double theta);

  /**
   * @brief Update the cost in a cell with information
   */
  inline void update_cell(
    double ox, double oy, double ot,
    double r, double nx, double ny, bool clear);

  std::function<void(contact_sensor_layer::msg::Contact & contact_message)> processContactMessageFunc_;
  std::mutex contact_message_mutex_;
  std::list<contact_sensor_layer::msg::Contact> contact_msgs_buffer_;

  double obstacle_radius_, obstacle_forward_offset_;
  std::string global_frame_;

  bool was_reset_;

  tf2::Duration transform_tolerance_;
  double no_readings_timeout_;
  rclcpp::Time last_reading_time_;
  unsigned int buffered_readings_;
  std::vector<rclcpp::Subscription<contact_sensor_layer::msg::Contact>::SharedPtr> contact_subs_;
  double min_x_, min_y_, max_x_, max_y_;

  bool debug_publisher_;

  // The ROS 1 layer published its own grid on <layer>/costmap when `debug_publisher:
  // true`. nav2's Costmap2DPublisher cannot be built from a layer at 1.3.14 (its ctor
  // wants a nav2_util::LifecycleNode::WeakPtr; Layer::node_ is the base
  // rclcpp_lifecycle type), so the diagnostic is a plain OccupancyGrid on the same topic.
  // Measured on the bring-up graph at 9d35fe6, nav2's host ALREADY publishes each
  // layer's grid (`Costmap2DROS::layer_publishers_`, costmap_2d_ros.hpp:359 — the graph
  // carries /local_costmap/contact_layer and its _raw/_updates siblings), so this is a
  // duplicate kept for the ROS 1 topic name and the config contract; see the same note
  // in range_sensor_layer's header. The live costmap_common_params.yaml sets this false.
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr debug_pub_;

  /**
   * @brief Find the area of 3 points of a triangle
   */
  float area(int x1, int y1, int x2, int y2, int x3, int y3)
  {
    return fabs((x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2)) / 2.0);
  }

  /**
   * @brief Find the cross product of 3 vectors, A,B,C
   */
  int orient2d(int Ax, int Ay, int Bx, int By, int Cx, int Cy)
  {
    return (Bx - Ax) * (Cy - Ay) - (By - Ay) * (Cx - Ax);
  }
};
}  // namespace contact_sensor_layer
#endif  // CONTACT_SENSOR_LAYER_CONTACT_SENSOR_LAYER_H_
