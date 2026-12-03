/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2018 David V. Lu!!
 *  Copyright (c) 2020, Bytes Robotics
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

#ifndef RANGE_SENSOR_LAYER_RANGE_SENSOR_LAYER_H_
#define RANGE_SENSOR_LAYER_RANGE_SENSOR_LAYER_H_

#include <functional>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace range_sensor_layer
{

/**
 * @class RangeSensorLayer
 * @brief Takes in IR/Sonar/similar point measurement sensors and populates in costmap
 *
 * This is the FORK's layer, not nav2's shipped `nav2_costmap_2d::RangeSensorLayer`.
 * The ruling is plan §12.6 (task-195, proposal f): the shipped layer is the stock
 * upstream model — 9 declared parameters, one hard-coded gamma exponent, no decay, no
 * `NO_INFORMATION` guard in update_cell, the `1.2·d` update box — while the live
 * `params/uss_costmap_params.yaml` sets six parameters the shipped layer does not have.
 * Adopting nav2's class would delete the US tuning and re-import the "creeping phantom
 * wall" defect the fork fixed, on the costmap `uss_slowdown_costmap` brakes on.
 *
 * What the port changed is the HOST, not the model: the base class is
 * `nav2_costmap_2d::CostmapLayer` (was `costmap_2d::CostmapLayer`), the parameter
 * mechanism is `declareParameter` + `node->get_parameter(name_ + "." + …)` (was a
 * `dynamic_reconfigure` server, which has no Jazzy release — plan §4b), and the message
 * and time types are the rosidl / rclcpp ones. The sensor model, the two gamma
 * profiles, the thickness floor and band offset, the world-lattice decay keys and the
 * `NO_INFORMATION` guard are carried over unchanged.
 */
class RangeSensorLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  enum class InputSensorType
  {
    VARIABLE,
    FIXED,
    ALL
  };

  /**
   * @brief A constructor
   */
  RangeSensorLayer();

  /**
   * @brief A destructor
   */
  ~RangeSensorLayer() override;

  /**
   * @brief Initialization process of layer on startup
   */
  void onInitialize() override;

  /**
   * @brief Update the bounds of the master costmap by this layer's update dimensions
   * @param robot_x X pose of robot
   * @param robot_y Y pose of robot
   * @param robot_yaw Robot orientation
   * @param min_x X min map coord of the window to update
   * @param min_y Y min map coord of the window to update
   * @param max_x X max map coord of the window to update
   * @param max_y Y max map coord of the window to update
   */
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  /**
   * @brief Update the costs in the master costmap in the window
   * @param master_grid The master costmap grid to update
   * @param min_i,min_j,max_i,max_j the update window in master-grid cell indices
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
   * True, as in nav2's own layer: this layer lowers master cells when
   * `allow_clearing_` is set (the sole-layer uss_costmap case), and the host costmap
   * needs to know that before it decides whether unknown space is meaningful.
   */
  bool isClearable() override;

private:
  void removeOutdatedReadings();

  /**
   * @brief Handle an incoming Range message to populate into costmap
   */
  void bufferIncomingRangeMsg(const sensor_msgs::msg::Range::SharedPtr range_message);

  /**
   * @brief Processes all sensors into the costmap buffered from callbacks
   */
  void updateCostmap();

  /**
   * @brief Update the actual costmap with the values processed
   */
  void updateCostmap(sensor_msgs::msg::Range & range_message, bool clear_sensor_cone);

  /**
   * @brief Process general incoming range sensor data. If min=max ranges,
   * fixed processor callback is used, else uses variable callback
   */
  void processRangeMsg(sensor_msgs::msg::Range & range_message);

  /**
    * @brief Process fixed range incoming range sensor data
    */
  void processFixedRangeMsg(sensor_msgs::msg::Range & range_message);

  /**
    * @brief Process variable range incoming range sensor data
    */
  void processVariableRangeMsg(sensor_msgs::msg::Range & range_message);

  /**
   * @brief Reset the angle min/max x, and min/max y values
   */
  void resetRange();

  /**
   * @brief Get the gamma value for an angle, theta
   * @param exp gamma exponent (mark or clear profile, see gamma_exp /
   *        gamma_exp_clear)
   */
  inline double gamma(double theta, double exp);

  /**
   * @brief Get the delta value for an angle, phi
   */
  inline double delta(double phi);

  /**
   * @brief Apply the sensor model of the layer for range sensors
   */
  inline double sensor_model(double r, double phi, double theta);

  /**
   * @brief Get angles
   */
  inline void get_deltas(double angle, double * dx, double * dy);

  /**
   * @brief Update the cost in a cell with information
   */
  inline void update_cell(
    double ox, double oy, double ot,
    double r, double nx, double ny, bool clear);

  /**
   * @brief Find probability value of a cost
   */
  inline double to_prob(unsigned char c)
  {
    return static_cast<double>(c) / nav2_costmap_2d::LETHAL_OBSTACLE;
  }

  /**
   * @brief Find cost value of a probability
   */
  inline unsigned char to_cost(double p)
  {
    return static_cast<unsigned char>(p * nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  /**
   * @brief Declare one parameter on the owning node, under this layer's name, with the
   *        bounds the ROS 1 `.cfg` declared for it.
   *
   * `Layer::declareParameter` has no descriptor argument (nav2 1.3.14), so the bounds
   * are transcribed through `nav2_util::declare_parameter_if_not_declared` — the same
   * call `Layer::declareParameter` makes internally — and `local_params_` is kept in
   * step by hand, because that is the base class's own record of what it declared.
   *
   * The bounds are a RECORD, not a gate: nav2's costmap nodes are created with
   * `automatically_declare_parameters_from_overrides(true)`, so a value that arrives
   * from yaml is declared before any layer runs and carries no descriptor. A value out
   * of range in yaml is therefore not rejected here. That is why the shipped VALUES in
   * `uss_costmap_params.yaml` had to be resolved by hand (plan §12.6) and not left to
   * the range check.
   */
  template<typename ParameterT>
  void declareBounded(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & param_name,
    const ParameterT & default_value,
    double min_value, double max_value,
    const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.name = param_name;
    descriptor.description = description;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = min_value;
    range.to_value = max_value;
    descriptor.floating_point_range.push_back(range);
    nav2_util::declare_parameter_if_not_declared(
      node, getFullName(param_name), rclcpp::ParameterValue(default_value), descriptor);
    local_params_.insert(param_name);
  }

  /**
   * @brief Declare a parameter with no numeric range (bool / string / string array).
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
   * @brief Fixed world-lattice key for a costmap cell, for marked_point_history_
   *
   * The key is the cell's index in the fixed world lattice. Costmap2D keeps
   * the rolling origin on that lattice (updateOrigin snaps it to a multiple
   * of resolution_), so the lattice does not move with the robot and the key
   * survives every origin update. Plain cell indices break there (the
   * renumbering after an origin move points at the wrong world cell), and
   * quantizing the cell's *center* world position to the lattice does not
   * round-trip through worldToMap: the center is a half-cell past the cell
   * edge, so the double rounding (llround at mark time, int(v+0.5) at clear
   * time) resolves some keys to the neighboring cell — depending on the
   * float value of the current origin — and the marked cell itself is never
   * freed. Integer-only arithmetic makes key -> cell exact for any origin.
   */
  inline std::pair<int, int> worldCellKey(unsigned int x, unsigned int y) const
  {
    return std::make_pair(static_cast<int>(x) + static_cast<int>(std::llround(origin_x_ / resolution_)),
                          static_cast<int>(y) + static_cast<int>(std::llround(origin_y_ / resolution_)));
  }

  std::function<void(sensor_msgs::msg::Range & range_message)> processRangeMessageFunc_;
  std::mutex range_message_mutex_;
  std::list<sensor_msgs::msg::Range> range_msgs_buffer_;
  // Fixed world-lattice index of a marked cell (see worldCellKey) -> time of
  // its last mark. Keyed by world lattice index rather than cell index: in a
  // rolling costmap the origin moves with the robot and renumbers every
  // cell, so cell-index keys would point at the wrong world cells after a
  // move and the decay could never clear what it marked.
  std::map<std::pair<int, int>, double> marked_point_history_;

  double max_angle_, phi_v_;
  // Exponent in gamma(theta) = 1 - (theta/max_angle_)^exp. Two profiles:
  // gamma_exp for MARKING (obstacle band + ramp, center-peaked trust) and
  // gamma_exp_clear for CLEARING (free space ahead of the reading, flatter
  // so blind/edge cells get a real clear instead of lingering).
  double gamma_exp_;
  double gamma_exp_clear_;
  double delta_slope_;  // tanh slope in delta(phi) = 1 - (1+tanh(delta_slope_*(phi-phi_v_)))/2
  double inflate_cone_;
  std::string global_frame_;

  double clear_threshold_, mark_threshold_;
  // sensor-model fill tuning: absolute min full obstacle thickness (m), and the
  // band-center offset as a fraction of the thickness (0 = at reading,
  // +/-0.5 = shift by half the thickness toward/away from the sensor).
  double min_obstacle_thickness_;
  double obstacle_center_offset_;
  bool clear_on_max_reading_;
  bool was_reset_;

  tf2::Duration transform_tolerance_;
  double no_readings_timeout_;
  rclcpp::Time last_reading_time_;
  unsigned int buffered_readings_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> range_subs_;
  double min_x_, min_y_, max_x_, max_y_;

  bool use_decay_;
  bool debug_publisher_;
  double pixel_decay_;
  // May updateCosts() lower master cells (strong clear -> FREE)?
  // false = legacy one-way merge (fill unknown + raise only) — safe when the
  // layer shares its costmap with static/contact layers; true = authoritative
  // merge, required when this layer is the SOLE layer of its costmap so that
  // decay can actually clear cells nothing else rewrites (uss_costmap).
  bool allow_clearing_;

  // The ROS 1 layer published its OWN grid on <layer>/costmap when
  // `debug_publisher: true` (the live uss_costmap config sets it), through
  // costmap_2d::Costmap2DPublisher. Two things changed on nav2 1.3.14, both measured on
  // the running graph at task/181-nav2-bringup @ 9d35fe6 rather than read off a header:
  //
  //   * nav2's Costmap2DPublisher cannot be built from a layer: its constructor wants a
  //     `nav2_util::LifecycleNode::WeakPtr`, while `Layer::node_` is the BASE
  //     `rclcpp_lifecycle::LifecycleNode::WeakPtr`, and a weak_ptr to base does not
  //     convert to a weak_ptr to derived.
  //   * the host already publishes every layer's grid by itself — `Costmap2DROS` holds
  //     `std::vector<std::unique_ptr<Costmap2DPublisher>> layer_publishers_`
  //     (costmap_2d_ros.hpp:359), and the bring-up graph really does carry
  //     `<layer>`, `<layer>_raw`, `<layer>_updates`, `<layer>_raw_updates` for
  //     `uss_layer` and for `contact_layer`.
  //
  // So this knob is a DUPLICATE of something nav2 now does for free, kept because the
  // live config sets it and because it keeps the ROS 1 topic name. Dropping it is the
  // follow-up decision — dropping the parameter instead would silently change the config
  // contract, which is not this port's call. What this publisher does NOT carry is the
  // GetCostmap service and the incremental update stream nav2's version offers.
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr debug_pub_;

  /**
   * @brief Publish this layer's OWN grid on <layer>/costmap - the `debug_publisher:
   * true` diagnostic the live uss_costmap config enables. See the member above for why
   * this is a hand-built OccupancyGrid rather than nav2's Costmap2DPublisher.
   */
  void publishDebugCostmap();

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
}  // namespace range_sensor_layer
#endif  // RANGE_SENSOR_LAYER_RANGE_SENSOR_LAYER_H_
