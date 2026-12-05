// Created by Clemens Elflein on 3/28/22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// This work is licensed under a Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License.
//
// Feel free to use the design in your private/educational projects, but don't try to sell the design or products based
// on it without getting my consent first.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
//

// ROS 2 (ament / rclcpp) port — task-278. A standalone calibration helper: it is not started by any
// launch file, it subscribes to the magnetometer, prints the biases and exits when the operator
// presses enter. The ROS 1 shape is kept; the executor replaces AsyncSpinner and the release order
// (executor, then the subscription, then the node) is the same one the other two executables use.

#include <sensor_msgs/msg/magnetic_field.hpp>

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include "rclcpp/executors/single_threaded_executor.hpp"

#include "mower_logic/node_state.h"

// node_state.h declares these; every executable in this package defines its own set.
rclcpp::Node::SharedPtr n;
rclcpp::Clock::SharedPtr nodeClock;
rclcpp::Context::SharedPtr nodeContext;

double minX, minY, minZ, maxX, maxY, maxZ;

double filteredX, filteredY, filteredZ;
uint32_t valueCount = 0;

double filterFactor = 0.9;

void magReceived(const sensor_msgs::msg::MagneticField::SharedPtr msg) {
  if (valueCount == 0) {
    filteredX = msg->magnetic_field.x;
    filteredY = msg->magnetic_field.y;
    filteredZ = msg->magnetic_field.z;
    valueCount++;
    return;
  }

  valueCount++;

  filteredX = filterFactor * filteredX + (1.0 - filterFactor) * msg->magnetic_field.x;
  filteredY = filterFactor * filteredY + (1.0 - filterFactor) * msg->magnetic_field.y;
  filteredZ = filterFactor * filteredZ + (1.0 - filterFactor) * msg->magnetic_field.z;

  if (valueCount < 100) {
    return;
  }

  minX = std::min(minX, filteredX);
  minY = std::min(minY, filteredY);
  minZ = std::min(minZ, filteredZ);
  maxX = std::max(maxX, filteredX);
  maxY = std::max(maxY, filteredY);
  maxZ = std::max(maxZ, filteredZ);

  RCLCPP_INFO_STREAM_THROTTLE(lg(), clk(), 1000,
                              "\n"
                                  << "min_x = " << minX << "; max_x = " << maxX << "; x_bias = " << (minX + maxX) / 2.0
                                  << "\n"
                                  << "min_y = " << minY << "; max_y = " << maxY << "; y_bias = " << (minY + maxY) / 2.0
                                  << "\n"
                                  << "min_z = " << minZ << "; max_z = " << maxZ << "; z_bias = " << (minZ + maxZ) / 2.0
                                  << "\n");
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  n = std::make_shared<rclcpp::Node>("mag_calibration");
  nodeClock = n->get_clock();
  nodeContext = n->get_node_base_interface()->get_context();

  minX = minY = minZ = INFINITY;
  maxX = maxY = maxZ = -INFINITY;

  std::cout << "Rotate the mower around all axes and press enter once you are done.";
  std::this_thread::sleep_for(std::chrono::seconds(2));

  auto mag_sub = n->create_subscription<sensor_msgs::msg::MagneticField>("imu/mag", 100, magReceived);

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(n->get_node_base_interface());
  std::thread spinner([executor] { executor->spin(); });

  while (nodeContext->is_valid()) {
    std::string line;
    std::getline(std::cin, line);
    break;
  }

  std::cout << "Done, use the following lines in your config:\n"
            << "export OM_MAG_BIAS_X=" << (minX + maxX) / 2.0 << "\n"
            << "export OM_MAG_BIAS_Y=" << (minY + maxY) / 2.0 << "\n"
            << "export OM_MAG_BIAS_Z=" << (minZ + maxZ) / 2.0 << "\n";

  // Release order: executor, then the subscription, then the node.
  executor->cancel();
  spinner.join();
  executor.reset();
  mag_sub.reset();
  n.reset();

  return 0;
}
