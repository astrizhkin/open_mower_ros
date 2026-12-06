// Created by Clemens Elflein on 2/21/22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// This work is licensed under a Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License.
//
// Feel free to use the design in your private/educational projects, but don't try to sell the design or products based on it without getting my consent first.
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
#ifndef SRC_DEBUGBEHAVIOR_H
#define SRC_DEBUGBEHAVIOR_H

#include "mower_logic/nav_adapters.h"
#include "Behavior.h"
#include "IdleBehavior.h"
#include "DockingBehavior.h"
#include "mower_logic/node_state.h"
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "MowingBehavior.h"
#include "xbot_msgs/msg/absolute_pose.hpp"


class DebugBehavior : public Behavior {
public:
    static DebugBehavior INSTANCE;

    DebugBehavior();
private:
    geometry_msgs::msg::PoseStamped docking_pose_stamped;
    bool gpsRequired;

    bool waitForGPS();

    void circle(nav_msgs::msg::Path &path, double radius);
    void ellipse(nav_msgs::msg::Path &path, double hRad, double vRad);
    void eight(nav_msgs::msg::Path &path, double hRad, double vRad);
    void zigzag(nav_msgs::msg::Path &path, double length, double height);
    void square(nav_msgs::msg::Path &path, double width);
    void rectangle(nav_msgs::msg::Path &path, double width, double height);

public:
    std::string state_name() override;

    Behavior *execute() override;

    void enter() override;

    void exit() override;

    void reset() override;

    bool needs_gps() override;

    bool redirect_joystick() override;

    uint8_t get_state() override;

    void handle_action(const std::string& action, const std::string& parameters = std::string()) override;

    void update_actions(bool enable);
};


#endif //SRC_DEBUGBEHAVIOR_H
