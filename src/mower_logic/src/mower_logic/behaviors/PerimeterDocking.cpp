#include "mower_logic/service_call.h"
#include "PerimeterDocking.h"

#include "IdleBehavior.h"
#include "mower_msgs/msg/perimeter.hpp"
#include "mower_msgs/srv/perimeter_control_srv.hpp"

#define MIN_SIGNAL 5
#define SEARCH_SPEED 0.1
#define ANGULAR_SPEED 0.5

/* Distance from center to outer coil */
#define COIL_Y_OFFSET 0.11
/* Distance from rear axis to coils */
#define COIL_X_OFFSET 0.40

#define FOLLOW_STATE_FOLLOW 0
#define FOLLOW_STATE_TURN_IN 1
#define FOLLOW_STATE_TURN_OUT 2

extern rclcpp::CallbackGroup::SharedPtr serviceClientGroup;  // task-299, see mower_logic.cpp
extern rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
extern mower_msgs::msg::Status getStatus();
extern void setGPS(bool enabled, std::string reason);

static rclcpp::Subscription<mower_msgs::msg::Perimeter>::SharedPtr perimeterSubscriber;
static rclcpp::Client<mower_msgs::srv::PerimeterControlSrv>::SharedPtr perimeterClient;

static mower_msgs::msg::Perimeter lastPerimeter;
static int perimeterUpdated = 0;
static int direction;  // 1 if we approach counter clockwise, -1 for clockwise
/* Sensitivty of the coils, sign makes calibration*rawSignal positive inside the perimeter */
static double calibrationLeft, calibrationRight, maxCenter;
static int signCenter;

PerimeterSearchBehavior PerimeterSearchBehavior::INSTANCE;
PerimeterDockingBehavior PerimeterDockingBehavior::INSTANCE;
PerimeterUndockingBehavior PerimeterUndockingBehavior::INSTANCE;
PerimeterMoveToGpsBehavior PerimeterMoveToGpsBehavior::INSTANCE;

static void perimeterReceived(const mower_msgs::msg::Perimeter::SharedPtr msg) {
  lastPerimeter = *msg;
  perimeterUpdated = 1;
}

static Behavior* shutdownConnections() {
  mower_logic::ServiceCall<mower_msgs::srv::PerimeterControlSrv> p;
  p.request.listen_on = 0;
  if (mower_logic::callService(*perimeterClient, nodeContext, p)) {
    RCLCPP_INFO(lg(), "Perimeter deactivated.");
  } else {
    RCLCPP_ERROR(lg(), "Failed to deactivate perimeter.");
  }
  perimeterSubscriber.reset();
  perimeterClient.reset();
  return &IdleBehavior::INSTANCE;
}

static int isPerimeterUpdated() {
  if (perimeterUpdated) {
    perimeterUpdated = 0;
    return 1;
  }
  return 0;
}

static float innerSignal() {
  return direction > 0 ? lastPerimeter.left * calibrationLeft : lastPerimeter.right * calibrationRight;
}

static float outerSignal() {
  return direction > 0 ? lastPerimeter.right * calibrationRight : lastPerimeter.left * calibrationLeft;
}

int PerimeterSearchBehavior::configured(const mower_logic::MowerLogicConfig& config) {
  return config.perimeter_signal != 0;
}

std::string PerimeterSearchBehavior::state_name() {
  return "DOCKING";
}

Behavior* PerimeterSearchBehavior::execute() {
  if (!setupConnections()) return shutdownConnections();
  rclcpp::Rate rate(10);
  int tries = 100;
  int toFind = 5;
  /* Wait ten seconds for initial perimeter signal */
  while (tries-- && toFind) {
    if (isPerimeterUpdated()) {
      toFind--;
    }
    rate.sleep();
  }

  if (toFind) {
    RCLCPP_ERROR(lg(), "Failed to activate perimeter");
    return shutdownConnections();
  }

  /* We expect to be currently outside the perimeter wire => negative signal */
  calibrationLeft = calibrationRight = signCenter =
      lastPerimeter.left < 0 ? 1 : -1;  // Determine polarity of the cable.

  if (innerSignal() > -MIN_SIGNAL || outerSignal() > -MIN_SIGNAL) {
    RCLCPP_ERROR(lg(), "Signal too weak.");
    return shutdownConnections();
  }
  calibrationLeft /= fabs(lastPerimeter.left);
  maxCenter = fabs(lastPerimeter.center);
  calibrationRight /= fabs(lastPerimeter.right);

  geometry_msgs::msg::Twist vel;
  /* Move straight until one of the signals changes to positive (inside) */
  vel.angular.z = 0;
  vel.linear.x = SEARCH_SPEED;
  tries = 10;  // One second to next perimeter msg.
  while (tries-- > 0) {
    cmd_vel_pub->publish(vel);
    rate.sleep();
    if (isPerimeterUpdated()) {
      tries = 10;
      if (innerSignal() > 0 || outerSignal() > 0) break;
    }
  }

  if (!tries) {
    RCLCPP_ERROR(lg(), "Signal timeout");
    return shutdownConnections();
  }

  /* Move further until the wheels are over the perimeter (approx. 30 cm) */
  for (tries = 20; tries-- > 0;) {
    cmd_vel_pub->publish(vel);
    rate.sleep();
  }

  return &PerimeterDockingBehavior::INSTANCE;
}

int PerimeterUndockingBehavior::configured(const mower_logic::MowerLogicConfig& config) {
  return config.perimeter_signal != 0 && config.undock_distance > 1.0;
}

std::string PerimeterUndockingBehavior::state_name() {
  return "UNDOCKING";
}

Behavior* PerimeterUndockingBehavior::execute() {
  if (!setupConnections()) return shutdownConnections();
  rclcpp::Rate rate(10);
  int tries = 100;
  int toFind = 5;
  /* Wait ten seconds for initial perimeter signal */
  while (tries-- && toFind) {
    if (isPerimeterUpdated()) {
      toFind--;
    }
    rate.sleep();
  }

  if (toFind) {
    RCLCPP_ERROR(lg(), "Failed to activate perimeter");
    return shutdownConnections();
  }

  geometry_msgs::msg::Twist vel;
  /* Move straight back 0.5 m */
  vel.angular.z = 0;
  vel.linear.x = -SEARCH_SPEED;
  double travelled = 0;
  while (travelled < 0.5) {
    cmd_vel_pub->publish(vel);
    rate.sleep();
    travelled += std::chrono::duration<double>(rate.period()).count() * SEARCH_SPEED;
  }

  // Determine polarity of the cable.
  calibrationLeft = calibrationRight = signCenter = 1;
  if (innerSignal() < 0) calibrationLeft = calibrationRight = signCenter = -1;

  float maxLeft = lastPerimeter.left * calibrationLeft;
  maxCenter = fabs(lastPerimeter.center);
  float maxRight = lastPerimeter.right * calibrationRight;
  ;

  /* Now make a 180 degree turn inwards */
  vel.angular.z = direction * ANGULAR_SPEED;
  vel.linear.x = 0;
  tries = 240;
  while (innerSignal() > 0 && --tries) {
    cmd_vel_pub->publish(vel);
    rate.sleep();
    if (isPerimeterUpdated()) {
      float x = lastPerimeter.left * calibrationLeft;
      if (x > maxLeft) maxLeft = x;
      x = fabs(lastPerimeter.center);
      if (x > maxCenter) maxCenter = x;
      x = lastPerimeter.right * calibrationRight;
      if (x > maxRight) maxRight = x;
    }
  }
  if (!tries) {
    RCLCPP_ERROR(lg(), "Could not turn inwards");
    return shutdownConnections();
  }

  if (maxLeft < MIN_SIGNAL || maxRight < MIN_SIGNAL) {
    RCLCPP_ERROR(lg(), "Signal too weak.");
    return shutdownConnections();
  }

  /* After turning we toggle turning direction */
  direction = -direction;
  calibrationLeft /= maxLeft;
  calibrationRight /= maxRight;
  return &PerimeterMoveToGpsBehavior::INSTANCE;
}

std::string PerimeterDockingBehavior::state_name() {
  return "DOCKING";
}

Behavior* PerimeterDockingBehavior::arrived() {
  if (travelled > config.docking_distance) {
    RCLCPP_WARN(lg(), "Travelled %.f meters before reaching the station", travelled);
    return &IdleBehavior::INSTANCE;
  }
  if (getStatus().v_charge > 5.0) {
    chargeSeen++;
    if (chargeSeen >= 2) {
      chargeSeen = 0;
      return &IdleBehavior::DOCKED_INSTANCE;
    }
  } else {
    chargeSeen = 0;
  }
  return NULL;
}

Behavior* PerimeterFollowBehavior::execute() {
  rclcpp::Rate rate(10);
  geometry_msgs::msg::Twist vel;
  travelled = 0;
  int state = FOLLOW_STATE_FOLLOW;
  double travelTimeSinceUpdate = 0;
  double lastAlpha0 = 0;
  int tries = 0;
  perimeterUpdated = 1;  // Use first measurement
  Behavior* toReturn;
  double drift = 0;            // The angular velocity of the mower, if we want to go strait on.
  double averageInterval = 5;  // Average five seconds.
  while (nodeContext->is_valid() && !(toReturn = arrived())) {
    if (!isPerimeterUpdated()) {
      cmd_vel_pub->publish(vel);
      rate.sleep();
      if (tries && --tries == 0) {
        RCLCPP_ERROR(lg(), "Timeout of action %d", state);
        toReturn = &IdleBehavior::INSTANCE;
        break;
      }
      double d = std::chrono::duration<double>(rate.period()).count();
      travelled += d * vel.linear.x;
      travelTimeSinceUpdate += d;
      continue;
    }
    /* Turn into direction of perimeter */
    if (innerSignal() < 0) {
      /* Inner coil is outside */
      vel.linear.x = 0;
      vel.angular.z = ANGULAR_SPEED * direction;
      if (state != FOLLOW_STATE_TURN_IN) {
        tries = 240;
        state = FOLLOW_STATE_TURN_IN;
      }
    } else if (outerSignal() > 0) {
      /* Outer coil is inside */
      vel.linear.x = 0;
      vel.angular.z = -ANGULAR_SPEED * direction;
      if (state != FOLLOW_STATE_TURN_OUT) {
        tries = 240;
        state = FOLLOW_STATE_TURN_OUT;
      }
    } else {
      vel.linear.x = SEARCH_SPEED;
      if (fabs(lastPerimeter.center) > maxCenter) {
        maxCenter = fabs(lastPerimeter.center);
      }
      double c = lastPerimeter.center * signCenter;
      /* Signal of the center coil is proportional to distance from the wire */
      /* y0: Position of the wire in mower coordinates */
      double y0 = -direction * COIL_Y_OFFSET * c / maxCenter;
      double alpha0 = y0 / COIL_X_OFFSET;  // deflection
      if (state != FOLLOW_STATE_FOLLOW) {
        state = FOLLOW_STATE_FOLLOW;
        tries = 0;
      } else {
        if (travelTimeSinceUpdate > 0) {
          double d0 = -vel.angular.z + (alpha0 - lastAlpha0) / travelTimeSinceUpdate; /* rad/s */
          double f = exp(-travelTimeSinceUpdate / averageInterval);
          drift = drift * f + d0 * (1 - f);
        }
      }
      vel.angular.z = drift + alpha0 / 2;  // Correct deflection within 2 seconds
      if (vel.angular.z > ANGULAR_SPEED)
        vel.angular.z = ANGULAR_SPEED;
      else if (vel.angular.z < -ANGULAR_SPEED)
        vel.angular.z = -ANGULAR_SPEED;
      travelTimeSinceUpdate = 0;
      lastAlpha0 = alpha0;
    }
  }
  /* And stop */
  vel.linear.x = 0;
  vel.angular.z = 0;
  cmd_vel_pub->publish(vel);
  shutdownConnections();
  return toReturn;
}

void PerimeterBase::enter() {
  paused = aborted = false;
}

void PerimeterBase::exit() {
}

void PerimeterBase::reset() {
}

uint8_t PerimeterBase::get_sub_state() {
  return 1;
}

uint8_t PerimeterBase::get_state() {
  return mower_msgs::msg::HighLevelStatus::HIGH_LEVEL_STATE_AUTONOMOUS;
}

bool PerimeterBase::needs_gps() {
  return false;
}

bool PerimeterBase::redirect_joystick() {
  return false;
}

void PerimeterBase::handle_action(const std::string& action, const std::string& parameters) {
}

/**
 * @return success
 */
int PerimeterBase::setupConnections() {
  // ROS 1 queue 0 + tcpNoDelay -> reliable with depth 50 (rclcpp has no unbounded depth).
  perimeterSubscriber = n->create_subscription<mower_msgs::msg::Perimeter>(
      "/mower/perimeter", rclcpp::QoS(50), perimeterReceived);
  perimeterClient = n->create_client<mower_msgs::srv::PerimeterControlSrv>(
      "/mower_service/perimeter_listen", rclcpp::ServicesQoS(), serviceClientGroup);
  mower_logic::ServiceCall<mower_msgs::srv::PerimeterControlSrv> p;
  direction = config.perimeter_signal > 0 ? 1 : -1;
  p.request.listen_on = direction * config.perimeter_signal;
  if (mower_logic::callService(*perimeterClient, nodeContext, p)) {
    RCLCPP_INFO(lg(), "Perimeter activated");
    return 1;
  }
  RCLCPP_ERROR(lg(), "Failed to activate perimeter");
  return 0;
}

void PerimeterMoveToGpsBehavior::enter() {
  setGPS(true,"perimeter docking");
}

std::string PerimeterMoveToGpsBehavior::state_name() {
  return "UNDOCKING";
}

Behavior* PerimeterMoveToGpsBehavior::arrived() {
  return travelled >= config.undock_distance - 0.9 ? &MowingBehavior::INSTANCE : NULL;
}
