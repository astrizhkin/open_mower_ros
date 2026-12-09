// ROS 2 (rclcpp) translation (H5, h5-brief §3.2). Behaviour is a byte-for-byte read of the
// ROS 1 original's logic; only the transport and parameter plumbing move. The default node
// name "slip_detector" is kept (ROS 1 ros::init name; the launch tree's name="antislip"
// overrides it on the wire via __name, exactly like the roslaunch name= attribute did —
// EXPECTED_NODES :16 pins the override).
// §2.6: imu_in/twist_in are node-relative names remapped in launch (_comms.launch.py:57);
// the six tuning parameters are declared with the original defaults (H4 declaration rule —
// they are parameters this node reads).
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Vector3.h>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <list>

rclcpp::Node::SharedPtr gnode;  // the ROS 1 global `n` equivalent

struct StampedValue {
  double value;
  double time;//ros time in seconds
};

std::list<StampedValue> imu_angular_value_series;
//std::list<StampedValue> pose_linear_value_series;
std::list<StampedValue> wheel_angular_value_series;
//std::list<StampedValue> wheel_linear_value_series;
double sum_imu_rotation;
//double sum_pose_motion;
double sum_wheel_rotation;
//double sum_wheel_motion;

rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;

bool angularSlip;
// ROS-sourced zero stamp: the slip math subtracts these against message stamps
// (rclcpp Time operators throw on source mismatch — same fix as mower_comms.cpp, H5)
rclcpp::Time angularSlipStarted(0, 0, RCL_ROS_TIME);

//configuration
double antislipVel;
double angularAntislipTimeout;
double integrationTime;
double absoluteAngularDifference;
//double relativeAngularDifference;
double wheelNoiseAngularThreshold;
double slipRatoThreshold;

void cleanOldValues(std::list<StampedValue>& list, double &sum, double delete_up_to_time) {
  std::list<StampedValue>::iterator it = list.begin();
  for (; it != list.end(); ) {
    if(it->time >= delete_up_to_time) {
      break;
    }
    sum -= it->value;
    it = list.erase(it);  
  }
}

void addValue(std::list<StampedValue>& list, double &sum, double value, double time) {
  if(!list.empty()){
    StampedValue &last_value = list.back();

    double dt = time - last_value.time;
    double change_dt = value * dt;
    //RCLCPP_INFO_STREAM(gnode->get_logger(), "[antislip] add "<<name<<" val "<<value<<" dt "<<dt<<" res"<<change_dt);
    StampedValue new_value = {.value = change_dt, .time = time};
    list.push_back(new_value);
    sum += change_dt;
  }else{
    StampedValue new_value = {.value = 0, .time = time};
    list.push_back(new_value);
  }
  
  cleanOldValues(list, sum, time - integrationTime);
}

double sum(std::list<StampedValue>& list) {
  double sum = 0;
  std::list<StampedValue>::iterator it = list.begin();
  for (; it != list.end(); ++it) {
    sum+=it->value;
  }
  return sum;
}

void onImu(sensor_msgs::msg::Imu::SharedPtr msg) {
  //tf2::Vector3 imu_accel(msg->linear_acceleration.x,msg->linear_acceleration.y,msg->linear_acceleration.z);
  //tf2::Vector3 imu_gyro(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  double new_message_time = rclcpp::Time(msg->header.stamp).seconds();
  addValue(imu_angular_value_series, sum_imu_rotation, msg->angular_velocity.z, new_message_time);

  //double sum_imu_rotation = sum(imu_angular_value_series);
  //double sum_wheel_rotation = sum(wheel_angular_value_series);

  //double sum_pose_motion = sum(pose_linear_value_series);
  //double sum_wheel_motion = sum(wheel_linear_value_series);

  //RCLCPP_WARN_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 1000,"[antislip] ROT imu="<<sum_imu_rotation<<" wheel="<<sum_wheel_rotation<<
  //                " LIN pose="<<sum_pose_motion<<" wheel="<<sum_wheel_motion<<
  //                " sizes("<<imu_angular_value_series.size()<<","<<wheel_angular_value_series.size()<<","<<pose_linear_value_series.size()<<","<<wheel_linear_value_series.size()<<")");
  
  //core formula from automotive systems:                                                                                                          
  // Slip ratio s = (V_wheel - V_chassis) / V_wheel
  float slipRatio = abs(sum_wheel_rotation) < wheelNoiseAngularThreshold ? 0 :
    abs ( (sum_wheel_rotation - sum_imu_rotation) / sum_wheel_rotation );

  //bool slipDetected = abs(sum_wheel_rotation) > relativeAngularDifference*abs(sum_imu_rotation) 
  //                    && abs(sum_wheel_rotation-sum_imu_rotation)>absoluteAngularDifference;

  //if(slipDetected){
  //  RCLCPP_INFO_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 500,"[antislip] Detected! Slip ratio " << slipRatio << " Integral IMU=" <<sum_imu_rotation<<" Wheel="<<sum_wheel_rotation);
  //} else if (slipRatio > slipRatoThreshold) {
  //  RCLCPP_INFO_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 500,"[antislip] Slip ratio " << slipRatio << " Integral IMU="<<sum_imu_rotation<<" Wheel="<<sum_wheel_rotation);
  //}
  bool slipDetected = slipRatio > slipRatoThreshold;

  if(slipDetected) {
    if(!angularSlip) {
      if(abs(sum_wheel_rotation-sum_imu_rotation)>absoluteAngularDifference*10) {
        RCLCPP_ERROR_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 500,"[antislip] Angular slip unplausible difference. Integral rotations IMU="<<sum_imu_rotation<<" Wheel="<<sum_wheel_rotation);
      }else{
        RCLCPP_WARN_STREAM(gnode->get_logger(), "[antislip] Angular slip started. Integral rotations IMU="<<sum_imu_rotation<<" Wheel="<<sum_wheel_rotation<<" Slip ratio=" << slipRatio);
        angularSlip = true;
        angularSlipStarted = rclcpp::Time(msg->header.stamp);
      }
      //refresh accumulators
      sum_imu_rotation = sum(imu_angular_value_series);
      sum_wheel_rotation = sum(wheel_angular_value_series);
    }
  }else{
    if(angularSlip) {
      RCLCPP_WARN_STREAM(gnode->get_logger(), "[antislip] Angular slip ended in "<<(rclcpp::Time(msg->header.stamp) - angularSlipStarted).seconds()<<"s");
    }
    angularSlip = false;
  }

  if (angularSlip && (rclcpp::Time(msg->header.stamp) - angularSlipStarted).seconds() > angularAntislipTimeout) {
    RCLCPP_WARN_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 500,"[antislip] Angular antislip activated. Integral rotations IMU="<<sum_imu_rotation<<" Wheel="<<sum_wheel_rotation);
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = antislipVel;
    cmd.angular.z = 0.0;
    cmd_vel_pub->publish(cmd);
  }

}

// void onOdomIn(nav_msgs::msg::Odometry::SharedPtr msg) {
//   double new_message_time = rclcpp::Time(msg->header.stamp).seconds();
//   addValue(pose_linear_value_series,sum_pose_motion, msg->twist.twist.linear.x,new_message_time);
// }


void onTwistIn(geometry_msgs::msg::TwistStamped::SharedPtr msg) {
  double new_message_time = rclcpp::Time(msg->header.stamp).seconds();
  addValue(wheel_angular_value_series, sum_wheel_rotation, msg->twist.angular.z, new_message_time);
  //addValue(wheel_linear_value_series, sum_wheel_motion, msg->twist.twist.linear.x,new_message_time);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  gnode = std::make_shared<rclcpp::Node>("slip_detector");

  cmd_vel_pub = gnode->create_publisher<geometry_msgs::msg::Twist>("/antislip_vel", 1);

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub =
      gnode->create_subscription<sensor_msgs::msg::Imu>("imu_in", 10, onImu);
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub =
      gnode->create_subscription<geometry_msgs::msg::TwistStamped>("twist_in", 10, onTwistIn);
  //rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub =
  //    gnode->create_subscription<nav_msgs::msg::Odometry>("odom3d_in", 10, onOdomIn);
  gnode->declare_parameter("integration_time", 2.0);
  integrationTime = gnode->get_parameter("integration_time").as_double();
  RCLCPP_INFO_STREAM(gnode->get_logger(), "[antislip] Configured integration time: " << integrationTime);
  //if (paramNh.param("relative_angular_difference", relativeAngularDifference, 10.0)) {
  //  RCLCPP_INFO_STREAM(gnode->get_logger(), "[antislip] Configured relative angular difference: " << relativeAngularDifference);
  //}
  gnode->declare_parameter("absolute_angular_difference", 0.45);
  absoluteAngularDifference = gnode->get_parameter("absolute_angular_difference").as_double();
  RCLCPP_INFO_STREAM(gnode->get_logger(), "[antislip] Configured absolute angular difference: " << absoluteAngularDifference);
  gnode->declare_parameter("slip_ratio_threshold", 0.95);
  slipRatoThreshold = gnode->get_parameter("slip_ratio_threshold").as_double();
  RCLCPP_INFO_STREAM(gnode->get_logger(), "[antislip] Configured slip ratio threshold: " << slipRatoThreshold);
  gnode->declare_parameter("wheel_noise_angular_threshold", 0.1);
  wheelNoiseAngularThreshold = gnode->get_parameter("wheel_noise_angular_threshold").as_double();
  RCLCPP_INFO_STREAM(gnode->get_logger(), "[antislip] Configured wheel noise angular threshold: " << wheelNoiseAngularThreshold);
  gnode->declare_parameter("antislip_vel", 0.3);
  antislipVel = gnode->get_parameter("antislip_vel").as_double();
  RCLCPP_INFO_STREAM(gnode->get_logger(), "[antislip] Configured antislip_vel: " << antislipVel);
  gnode->declare_parameter("angular_antislip_timeout", 1.0);
  angularAntislipTimeout = gnode->get_parameter("angular_antislip_timeout").as_double();
  RCLCPP_INFO_STREAM(gnode->get_logger(), "[antislip] Configured angular antislip temeout: " << angularAntislipTimeout);

  //here we may need
  //1. cmd veleocity
  //2. actual cmd reported by each motor driver?
  //3. actual wheel velocities?

  //ros::Subscriber rear_state_sub =
  //    n.subscribe("/rear/hoverboard_driver/state", 0, onRearStateReceived, ros::TransportHints().tcpNoDelay(true));
  //ros::Subscriber front_state_sub =
  //    n.subscribe("/front/hoverboard_driver/state", 0, onFrontStateReceived, ros::TransportHints().tcpNoDelay(true));

  //#ifdef HOVERBOARD_ODOM
  //  ros::Subscriber rear_odom_sub =
  //    n.subscribe("/rear/velocity_controller/odom", 0, onRearOdomReceived, ros::TransportHints().tcpNoDelay(true));
  //  ros::Subscriber front_odom_sub =
  //    n.subscribe("/front/velocity_controller/odom", 0, onFrontOdomReceived, ros::TransportHints().tcpNoDelay(true));
  //#endif

  rclcpp::spin(gnode);  // the ros::spin() equivalent: main thread services the two subs

  // H4 rc-134 discipline: release endpoints, then the node, then shutdown.
  twist_sub.reset();
  imu_sub.reset();
  cmd_vel_pub.reset();
  gnode.reset();
  rclcpp::shutdown();

  return 0;
}
