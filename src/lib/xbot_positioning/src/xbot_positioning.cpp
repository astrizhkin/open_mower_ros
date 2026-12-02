//
// Created by Clemens Elflein on 27.10.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// ROS 2 (Jazzy) port. The structure is left as deployed: module-scope state and free
// callbacks, with one node handle. Rewriting it as a class would have been a larger diff
// than the migration, and a larger chance of changing behaviour that is not being migrated.
//
// What changed, and why, is recorded at each site rather than silently:
//   * time arithmetic: `ros::Time` subtraction and `.toSec()` do not exist here. Stamps are
//     carried as integer nanoseconds and compared as integers. There is no Duration object
//     to translate.
//   * `header.seq`: removed, not replaced. std_msgs/Header has no seq field in ROS 2 and no
//     replacement counter is invented — see the two sites.
//   * service responses: both are empty, as in the message definitions. ROS 1 returned true
//     from the handler; sending a response is the success signal here.
//   * the static base_link->gps lookup: same behaviour, same failure (the node exits 1).

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>            // tf2_ros::Buffer lives here in Jazzy; transform_listener.h alone is not enough
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>

#include "SystemModel.hpp"
#include "xbot_msgs/msg/absolute_pose.hpp"
#include "xbot_positioning/msg/kalman_state.hpp"
#include "xbot_positioning/srv/gps_control_srv.hpp"
#include "xbot_positioning/srv/set_pose_srv.hpp"
#include "xbot_positioning_core.h"

// The node. Every callback in this file is a free function in the deployed code, so the
// node is reachable the same way the publishers always were.
rclcpp::Node::SharedPtr gnode;

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_3d_pub;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_2d_pub;
rclcpp::Publisher<xbot_msgs::msg::AbsolutePose>::SharedPtr xbot_absolute_pose_pub;

// Debug Publishers
rclcpp::Publisher<xbot_positioning::msg::KalmanState>::SharedPtr kalman_state;
rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr dbg_expected_motion_vector;
rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr gps_velocity_pub;
rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr gps_baselink_pub;

std::shared_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster;

// The kalman filters
xbot::positioning::xbot_positioning_core core{};

// True, if we don't want to do gyro calibration on launch
bool skip_gyro_calibration;

bool has_gps;
xbot_msgs::msg::AbsolutePose last_gps;
bool gps_enabled = true;
int gps_outlier_count = 0;
int valid_gps_samples = 0;
// Was `ros::Time last_gps_time(0.0)`. Carried as integer nanoseconds; 0 is the same
// "never received" sentinel it was in ROS 1, and comparing it against now() yields the same
// large elapsed time.
int64_t last_gps_time_ns = 0;
uint64_t last_pose_update_epoch;
uint64_t last_orientation_update_epoch;

// True, if last_imu is valid and gyro_offset is valid
bool has_gyro;
sensor_msgs::msg::Imu last_imu;
int64_t gyro_calibration_start_ns = 0;

// Current speed calculated by wheel ticks
double odom_linear_velocity = 0.0;
double odom_angular_velocity = 0.0;

// Min speed for motion vector to be fed into kalman filter
double min_speed = 0.0;

// Max position accuracy to allow for GPS updates
double max_gps_accuracy;

// True, if we should publish debug topics (expected motion vector and kalman state)
bool publish_debug, publish_2d_odom;

// Antenna offset (offset between point of rotation and antenna)
tf2::Vector3 antenna_offset;

xbot_positioning::msg::KalmanState state_msg;

tf2::Vector3 normal_gravity_vector(0.0, 0.0, 9.81);
tf2::Vector3 accel_bias(0.0, 0.0, 0.0);
tf2::Vector3 gyro_bias(0.0, 0.0, 0.0);
int bias_samples_count;
bool skip_accelermoter_calibration = false;

// Stamps and clocks as integer nanoseconds. `rclcpp::Time` refuses to subtract two values
// with different clock types, which is a runtime throw in a callback; integer arithmetic
// cannot fail that way.
int64_t stamp_ns(const builtin_interfaces::msg::Time &t) {
    return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

int64_t now_ns() {
    return gnode->get_clock()->now().nanoseconds();
}

double ns_to_sec(int64_t ns) {
    return static_cast<double>(ns) / 1e9;
}

void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    tf2::Vector3 imu_accel(msg->linear_acceleration.x,msg->linear_acceleration.y,msg->linear_acceleration.z);
    tf2::Vector3 imu_gyro(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    double dt = ns_to_sec(stamp_ns(msg->header.stamp) - stamp_ns(last_imu.header.stamp));

    if (!has_gyro) {
        if (!skip_gyro_calibration) {
            if (bias_samples_count == 0) {
                RCLCPP_WARN_STREAM(gnode->get_logger(), "[xbot_positioning] Started IMU calibration. Robot must be in horizontal position.");
                gyro_calibration_start_ns = stamp_ns(msg->header.stamp);
                gyro_bias.setValue(0.0,0.0,0.0);
                if(!skip_accelermoter_calibration) {
                    accel_bias.setValue(0.0,0.0,0.0);
                } else {
                    RCLCPP_WARN_STREAM(gnode->get_logger(), "[xbot_positioning] Skipping acelermoter calibration.");
                }
            }
            gyro_bias += imu_gyro;
            if(!skip_accelermoter_calibration) {
                accel_bias += imu_accel;
            }
            bias_samples_count++;
            if (ns_to_sec(stamp_ns(msg->header.stamp) - gyro_calibration_start_ns) < 7) {
                last_imu = *msg;
                return;
            }
            has_gyro = true;
            if (bias_samples_count > 0) {
                gyro_bias /= bias_samples_count;
                if(!skip_accelermoter_calibration) {
                    accel_bias /= bias_samples_count;
                    accel_bias -= normal_gravity_vector;
                }
            } else {
                gyro_bias.setValue(0.0,0.0,0.0);
                if(!skip_accelermoter_calibration) {
                    accel_bias.setValue(0.0,0.0,0.0);
                }
            }
            bias_samples_count = 0;
            RCLCPP_INFO_STREAM(gnode->get_logger(), "[xbot_positioning] Calibrated IMU bias gyro " << gyro_bias.x() << ", " << gyro_bias.y() << ", " << gyro_bias.z() << " accel " << accel_bias.x() << ", " << accel_bias.y() << ", " << accel_bias.z());
        } else {
            RCLCPP_WARN_STREAM(gnode->get_logger(), "[xbot_positioning] Skipped IMU calibration");
            has_gyro = true;
            return;
        }
    }

    //substract bias
    imu_accel -= accel_bias;
    imu_gyro -= gyro_bias;

    //compute pitch and roll (it includes acceleration component unfortunately)
    
    //pitch angle around y axis based on accellerometer
    tf2::Vector3 pitch_vector(imu_accel.x(),0.0,imu_accel.z());
    tf2::Vector3 pitch_cross = pitch_vector.cross(normal_gravity_vector);
    double pitch_angle = pitch_vector.angle(normal_gravity_vector);
    if (pitch_cross.y() < 0) pitch_angle = -pitch_angle;
    
    //roll angle around x axis based on accellerometer
    tf2::Vector3 roll_vector(0.0,imu_accel.y(),imu_accel.z());
    tf2::Vector3 roll_cross = roll_vector.cross(normal_gravity_vector);
    double roll_angle = roll_vector.angle(normal_gravity_vector);
    if (roll_cross.x() < 0) roll_angle = -roll_angle;
    
    //update EKF state
    core.predict(odom_linear_velocity, imu_gyro.x(), imu_gyro.y(), imu_gyro.z(), dt);
    //covariance less than 100 will significantly affect roll/pitch readings on linear horizontal acceleration (x,y)
    core.updateOrientation(roll_angle, pitch_angle, 5000.0);
    xbot::positioning::StateT x = core.updateSpeed(odom_linear_velocity, imu_gyro.z(),0.01);

    //get result quaternions
    tf2::Quaternion q_3d;
    q_3d.setRPY(x.roll(),x.pitch(),x.yaw());//same as setEylerZYZ
    tf2::Quaternion q_2d;
    q_2d.setRPY(0, 0, x.yaw());//same as setEylerZYZ
    tf2::Quaternion q_2d_to_3d;
    q_2d_to_3d.setRPY(x.roll(), x.pitch(),0);//same as setEylerZYZ

    // This represents an estimate of a position and velocity in free space.  
    // The pose in this message should be specified in the coordinate frame given by header.frame_id.
    // The twist in this message should be specified in the coordinate frame given by the child_frame_id
    nav_msgs::msg::Odometry odometry_2d;
    odometry_2d.header.stamp = gnode->get_clock()->now();
    // `odometry_2d.header.seq++` removed, not replaced. std_msgs/Header has no seq in ROS 2.
    // No replacement counter is invented: nothing in this tree reads it, and a counter of our
    // own would be a new field on the wire under an old name.
    odometry_2d.header.frame_id = "map";
    odometry_2d.child_frame_id = "base_footprint";
    odometry_2d.pose.pose.position.x = x.x_pos();
    odometry_2d.pose.pose.position.y = x.y_pos();
    odometry_2d.pose.pose.position.z = 0;
    odometry_2d.pose.pose.orientation = tf2::toMsg(q_2d);
    odometry_2d.twist.twist.linear.x = odom_linear_velocity * cos(x.pitch());//projected to 2d linearVelocityWheels
    odometry_2d.twist.twist.angular.z = odom_angular_velocity;//correct. angularVelocityWheels 3d = 2d
    //build messages

    // This expresses a transform from coordinate frame header.frame_id
    // to the coordinate frame child_frame_id
    geometry_msgs::msg::TransformStamped base_footprint_transform_2d;
    base_footprint_transform_2d.header = odometry_2d.header;
    base_footprint_transform_2d.child_frame_id = odometry_2d.child_frame_id;
    base_footprint_transform_2d.transform.translation.x = odometry_2d.pose.pose.position.x;
    base_footprint_transform_2d.transform.translation.y = odometry_2d.pose.pose.position.y;
    base_footprint_transform_2d.transform.translation.z = 0;
    base_footprint_transform_2d.transform.rotation = tf2::toMsg(q_2d);//odometry.pose.pose.orientation;

    // This represents an estimate of a position and velocity in free space.  
    // The pose in this message should be specified in the coordinate frame given by header.frame_id.
    // The twist in this message should be specified in the coordinate frame given by the child_frame_id
    nav_msgs::msg::Odometry odometry_3d;
    odometry_3d.header.stamp = odometry_2d.header.stamp;
    // `odometry_3d.header.seq++` removed, not replaced — same reason as above.
    odometry_3d.header.frame_id = "map";
    odometry_3d.child_frame_id = "base_link";
    odometry_3d.pose.pose.position.x = x.x_pos();
    odometry_3d.pose.pose.position.y = x.y_pos();
    odometry_3d.pose.pose.position.z = x.z_pos();
    odometry_3d.pose.pose.orientation = tf2::toMsg(q_3d);
    odometry_3d.twist.twist.linear.x = odom_linear_velocity;
    odometry_3d.twist.twist.angular.z = odom_angular_velocity;

    // This expresses a transform from coordinate frame header.frame_id
    // to the coordinate frame child_frame_id
    geometry_msgs::msg::TransformStamped base_link_transform_3d;
    base_link_transform_3d.header.stamp = odometry_3d.header.stamp;
    base_link_transform_3d.header.frame_id = "base_footprint";
    base_link_transform_3d.child_frame_id = "base_link";
    base_link_transform_3d.transform.translation.x = 0;
    base_link_transform_3d.transform.translation.y = 0;
    base_link_transform_3d.transform.translation.z = x.z_pos();
    base_link_transform_3d.transform.rotation = tf2::toMsg(q_2d_to_3d);

    transform_broadcaster->sendTransform(base_footprint_transform_2d);//it should be transform from map to base_footprint
    transform_broadcaster->sendTransform(base_link_transform_3d);//it should be transform base_footprint to base_link

    if (publish_debug) {
        auto state = core.getState();
        state_msg.x = state.x();
        state_msg.y = state.y();
        state_msg.z = state.z();
        state_msg.roll = state.roll();
        state_msg.pitch = state.pitch();
        state_msg.yaw = state.yaw();
        state_msg.sl = state.sl();
        state_msg.sa = state.sa();

        kalman_state->publish(state_msg);
    }

    odometry_3d_pub->publish(odometry_3d);
    if(publish_2d_odom) {
        odometry_2d_pub->publish(odometry_2d);
    }

    xbot_msgs::msg::AbsolutePose xb_absolute_pose_msg_2d;
    xb_absolute_pose_msg_2d.header = odometry_2d.header;
    xb_absolute_pose_msg_2d.epoch_ms = 0;
    xb_absolute_pose_msg_2d.received_stamp = 0;
    xb_absolute_pose_msg_2d.source = xbot_msgs::msg::AbsolutePose::SOURCE_SENSOR_FUSION;
    xb_absolute_pose_msg_2d.flags = xbot_msgs::msg::AbsolutePose::FLAG_SENSOR_FUSION_DEAD_RECKONING;

    xb_absolute_pose_msg_2d.orientation_valid = true;
    // TODO: send motion vector
    xb_absolute_pose_msg_2d.motion_vector_valid = false;
    // TODO: set real value from kalman filter, not the one from the GPS.
    if (has_gps) {
        xb_absolute_pose_msg_2d.position_accuracy = last_gps.position_accuracy;
    } else {
        xb_absolute_pose_msg_2d.position_accuracy = 999;
    }
    if (ns_to_sec(now_ns() - last_gps_time_ns) < 10.0) {
        xb_absolute_pose_msg_2d.flags |= xbot_msgs::msg::AbsolutePose::FLAG_SENSOR_FUSION_RECENT_ABSOLUTE_POSE;
    } else {
        // on GPS timeout, we set accuracy to 0.
        xb_absolute_pose_msg_2d.position_accuracy = 999;
    }
    // TODO: set real value
    xb_absolute_pose_msg_2d.orientation_accuracy = 0.01;
    xb_absolute_pose_msg_2d.pose.pose.position.x = odometry_2d.pose.pose.position.x;
    xb_absolute_pose_msg_2d.pose.pose.position.y = odometry_2d.pose.pose.position.y;
    xb_absolute_pose_msg_2d.pose.pose.position.z = 0;
    xb_absolute_pose_msg_2d.pose.pose.orientation = tf2::toMsg(q_2d);
    xb_absolute_pose_msg_2d.vehicle_heading = x.yaw();
    xb_absolute_pose_msg_2d.motion_heading = x.yaw();

    xbot_absolute_pose_pub->publish(xb_absolute_pose_msg_2d);

    last_imu = *msg;
}

void onTwistIn(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
    odom_linear_velocity = msg->twist.linear.x;
    odom_angular_velocity = msg->twist.angular.z;
}

void setGpsState(const std::shared_ptr<xbot_positioning::srv::GPSControlSrv::Request> req,
                 std::shared_ptr<xbot_positioning::srv::GPSControlSrv::Response>) {
    RCLCPP_INFO_STREAM(gnode->get_logger(), "[xbot_positioning] set gps_enabled = " << (int)req->gps_enabled << " with reason [" << req->reason <<"]");
    gps_enabled = req->gps_enabled;
    // The response is empty in the message definition. In ROS 1 the handler returned true;
    // here, sending the response is the success signal.
}

bool setPose(const geometry_msgs::msg::Pose &pose) {
    tf2::Quaternion q;
    tf2::fromMsg(pose.orientation, q);

    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    core.setState(pose.position.x, pose.position.y, pose.position.z, 0, 0, yaw, 0, 0);
    return true;
}

void setPoseSrv(const std::shared_ptr<xbot_positioning::srv::SetPoseSrv::Request> req,
                std::shared_ptr<xbot_positioning::srv::SetPoseSrv::Response>) {
    RCLCPP_INFO_STREAM(gnode->get_logger(), "[xbot_positioning] set pose with reason [" << req->reason << "]");
    setPose(req->robot_pose);
}

void onInitialPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    RCLCPP_INFO_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 1000,
                                "[xbot_positioning] set initial pose from topic");
    setPose(msg->pose);
}

void onGpsPose(const xbot_msgs::msg::AbsolutePose::SharedPtr msg) {
    if (!gps_enabled) {
        RCLCPP_INFO_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 1000,
                                    "[xbot_positioning] dropping GPS update, since gps_enabled = false.");
        return;
    }
    // TODO fuse with high covariance?

    if ((msg->flags & xbot_msgs::msg::AbsolutePose::FLAG_GPS_RTK_FIXED) == 0 && 
	(msg->flags & xbot_msgs::msg::AbsolutePose::FLAG_GPS_RTK_FLOAT) == 0 ) {
        RCLCPP_INFO_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 1000,
                                    "[xbot_positioning] Dropped GPS update, since it's not RTK Fixed nor Float");
        return;
    }

    if (msg->position_accuracy > max_gps_accuracy) {
        RCLCPP_INFO_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 1000,
                                    "[xbot_positioning] Dropped GPS update, since it's not accurate enough. Accuracy was: " << msg->position_accuracy << ", limit is:" << max_gps_accuracy);
        return;
    }

    if (msg->pose_valid || msg->motion_vector_valid || msg->position_accuracy_valid) {
        // accepted
    } else {
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[xbot_positioning] Dropped GPS update without valid data : " << msg->epoch_ms);
        return;
    }

    double time_since_last_gps = ns_to_sec(now_ns() - last_gps_time_ns);
    if (time_since_last_gps > 5.0) {
        RCLCPP_WARN_STREAM(gnode->get_logger(), "[xbot_positioning] Last GPS was " << time_since_last_gps << " seconds ago.");
        has_gps = false;
        valid_gps_samples = 0;
        gps_outlier_count = 0;
        last_gps = *msg;
        // we have GPS for next time
        last_gps_time_ns = now_ns();
        return;
    }

    tf2::Vector3 gps_pos(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    tf2::Vector3 last_gps_pos(last_gps.pose.pose.position.x, last_gps.pose.pose.position.y, last_gps.pose.pose.position.z);

    double distance_to_last_gps = (last_gps_pos - gps_pos).length();

    if (distance_to_last_gps < 2.0) {
        // inlier, we treat it normally
        // store the gps as last
        last_gps = *msg;
        last_gps_time_ns = now_ns();

        gps_outlier_count = 0;
        valid_gps_samples++;

        if (!has_gps && valid_gps_samples > 10) {
            RCLCPP_INFO_STREAM(gnode->get_logger(), "[xbot_positioning] First GPS data, moving kalman filter to " << msg->pose.pose.position.x << ", " << msg->pose.pose.position.y);
            // we don't even have gps yet, set odometry to first estimate
            if(msg->pose_valid && msg->epoch_ms != last_pose_update_epoch) {
                core.updatePosition(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z, 0.001);
                last_pose_update_epoch = msg->epoch_ms;
            } 
            has_gps = true;
        } else if (has_gps) {
            // gps was valid before, we apply the filter
            if(msg->pose_valid && msg->epoch_ms != last_pose_update_epoch) {
                auto &x = core.updatePosition(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z, 500.0);
                last_pose_update_epoch = msg->epoch_ms;
                if (publish_debug) {
                    tf2::Quaternion q;
                    q.setRPY(x.roll(),x.pitch(),x.yaw());
                    tf2::Vector3 antennaRotated = tf2::quatRotate(q, antenna_offset);
                    geometry_msgs::msg::Vector3Stamped gps_baselink;
                    gps_baselink.header.stamp = msg->header.stamp;
                    gps_baselink.header.frame_id = msg->header.frame_id;
                    gps_baselink.vector.x = msg->pose.pose.position.x - antennaRotated.x();
                    gps_baselink.vector.y = msg->pose.pose.position.y - antennaRotated.y();
                    gps_baselink.vector.z = msg->pose.pose.position.y - antennaRotated.z();
                    gps_baselink_pub->publish(gps_baselink);
                }
            } 

            if(msg->motion_vector_valid && msg->epoch_ms != last_orientation_update_epoch){
                double gps_3d_linear_velocity = std::sqrt(msg->motion_vector.x * msg->motion_vector.x +
                                                    msg->motion_vector.y * msg->motion_vector.y +
                                                    msg->motion_vector.z * msg->motion_vector.z);

                if (gps_3d_linear_velocity >= min_speed) {
                    core.updateOrientation2(msg->motion_vector.x, msg->motion_vector.y, 5000.0);
                    last_orientation_update_epoch = msg->epoch_ms;
                }
                if (publish_debug) {
                    geometry_msgs::msg::TwistStamped gps_vel;
                    gps_vel.header.stamp = msg->header.stamp;
                    gps_vel.header.frame_id = msg->header.frame_id;
                    gps_vel.twist.linear.x = gps_3d_linear_velocity;
                    gps_velocity_pub->publish(gps_vel);

                    auto m = core.o2_model.h(core.kf.getState());
                    geometry_msgs::msg::Vector3Stamped dbg;
                    dbg.header.stamp = msg->header.stamp;
                    dbg.header.frame_id = msg->header.frame_id;
                    dbg.vector.x = m.gps_vx();
                    dbg.vector.y = m.gps_vy();
                    dbg.vector.z = 0;
                    dbg_expected_motion_vector->publish(dbg);
                }
            } 
        }
    } else {
        RCLCPP_WARN_STREAM(gnode->get_logger(), "[xbot_positioning] GPS outlier found. Distance was: " << distance_to_last_gps);
        gps_outlier_count++;
        // ~5 sec
        if (gps_outlier_count > 25) {
            RCLCPP_ERROR_STREAM(gnode->get_logger(), "[xbot_positioning] too many outliers, assuming that the current gps value is valid.");
            // store the gps as last
            last_gps = *msg;
            last_gps_time_ns = now_ns();
            has_gps = false;

            valid_gps_samples = 0;
            gps_outlier_count = 0;
        }
    }
}

bool findStaticTransform(const std::string& targetFrame, const std::string& sourceFrame, tf2::Vector3 &vec) {
    tf2_ros::Buffer tfBuffer(gnode->get_clock());
    tf2_ros::TransformListener tfListener(tfBuffer, gnode, true);
    try{
        geometry_msgs::msg::TransformStamped transform = tfBuffer.lookupTransform(targetFrame, sourceFrame, gnode->get_clock()->now(), tf2::durationFromSec(20.0));
        tf2::fromMsg(transform.transform.translation,vec);
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[xbot_positioning] Found transform from "<<sourceFrame<<" to "<<targetFrame);
        return true;
    } catch (tf2::TransformException &ex) {
        RCLCPP_ERROR_STREAM(gnode->get_logger(), "[xbot_positioning] Unable to get transfrom from "<<sourceFrame<<" to "<<targetFrame<<": "<<ex.what());
        return false;
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    gnode = std::make_shared<rclcpp::Node>("xbot_positioning");

    has_gps = false;
    gps_enabled = true;
    odom_linear_velocity = 0.0;
    odom_angular_velocity = 0.0;
    has_gyro = false;
    gyro_bias.setValue(0.0,0.0,0.0);
    accel_bias.setValue(0.0,0.0,0.0);

    bias_samples_count = 0;

    valid_gps_samples = 0;
    gps_outlier_count = 0;

    // Declared, then read. The names, defaults and types are the ROS 1 ones: `paramNh.param`
    // inferred a type from the default, so each default here also fixes the accepted type —
    // an integer arriving for a double is refused at startup rather than coerced.
    skip_gyro_calibration = gnode->declare_parameter("skip_gyro_calibration", false);
    double gyro_bias_z = gnode->declare_parameter("gyro_offset", 0.0);
    min_speed = gnode->declare_parameter("min_speed", 0.1);//10cm/sec
    max_gps_accuracy = gnode->declare_parameter("max_gps_accuracy", 0.1);
    publish_debug = gnode->declare_parameter("debug", false);
    publish_2d_odom = gnode->declare_parameter("publish_2d_odom", false);

    double accel_bias_x = gnode->declare_parameter("accel_bias_x", 0.0);
    double accel_bias_y = gnode->declare_parameter("accel_bias_y", 0.0);
    double accel_bias_z = gnode->declare_parameter("accel_bias_z", 0.0);
    if(accel_bias_x!=0.0 || accel_bias_y!=0.0 || accel_bias_z!=0.0){
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[xbot_positioning] Will use configured accelerometer bias: " << accel_bias_x << ", " << accel_bias_y << ", " << accel_bias_z);
        accel_bias.setValue(accel_bias_x,accel_bias_y,accel_bias_z);
        skip_accelermoter_calibration = true;
    }
    if(!findStaticTransform("base_link", "gps", antenna_offset)){
        // Same behaviour as ROS 1: no antenna offset, no node. A positioning node that
        // guesses its antenna offset is worse than one that refuses to start.
        rclcpp::shutdown();
        return 1;
    }
    
    core.setAntennaOffset(antenna_offset);

    RCLCPP_INFO_STREAM(gnode->get_logger(), "[xbot_positioning] Antenna offset: " << antenna_offset.x() << ", " << antenna_offset.y() << ", " << antenna_offset.z());

    if (gyro_bias_z != 0.0 && skip_gyro_calibration) {
        gyro_bias.setZ(gyro_bias_z);
        RCLCPP_WARN_STREAM(gnode->get_logger(), "[xbot_positioning] Using gyro z offset of: " << gyro_bias.z());
    }

    odometry_3d_pub = gnode->create_publisher<nav_msgs::msg::Odometry>("odom_3d_out", 50);

    if(publish_2d_odom) {
        odometry_2d_pub = gnode->create_publisher<nav_msgs::msg::Odometry>("odom_2d_out", 50);
    }

    xbot_absolute_pose_pub = gnode->create_publisher<xbot_msgs::msg::AbsolutePose>("xb_pose_out", 50);

    if (publish_debug) {
        dbg_expected_motion_vector = gnode->create_publisher<geometry_msgs::msg::Vector3Stamped>("debug_expected_motion_vector", 50);
        kalman_state = gnode->create_publisher<xbot_positioning::msg::KalmanState>("kalman_state", 50);
        gps_velocity_pub = gnode->create_publisher<geometry_msgs::msg::TwistStamped>("gps_vel", 50);
        gps_baselink_pub = gnode->create_publisher<geometry_msgs::msg::Vector3Stamped>("gps_baselink", 50);
    }

    transform_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(gnode);

    auto gps_service = gnode->create_service<xbot_positioning::srv::GPSControlSrv>(
        "xbot_positioning/set_gps_state", &setGpsState);
    auto pose_service = gnode->create_service<xbot_positioning::srv::SetPoseSrv>(
        "xbot_positioning/set_robot_pose", &setPoseSrv);

    auto imu_sub = gnode->create_subscription<sensor_msgs::msg::Imu>("imu_in", 10, onImu);
    auto twist_sub = gnode->create_subscription<geometry_msgs::msg::TwistStamped>("twist_in", 10, onTwistIn);
    auto gps_pose_sub = gnode->create_subscription<xbot_msgs::msg::AbsolutePose>("xb_pose_in", 10, onGpsPose);
    auto initial_pose_sub = gnode->create_subscription<geometry_msgs::msg::PoseStamped>("/initialpose", 10, onInitialPose);
    //gps_enabled = false;

    rclcpp::spin(gnode);
    rclcpp::shutdown();
    return 0;
}
