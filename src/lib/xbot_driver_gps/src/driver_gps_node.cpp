//
// Created by Clemens Elflein on 14.10.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//
// ROS 2 (rclcpp) port — hardware-ladder step H4, h4-brief §3.
//
// Wire names (AGENTS.md "the private-handle case"): the ROS 1 pubs/subs/service on the
// `~` handle carried the prefix `/xbot_driver_gps/` as a PROPERTY OF THE NODE NAME — it
// was never written into a literal. Re-created in ROS 2 by DECISION, one visible way:
// the literals stay relative, and `_gps.launch.py` carries the per-node remaps onto the
// pinned wire names (EXPECTED_NODES.hardware.txt:20 `/xbot_driver_gps/xb_pose`; the
// already-ported consumer in xbot_positioning subscribes through the relative remap
// `xbot_driver_gps/xb_pose` in `_localization.launch.py:35`). The service gets the same
// treatment so the frozen mower_map client literal joins without touching mower_map
// (brief §3.3: "a launch remap on the server side is the lever"). `/nmea` stays an
// absolute literal — it was one on the global handle in ROS 1 (first row of the
// AGENTS.md table): literal unchanged, wire name unchanged.
//

#include "rclcpp/rclcpp.hpp"
#include "devices/serial_gps_device.h"
#include "devices/tcp_gps_device.h"
#include "interfaces/ublox_gps_interface.h"
#include "interfaces/nmea_gps_interface.h"
#include "xbot_driver_gps/srv/set_datum_srv.hpp"
#include "geometry_msgs/msg/pose_with_covariance.hpp"
#include "xbot_msgs/msg/absolute_pose.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "std_msgs/msg/u_int32.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rtcm_msgs/msg/message.hpp"
#include "xbot_msgs/msg/gnss_info.hpp"
#include <chrono>
#include <nmeaparse/nmea.h>
#include "GeographicLib/DMS.hpp"
#include "GeographicLib/Geocentric.hpp"
#include "GeographicLib/Constants.hpp"
#include <boost/algorithm/string.hpp>
#include "nmea_msgs/msg/sentence.hpp"
#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/date_time/posix_time/posix_time_io.hpp>

// FEATURE REMOVAL (lead ruling 2026-12-08, recorded as removal-not-fix): the pre-port
// code subscribed to `rosgraph_msgs::Log` on /rosout_agg (`radio_log_in`) to relay
// radio-node log lines over the UBX link. Jazzy REMOVED rosout: the pinned dev image's
// ros-jazzy-rosgraph-msgs 2.0.4 deb contains NO Log message (measured: share/msg holds
// Clock/Graph/Node/QoSProfile/Service/Topic/Action/InterfaceType/TypeHash only), so
// neither the type nor a /rosout_agg publisher exists on this line — the subscription
// cannot compile, and re-implementing the relay is a new mechanism (named, NOT
// authorized: rcl_interfaces::msg::Log as a possible Jazzy-native relay, owner Ⓥ item).
// acceptance/H4/run.md owns the full removal record; the package README says it too.

#include <hwcomm_proxy/proxy_serial.h>

using namespace xbot::driver::gps;
using namespace nmea;

rclcpp::Publisher<geometry_msgs::msg::PoseWithCovariance>::SharedPtr pose_pub;
rclcpp::Publisher<xbot_msgs::msg::AbsolutePose>::SharedPtr xbot_pose_pub;
rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr latency_pub1;
rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr latency_pub2;
rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr latency_pub3;
rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
rclcpp::Publisher<nmea_msgs::msg::Sentence>::SharedPtr vrs_nmea_pub;
rclcpp::Publisher<xbot_msgs::msg::GNSSInfo>::SharedPtr gnss_info_pub;

rclcpp::Node::SharedPtr gnode;

namespace {
// Release the rclcpp objects the context owns before the context goes away.
//
// The node lives in a file-scope shared_ptr — the shape this file came with, and the reason a
// refusal used to reach the supervisor as a signal rather than a code: if the node is still
// alive when the context is finalized, its destructor runs during static destruction, AFTER
// rclcpp::shutdown(), and throws std::system_error("Invalid argument"). A throw escaping a
// destructor is std::terminate, so `return 2` from the named refusal below arrived as SIGABRT
// (rc 134). Measured in both directions at this tip: acceptance/H4/raw/08 — probe E (the
// file-scope node, shutdown, return 2) rc 134 with exactly that throw; probe F, identical plus
// the reset, rc 2. C11 preserves the refusal's code, so the release happens here rather than
// the contract being weakened.
void releaseNodeAndEndpoints() {
    vrs_nmea_pub.reset();
    pose_pub.reset();
    xbot_pose_pub.reset();
    imu_pub.reset();
    gnss_info_pub.reset();
    latency_pub1.reset();
    latency_pub2.reset();
    latency_pub3.reset();
    gnode.reset();
}
}  // namespace

bool isUbxInterface = false;
GpsInterface *gpsInterface;

bool allow_verbose_logging = false;
xbot_msgs::msg::AbsolutePose pose_result;

std_msgs::msg::UInt32 latency_msg1, latency_msg2, latency_msg3;
sensor_msgs::msg::Imu imu_msg;

double datum_lat, datum_long, datum_height;
bool has_datum;

rclcpp::Time last_vrs_feedback (0LL, RCL_ROS_TIME);
nmea_msgs::msg::Sentence vrs_msg;

static std::map<std::string, rclcpp::Time> g_rtcm_last_stamp;
rclcpp::Time g_last_rtcm (0LL, RCL_ROS_TIME);

struct RtcM1005State {
    uint32_t  station_id  = 0;
    double    base_lat    = 0.0;
    double    base_lon    = 0.0;
    double    base_height = 0.0;
    rclcpp::Time received_at = rclcpp::Time(0LL, RCL_ROS_TIME);
} g_rtcm1005;

// ── RTCM 1005 parser (RTCM 3.2/3.3 Stationary ARP) ─────────────────────────
// Payload layout (bits, after 12-bit message type):
//   12 bits  Station ID
//   6  bits  ITRF realisation year
//   4  bits  (reserved)
//   38 bits  Antenna Ref X  (ECEF, signed, 0.0001 m)
//   2  bits  (reserved)
//   38 bits  Antenna Ref Y  (ECEF, signed, 0.0001 m)
//   2  bits  (reserved)
//   38 bits  Antenna Ref Z  (ECEF, signed, 0.0001 m)
// Total: 12 + 152 = 164 bits = 20.5 bytes (frame payload = 23 bytes with crc)
static void parse_rtcm1005(const rtcm_msgs::msg::Message& rtcm) {
    const std::vector<uint8_t>& data = rtcm.message;
    if (data.size() < 6)
        return;

    const uint8_t* p = data.data() + 3;  // skip preamble + length bytes

    // Message type: first 12 bits of payload
    uint16_t msg_type = (static_cast<uint16_t>(p[0]) << 4) | ((p[1] >> 4) & 0x0Fu);
    if (msg_type != 1005)
        return;

    // Bit reader over payload bytes, starting at bit 12.
    size_t payload_sz = data.size() - 3;
    int bit_pos = 12;
    auto read_bits = [&](int nbits) -> uint64_t {
        uint64_t val = 0;
        for (int i = 0; i < nbits; i++) {
            int byte_idx = bit_pos / 8;
            int bit_idx  = 7 - (bit_pos % 8);
            if (byte_idx < static_cast<int>(payload_sz))
                val = (val << 1) | ((p[byte_idx] >> bit_idx) & 1u);
            bit_pos++;
        }
        return val;
    };

    // Station ID (12 bits)
    uint32_t station_id = static_cast<uint32_t>(read_bits(12));

    // ITRF realisation year (6 bits) – skip
    read_bits(6);

    // Reserved (4 bits) – skip
    read_bits(4);

    // Antenna Ref X/Y/Z (38-bit signed, 0.0001 m resolution)
    int64_t arp_x = static_cast<int64_t>(read_bits(38));
    read_bits(2);  // reserved
    int64_t arp_y = static_cast<int64_t>(read_bits(38));
    read_bits(2);  // reserved
    int64_t arp_z = static_cast<int64_t>(read_bits(38));

    // 38-bit sign extend: if bit 37 is set, sign-extend to int64
    uint64_t sign_bit = 1ULL << 37;
    if (arp_x & sign_bit) arp_x |= ~0ULL << 38;
    if (arp_y & sign_bit) arp_y |= ~0ULL << 38;
    if (arp_z & sign_bit) arp_z |= ~0ULL << 38;

    double xp = arp_x * 0.0001;  // → metres
    double yp = arp_y * 0.0001;
    double zp = arp_z * 0.0001;

    // ECEF → WGS84 lat/lon/height
    const GeographicLib::Geocentric& earth = GeographicLib::Geocentric::WGS84();
    double lat = 0, lon = 0, height = 0;
    earth.Reverse(xp, yp, zp, lat, lon, height);

    RCLCPP_INFO_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 30000,
                         "[driver_gps] RTCM 1005 ECEF X=%.1f Y=%.1f Z=%.1f m, station=%u -> lat=%.6f lon=%.6f h=%.1f",
                         xp, yp, zp, station_id, lat, lon, height);

    g_rtcm1005.received_at = gnode->get_clock()->now();
    g_rtcm1005.station_id  = station_id;
    g_rtcm1005.base_lat    = lat;
    g_rtcm1005.base_lon    = lon;
    g_rtcm1005.base_height = height;
}

void generate_nmea(double lat_in, double lon_in) {
    // only send every 10 seconds, this will be more than needed
    auto now = gnode->get_clock()->now();
    if (last_vrs_feedback.nanoseconds() != 0 &&
        (now - last_vrs_feedback).nanoseconds() / 1e9 < 10.0) {
        return;
    }
    last_vrs_feedback = now;
    NMEACommand cmd1;

    auto lat = GeographicLib::DMS::Encode(lat_in, GeographicLib::DMS::component::MINUTE, 4,
                                          GeographicLib::DMS::flag::LATITUDE, ';');
    auto lon = GeographicLib::DMS::Encode(lon_in, GeographicLib::DMS::component::MINUTE, 4,
                                          GeographicLib::DMS::flag::LONGITUDE, ';');

    // remove separator char
    boost::erase_all(lat, ";");
    boost::erase_all(lon, ";");

    auto lat_hemisphere = lat.substr(lat.length() - 1, 1);
    auto lon_hemisphere = lon.substr(lon.length() - 1, 1);


    std::stringstream message_ss;
    auto time_facet = new boost::posix_time::time_facet("%H%M%s");

    message_ss.imbue(std::locale(message_ss.getloc(), time_facet));
    // ROS 1 `ros::Time::now().toBoost()` → same wall-clock ptime from the node clock.
    message_ss << boost::posix_time::from_time_t(now.seconds())
               + boost::posix_time::microseconds(now.nanoseconds() / 1000LL) << "," <<
               lat.substr(0, lat.length() - 1) << "," <<
               lat_hemisphere << "," <<
               lon.substr(0, lon.length() - 1) << "," <<
               lon_hemisphere << ",1,0,0,0,M,0,M,0000,";

    //build message
    cmd1.name = "GPGGA";
    cmd1.message = message_ss.str();

    vrs_msg.header.frame_id = "gps";
    // `header.seq` is gone in ROS 2 (std_msgs/Header has no seq) — dropped, everything
    // else about the sentence (name, fields, CRLF trim) is byte-identical to ROS 1.
    vrs_msg.header.stamp = now;
    vrs_msg.sentence = cmd1.toString();
    boost::erase_all(vrs_msg.sentence, "\r\n");
    vrs_nmea_pub->publish(vrs_msg);
}

void gps_log(std::string text, LogLevel level) {
    switch (level) {
        case VERBOSE:
            if (!allow_verbose_logging) {
                return;
            }
            RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] " << text);
            break;
        case INFO:
            RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] " << text);
            break;
        case INFO_THROTTLE:
            RCLCPP_INFO_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 5000, "[driver_gps] " << text);
            break;
        case WARN:
            RCLCPP_WARN_STREAM(gnode->get_logger(), "[driver_gps] " << text);
            break;
        case WARN_THROTTLE:
            RCLCPP_WARN_STREAM_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 5000, "[driver_gps] " << text);
            break;
        default:
            RCLCPP_ERROR_STREAM(gnode->get_logger(), "[driver_gps] " << text);
            break;
    }
}

void rtcm_received(const rtcm_msgs::msg::Message::SharedPtr rtcm) {
    g_last_rtcm = rtcm->header.stamp;
    g_rtcm_last_stamp[rtcm->header.frame_id] = rtcm->header.stamp;
    parse_rtcm1005(*rtcm);
    gpsInterface->send_rtcm(rtcm->message.data(), rtcm->message.size());
}

void convert_gps_result(const GpsInterface::GpsState &state, xbot_msgs::msg::AbsolutePose &result) {
    // header.seq dropped with the ROS 1 message definition (no seq in ROS 2 Header).
    result.header.frame_id = "gps";
    result.header.stamp = gnode->get_clock()->now();

    result.source = xbot_msgs::msg::AbsolutePose::SOURCE_GPS;
    result.flags = 0;
    result.epoch_ms  = state.epoch_ms;
    result.received_stamp = state.received_time;

    switch (state.rtk_type) {
        case GpsInterface::GpsState::RTK_FLOAT:
            result.flags = xbot_msgs::msg::AbsolutePose::FLAG_GPS_RTK | xbot_msgs::msg::AbsolutePose::FLAG_GPS_RTK_FLOAT;
            break;
        case GpsInterface::GpsState::RTK_FIX:
            result.flags = xbot_msgs::msg::AbsolutePose::FLAG_GPS_RTK | xbot_msgs::msg::AbsolutePose::FLAG_GPS_RTK_FIXED;
            break;
        default:
            result.flags = 0;
    }

    if (state.fix_type == GpsInterface::GpsState::FixType::DR_ONLY ||
        state.fix_type == GpsInterface::GpsState::FixType::GNSS_DR_COMBINED) {
        result.flags |= xbot_msgs::msg::AbsolutePose::FLAG_GPS_DEAD_RECKONING;
    }

    //orientation
    result.orientation_valid = state.vehicle_heading_valid;
    result.orientation_accuracy = state.vehicle_heading_accuracy;

    //position accuracy
    result.position_accuracy = state.position_accuracy;
    result.position_accuracy_valid = state.position_accuracy_valid;

    //pose and heading
    result.pose_valid = state.position_valid;
    result.pose.pose.position.x = state.pos_e;
    result.pose.pose.position.y = state.pos_n;
    result.pose.pose.position.z = state.pos_u;

    double heading = state.vehicle_heading_valid ? state.vehicle_heading : state.motion_heading;
    double headingAcc = state.vehicle_heading_valid ? state.vehicle_heading_accuracy : state.motion_heading_accuracy;

    tf2::Quaternion q_mag;
    q_mag.setRPY(0.0, 0.0, heading);
    result.pose.pose.orientation = tf2::toMsg(q_mag);

    result.pose.covariance = {
            pow(state.position_accuracy, 2), 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, pow(state.position_accuracy, 2), 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, pow(state.position_accuracy, 2), 0.0, 0.0,
            0.0, 0.0, 0.0, 10000.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 10000.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, pow(headingAcc, 2)
    };

    //motion vector
    result.motion_vector_valid = state.motion_heading_valid;
    result.motion_vector.x = state.vel_e;
    result.motion_vector.y = state.vel_n;
    result.motion_vector.z = state.vel_u;

    result.vehicle_heading = state.vehicle_heading;
    result.motion_heading = state.motion_heading;

}

void gps_state_received(const GpsInterface::GpsState &state) {
    // new state received, publish
    convert_gps_result(state, pose_result);
    xbot_pose_pub->publish(pose_result);
    pose_pub->publish(pose_result.pose);
    auto now = gnode->get_clock()->now();
    double rtcm_age = (now - g_last_rtcm).nanoseconds() / 1e9;
    RCLCPP_INFO_THROTTLE(gnode->get_logger(), *gnode->get_clock(), 10000,
        "[driver_gps] GNSS: fix %d, rtk %d, (GSV %d/%d, avgSNR %f) (PUBX %d/%d, avgSNR %f/%f), RTCM received age %fs, DGNSS age %fs",
        state.fix_type,state.rtk_type,
        state.tracking_satelites, state.visible_satelites, state.average_snr,
        state.pubx_used_satelites, state.pubx_tracking_satelites, state.pubx_average_used_snr,state.pubx_average_tracking_snr,
        rtcm_age,state.diff_age);
    // send feedback to VRS
    generate_nmea(state.pos_lat, state.pos_lon);

    // --- Publish GNSSInfo ---
    static xbot_msgs::msg::GNSSInfo gnss_info;
    gnss_info.header.frame_id = "gps";
    gnss_info.header.stamp = now;

    gnss_info.rtcm1005_age_sec = g_rtcm1005.received_at.nanoseconds() != 0
        ? (now - g_rtcm1005.received_at).nanoseconds() / 1e9
        : 0.0;
    gnss_info.base_station_id = g_rtcm1005.station_id;
    gnss_info.base_lat_deg  = g_rtcm1005.base_lat;
    gnss_info.base_lon_deg  = g_rtcm1005.base_lon;
    gnss_info.base_height_m = g_rtcm1005.base_height;

    gnss_info.used_satellites     = state.pubx_used_satelites;
    gnss_info.tracking_satellites = state.pubx_tracking_satelites;
    gnss_info.avg_used_snr        = state.pubx_average_used_snr;
    gnss_info.avg_tracking_snr    = state.pubx_average_tracking_snr;

    gnss_info.rtcm_age_sec  = (now - g_last_rtcm).nanoseconds() / 1e9;
    gnss_info.dgnss_age_sec = state.diff_age;

    gnss_info_pub->publish(gnss_info);
}

void wheel_latency_received(uint32_t wheel_tick_stamp, uint32_t wheel_tick_stamp_ublox,
                       uint32_t wheel_tick_round_trip_stamp) {
    latency_msg1.data = wheel_tick_stamp;
    latency_msg2.data = wheel_tick_stamp_ublox;
    latency_msg3.data = wheel_tick_round_trip_stamp;
    latency_pub1->publish(latency_msg1);
    latency_pub2->publish(latency_msg2);
    latency_pub3->publish(latency_msg3);
}

void imu_received(const GpsInterface::ImuState &state) {
    imu_msg.header.stamp = gnode->get_clock()->now();
    imu_msg.header.frame_id = "gps";
    imu_msg.angular_velocity.x = state.gx;
    imu_msg.angular_velocity.y = state.gy;
    imu_msg.angular_velocity.z = state.gz;
    imu_msg.linear_acceleration.x = state.ax;
    imu_msg.linear_acceleration.y = state.ay;
    imu_msg.linear_acceleration.z = state.az;
    imu_pub->publish(imu_msg);
}

namespace {
    // Typed declaration without a value — the H2 precedent (vesc_driver.cpp:55-61, measured
    // on Jazzy there): `ParameterValue()` and PARAMETER_NOT_SET both throw at declare time,
    // and declaring BY TYPE advertises the name while "unset" stays readable as "nobody
    // chose it". The datum trio needs exactly that: their ABSENCE is the refusal the C11
    // rule preserves, so they must not be declared with a default value.
    void declareIfUnset(rclcpp::Node &node, const char *name, rclcpp::ParameterType type) {
        if (!node.has_parameter(name)) {
            node.declare_parameter(name, type);
        }
    }

    bool readIfSet(rclcpp::Node &node, const char *name, double &out) {
        // Old idiom: `paramNh.getParam(name, value)` returned false when the parameter was
        // absent (driver_gps_node.cpp:460-462 at the pre-port tip). Typed declaration above,
        // presence test here — the refusal stays in main, named, with rc 2 (C11: no throw
        // escaping main, no std::terminate).
        //
        // The out-arg form is not a style choice, it is the C11 requirement. Measured at this
        // tip (acceptance/H4/raw/09, one process per candidate): `node.get_parameter(name)`
        // THROWS rclcpp::exceptions::ParameterUninitializedException for a parameter declared
        // BY TYPE and never given a value — the datum trio's exact shape — and
        // `get_parameters({…})` throws the same way, so an absent datum became a throw out of
        // main (SIGABRT, rc 134) and the named refusal never printed. The out-arg overload
        // answers without throwing: false and a PARAMETER_NOT_SET value when unset, true and the
        // value when set (`set_one` 1.5 read back exactly). `get_parameter_or(name, out, dflt)`
        // is equally non-throwing but hides the type test, so the out-arg form is what is used.
        rclcpp::Parameter p;
        if (!node.get_parameter(name, p)) {
            return false;
        }
        if (p.get_type() != rclcpp::PARAMETER_DOUBLE) {
            return false;
        }
        out = p.as_double();
        return true;
    }

    // The record gate for the GPS port (h4-brief §3.1): read ONCE at startup into a plain
    // bool, exactly like the H2 site-1 precedent (`vesc_driver.cpp:65-84`); the factory
    // below is the only caller, and it is called once.
    std::unique_ptr<hwcomm_proxy::ISerialPort> makeDevicePort(rclcpp::Node &node,
                                                              const std::string &port) {
        declareIfUnset(node, "hwcomm_publish", rclcpp::ParameterType::PARAMETER_BOOL);
        declareIfUnset(node, "hwcomm_topic", rclcpp::ParameterType::PARAMETER_STRING);

        bool record = false;
        node.get_parameter("hwcomm_publish", record);  // unset leaves false — OFF unless set

        std::string topic(hwcomm_proxy::kSerialTrafficTopic);
        node.get_parameter("hwcomm_topic", topic);

        return std::make_unique<hwcomm_proxy::ProxySerial>(&node, port, record, topic);
    }
}  // namespace

bool setDatum(
        const std::shared_ptr<rmw_request_id_t> request_header,
        const std::shared_ptr<xbot_driver_gps::srv::SetDatumSrv::Request> req,
        std::shared_ptr<xbot_driver_gps::srv::SetDatumSrv::Response> res) {
    (void)request_header;
    if(req->revert_default) {
        if(has_datum) {
            RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] Revert default datum");
            gpsInterface->set_datum(datum_lat, datum_long, datum_height);
        } else {
            RCLCPP_WARN_STREAM(gnode->get_logger(), "[driver_gps] No default datum to revert. Set to NAN");
            gpsInterface->set_datum(NAN, NAN, NAN);
            return false;
        }
    } else {
        // `longitute` is the srv field name — upstream typo kept verbatim: it is on the
        // wire (CMakeLists header, task-263; srv file NOT touched by H4).
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] Set datum "<<req->longitute<<"E, "<<req->latitude<<"N, "<<req->height);
        gpsInterface->set_datum(req->latitude, req->longitute, req->height);
    }
    return true;
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    gnode = std::make_shared<rclcpp::Node>("xbot_driver_gps");

    // All params the launch tree passes are declared typed here, each with the default the
    // ROS 1 `paramNh.param` call used (brief §2 "params as today's literals … declared
    // typed on the node"). Declaring with a default is what keeps a MISSING param from
    // throwing out of main (C11's failure shape is `std::terminate`, rc 250 — H2 review
    // :371); the only params WITHOUT a default are the datum trio, whose absence is a
    // NAMED refusal below, not a hole.
    gnode->declare_parameter("verbose", false);
    allow_verbose_logging = gnode->get_parameter("verbose").as_bool();
    if (allow_verbose_logging) {
        RCLCPP_WARN(gnode->get_logger(), "[driver_gps] GPS node has verbose logging enabled");
    }

    // Every other name the ROS 1 main read with `paramNh.param(name, default)` is declared
    // here, typed, with the ROS 1 default as the default — measured against the base tree
    // (8f7c1bb41730, driver_gps_node.cpp:425 ubx_mode, :436 device_type, :439 baudrate,
    // :440 serial_port, :444-445 tcp_host/tcp_port, :449 filename, :455 mode, :491
    // publish_latency; the `radio_log_levels` row at :419 went with the radio log relay,
    // 0990f93, and the launch's leftover override of that name is ignored by rclcpp —
    // proven at the bring-up gate, acceptance/H4/run.md).
    //
    // This is not cosmetic and it is the C11 rule doing the work: `get_parameter` on a name
    // that was never declared throws `rclcpp::exceptions::ParameterNotDeclared`, an escape
    // through `main` is `std::terminate` (rc 250 on the supervisor), and the node never
    // reaches its own named refusals. Declaring with a default is what makes a MISSING
    // parameter the ordinary case and a bad value the only exceptional one.
    //
    // Types are what the launch tree hands: `split_gps_params.yaml` / `radio_params.yaml`
    // carry `baudrate: 115200` (INT) and `serial_port: "…"` (STRING); `_gps.launch.py` hands
    // `ubx_mode` as a BOOL and `mode`/`device_type` as STRINGs. A declared type that
    // disagrees with an override is a throw at construction, so the declared types below are
    // the launch's types, not the node's preference.
    gnode->declare_parameter("ubx_mode", true);
    gnode->declare_parameter("device_type", std::string("serial"));
    gnode->declare_parameter("baudrate", 38400);
    gnode->declare_parameter("serial_port", std::string("/dev/ttyACM0"));
    gnode->declare_parameter("tcp_host", std::string(""));
    gnode->declare_parameter("tcp_port", std::string(""));
    gnode->declare_parameter("filename", std::string("/dev/null"));
    gnode->declare_parameter("mode", std::string("absolute"));
    gnode->declare_parameter("publish_latency", true);

    isUbxInterface = gnode->get_parameter("ubx_mode").as_bool();
    if(isUbxInterface) {
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] Using UBX mode for GPS");
        gpsInterface = new UbxGpsInterface();
    } else {
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] Using NMEA mode for GPS");
        gpsInterface = new NmeaGpsInterface(allow_verbose_logging, true);
    }

    gpsInterface->set_log_function(gps_log);

    std::string device_type = gnode->get_parameter("device_type").as_string();
    if (device_type == "serial") {
        std::string serial_port = gnode->get_parameter("serial_port").as_string();
        // The seam is chosen HERE, once — the armed ProxySerial carries the cached
        // record flag (brief §3.1: "main reads hwcomm_publish into a bool and passes it
        // into ProxySerial(node, port, record, topic) exactly like vesc_driver.cpp:84").
        auto seam = makeDevicePort(*gnode, serial_port);
        SerialGpsDevice *device = new SerialGpsDevice(std::move(seam));
        device->set_baudrate(static_cast<uint32_t>(gnode->get_parameter("baudrate").as_int()));
        device->set_serial_port(serial_port);
        gpsInterface->set_device(device);
    } else if (device_type == "tcp") {
        TcpGpsDevice *device = new TcpGpsDevice();
        device->set_host(gnode->get_parameter("tcp_host").as_string());
        device->set_port(gnode->get_parameter("tcp_port").as_string());
        gpsInterface->set_device(device);
    } else if (device_type == "file") {
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] Reading GPS data from file!");
        gpsInterface->set_file_name(gnode->get_parameter("filename").as_string());
    } else {
        // C11 named refusal, code preserved (driver_gps_node.cpp:450-452 at the pre-port
        // tip): log the named line and RETURN 2. Under respawn=True the supervisor will
        // respawn a refusing node — today's behavior for every product node (brief §3.5).
        RCLCPP_ERROR_STREAM(gnode->get_logger(), "[driver_gps] Invalid device type");
        releaseNodeAndEndpoints();
        rclcpp::shutdown();
        return 2;
    }

    std::string mode = gnode->get_parameter("mode").as_string();
    if (mode == "absolute") {
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] Using absolute mode for GPS");
        gpsInterface->set_mode(xbot::driver::gps::GpsInterface::ABSOLUTE);
        declareIfUnset(*gnode, "datum_lat", rclcpp::ParameterType::PARAMETER_DOUBLE);
        declareIfUnset(*gnode, "datum_long", rclcpp::ParameterType::PARAMETER_DOUBLE);
        declareIfUnset(*gnode, "datum_height", rclcpp::ParameterType::PARAMETER_DOUBLE);
        has_datum = true;
        has_datum &= readIfSet(*gnode, "datum_lat", datum_lat);
        has_datum &= readIfSet(*gnode, "datum_long", datum_long);
        has_datum &= readIfSet(*gnode, "datum_height", datum_height);
        if (!has_datum) {
            // C11 named refusal, rc 2 preserved (:463-467 pre-port).
            RCLCPP_ERROR_STREAM(
                    gnode->get_logger(),
                    "[driver_gps] You need to provide datum_lat and datum_long and datum_height in order to use the absolute mode");
            releaseNodeAndEndpoints();
            rclcpp::shutdown();
            return 2;
        }
        gpsInterface->set_datum(datum_lat, datum_long, datum_height);
    } else if (mode == "relative") {
        RCLCPP_INFO_STREAM(gnode->get_logger(), "[driver_gps] Using relative mode for GPS");
        gpsInterface->set_mode(xbot::driver::gps::GpsInterface::RELATIVE);
    }


    // Relative names; the `_gps.launch.py` remaps carry the wire prefixes (file header).
    // The ROS 1 `ros::TransportHints().tcpNoDelay(true)` has no ROS 2 equivalent and no
    // semantic to preserve (transport options are not part of the QoS the seam depends on):
    // dropped, QoS left at the rclcpp default.
    rclcpp::Subscription<rtcm_msgs::msg::Message>::SharedPtr rtcm_sub =
        gnode->create_subscription<rtcm_msgs::msg::Message>("rtcm", rclcpp::SensorDataQoS(), rtcm_received);

    // `/nmea`: global-handle ABSOLUTE literal in ROS 1 — literal unchanged, wire name
    // unchanged (first row of the AGENTS.md wire-name table).
    vrs_nmea_pub = gnode->create_publisher<nmea_msgs::msg::Sentence>("/nmea", 10);
    pose_pub = gnode->create_publisher<geometry_msgs::msg::PoseWithCovariance>("pose", 10);
    xbot_pose_pub = gnode->create_publisher<xbot_msgs::msg::AbsolutePose>("xb_pose", 10);
    imu_pub = gnode->create_publisher<sensor_msgs::msg::Imu>("imu", 10);
    gnss_info_pub = gnode->create_publisher<xbot_msgs::msg::GNSSInfo>("gnss_info", 10);

    rclcpp::Service<xbot_driver_gps::srv::SetDatumSrv>::SharedPtr set_datum_srv =
        gnode->create_service<xbot_driver_gps::srv::SetDatumSrv>("set_datum", setDatum);

    gpsInterface->set_state_callback(gps_state_received);

    if (gnode->get_parameter("publish_latency").as_bool() && isUbxInterface) {
        latency_pub1 = gnode->create_publisher<std_msgs::msg::UInt32>("wheel_tick_stamp_esc", 100);
        latency_pub2 = gnode->create_publisher<std_msgs::msg::UInt32>("wheel_tick_ublox_rx", 100);
        latency_pub3 = gnode->create_publisher<std_msgs::msg::UInt32>("wheel_tick_round_trip_host", 100);
        dynamic_cast<UbxGpsInterface*>(gpsInterface)->set_wheel_latency_callback(wheel_latency_received);
    }
    gpsInterface->set_imu_callback(imu_received);

    if (!gpsInterface->start()) {
        // The interface never started, so nothing is reading the device; the endpoints that do
        // exist are released before the context for the rc-preservation reason above.
        rtcm_sub.reset();
        set_datum_srv.reset();
        releaseNodeAndEndpoints();
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::spin(gnode);

    gpsInterface->stop();
    delete gpsInterface;
    // Same reason as the refusals, and this is the path a `respawn=True` supervisor takes every
    // time it restarts the node: spin() returned, the context is about to be finalized, and the
    // endpoints (two of them main owns by hand) must go first or the exit becomes a signal.
    rtcm_sub.reset();
    set_datum_srv.reset();
    releaseNodeAndEndpoints();
    rclcpp::shutdown();
    return 0;
}
