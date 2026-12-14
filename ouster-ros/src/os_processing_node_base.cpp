/**
 * Copyright (c) 2018-2023, Ouster, Inc.
 * All rights reserved.
 *
 * @file os_processing_node_base.cpp
 * @brief implementation of OusterProcessingNodeBase interface
 */

#include "ouster_ros/os_processing_node_base.h"

namespace ouster_ros {

void OusterProcessingNodeBase::create_metadata_subscriber(
    std::function<void(const std_msgs::msg::String::ConstSharedPtr&)>
        on_sensor_metadata) {
    auto latching_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    latching_qos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    latching_qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
    metadata_sub = create_subscription<std_msgs::msg::String>(
        "metadata", latching_qos, on_sensor_metadata);
}

std::string OusterProcessingNodeBase::get_timestamp_mode() const {
    auto timestamp_mode = get_parameter("timestamp_mode").as_string();
    // fall back to ROS timestamping of messages if PTP time sync is not available
    if (timestamp_mode != "TIME_FROM_PTP_1588" &&
        timestamp_mode != "TIME_FROM_ROS_TIME") {
        RCLCPP_WARN_STREAM(get_logger(),
                           "timestamp_mode '" << timestamp_mode
                           << "' is not TIME_FROM_PTP_1588, using "
                              "TIME_FROM_ROS_TIME");
        timestamp_mode = "TIME_FROM_ROS_TIME";
    }
    return timestamp_mode;
}

uint64_t OusterProcessingNodeBase::packet_receive_time(
    const ouster_sensor_msgs::msg::PacketMsg& packet_msg) const {
    const auto rcv_stamp = rclcpp::Time(packet_msg.rcv_stamp).nanoseconds();
    if (rcv_stamp > 0) return static_cast<uint64_t>(rcv_stamp);
    return static_cast<uint64_t>(now().nanoseconds());
}

}  // namespace ouster_ros
