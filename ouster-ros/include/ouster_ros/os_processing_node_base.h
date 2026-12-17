/**
 * Copyright (c) 2018-2023, Ouster, Inc.
 * All rights reserved.
 *
 * @file os_processing_node_base.h
 * @brief Base class for ouster_ros os_cloud and os_image nodes
 *
 */

#include <ouster/types.h>

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "ouster_sensor_msgs/msg/packet_msg.hpp"

namespace ouster_ros {

class OusterProcessingNodeBase : public rclcpp::Node {
   protected:
    OusterProcessingNodeBase(const std::string& name,
                             const rclcpp::NodeOptions& options)
        : rclcpp::Node(name, options) {}

    void create_metadata_subscriber(
        std::function<void(const std_msgs::msg::String::ConstSharedPtr&)>
            on_sensor_metadata);

    /**
     * Time of reception of a packet by the host, used for TIME_FROM_ROS_TIME
     * @param[in] packet_msg the received packet message
     * @return rcv_stamp of the packet in nanoseconds or the current time if
     * the publisher did not fill it in
     */
    uint64_t packet_receive_time(
        const ouster_sensor_msgs::msg::PacketMsg& packet_msg) const;

    /**
     * The timestamp_mode parameter, falling back to TIME_FROM_ROS_TIME if PTP
     * time sync is not used
     * @return TIME_FROM_PTP_1588 or TIME_FROM_ROS_TIME
     */
    std::string get_timestamp_mode() const;

   protected:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr metadata_sub;
    ouster::sensor::sensor_info info;
};

}  // namespace ouster_ros