#!/usr/bin/env python3
"""
Convert a bag with the old ouster_sensor_msgs/msg/PacketMsg (only `uint8[] buf`) to the current
PacketMsg (`builtin_interfaces/Time rcv_stamp` + `uint8[] buf`) so that it can be replayed by this driver.

The record time of each packet is used as its rcv_stamp. All other topics are copied
unchanged (including their QoS profiles, so latched topics such as /tf_static or the sensor
metadata stay latched). Optionally, only a time window of the input bag is converted - messages
of latched topics from before the window are then copied to its start, as they are only published once.

usage: ros2 run ouster_ros convert_packet_bag.py input_bag output_bag [--start S] [--end S]
"""
import argparse
import struct
import sys

import rosbag2_py
from ouster_sensor_msgs.msg import PacketMsg
from rclpy.qos import DurabilityPolicy
from rclpy.serialization import serialize_message
from rclpy.time import Time

PACKET_TYPE = 'ouster_sensor_msgs/msg/PacketMsg'


def old_packet_buf(data):
    """
    deserialize the old PacketMsg by hand (CDR encapsulation header + uint32 length + bytes) - its class no longer
    exists; returns None if the data is not an old PacketMsg
    """
    if len(data) < 8 or data[0] != 0 or data[1] not in (0, 1):
        return None
    endianness = '<' if data[1] == 1 else '>'
    (length,) = struct.unpack_from(endianness + 'I', data, 4)
    # the serialized message can be padded to a multiple of 4 bytes
    if not 8 + length <= len(data) < 8 + length + 4:
        return None
    return bytes(data[8:8 + length])


def is_latched(topic):
    """whether the topic was published with the transient local durability"""
    return any(rosbag2_py.convert_rclcpp_qos_to_rclpy_qos(qos).durability == DurabilityPolicy.TRANSIENT_LOCAL
               for qos in topic.offered_qos_profiles)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('input', help='input bag with old-style ouster_sensor_msgs/msg/PacketMsg')
    parser.add_argument('output', help='output bag')
    parser.add_argument('--start', type=float, default=None, help='start of the converted window [s from the start of the bag]')
    parser.add_argument('--end', type=float, default=None, help='end of the converted window [s from the start of the bag]')
    parser.add_argument('--storage', default=None, help='storage plugin of the output bag (default: same as the input bag)')
    args = parser.parse_args()

    if 'rcv_stamp' not in PacketMsg.get_fields_and_field_types():
        sys.exit('The ouster_sensor_msgs/msg/PacketMsg in the sourced workspace is the old one - nothing to convert to.')

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.input), rosbag2_py.ConverterOptions('', ''))
    metadata = reader.get_metadata()

    bag_start = metadata.starting_time.nanoseconds
    start_time = bag_start + int(args.start * 1e9) if args.start is not None else None
    end_time = bag_start + int(args.end * 1e9) if args.end is not None else None

    writer = rosbag2_py.SequentialWriter()
    storage_id = args.storage if args.storage is not None else metadata.storage_identifier
    writer.open(rosbag2_py.StorageOptions(uri=args.output, storage_id=storage_id), rosbag2_py.ConverterOptions('', ''))

    topics = reader.get_all_topics_and_types()
    packet_topic_names = {topic.name for topic in topics if topic.type == PACKET_TYPE}
    latched_topic_names = {topic.name for topic in topics if is_latched(topic) or topic.name == '/tf_static'}
    for topic in topics:
        if topic.type == PACKET_TYPE:
            # the type hash of the old message does not match the converted one
            topic = rosbag2_py.TopicMetadata(
                id=topic.id, name=topic.name, type=topic.type, serialization_format=topic.serialization_format,
                offered_qos_profiles=topic.offered_qos_profiles)
        writer.create_topic(topic)

    n_packets = n_other = 0
    packet_topics = set()
    while reader.has_next():
        topic, data, t = reader.read_next()
        if end_time is not None and t > end_time:
            break
        if start_time is not None and t < start_time:
            if topic in latched_topic_names:
                writer.write(topic, data, start_time)
                n_other += 1
            continue

        buf = old_packet_buf(data) if topic in packet_topic_names else None
        if buf is not None:
            packet_topics.add(topic)
            msg = PacketMsg()
            msg.rcv_stamp = Time(nanoseconds=t).to_msg()
            msg.buf = buf
            writer.write(topic, serialize_message(msg), t)
            n_packets += 1
        else:
            writer.write(topic, data, t)
            n_other += 1

    del writer

    if not packet_topics:
        print(f'WARNING: no old-style {PACKET_TYPE} found in {args.input} (in the selected window), the output is just a copy.')
    else:
        print(f'converted topics: {", ".join(sorted(packet_topics))}')
    print(f'wrote {n_packets} converted packets and {n_other} other messages to {args.output}')


if __name__ == '__main__':
    main()
