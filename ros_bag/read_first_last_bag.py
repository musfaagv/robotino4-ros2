#!/usr/bin/env python3
import os
import sys
import pprint

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def usage():
    print("Usage: python3 read_first_last_bag.py /path/to/bag_folder")
    print("Contoh: python3 read_first_last_bag.py /home/king/robotino4-ros2/ros_bag/robotino_03")
    sys.exit(1)


def header_stamp_to_str(msg):
    if hasattr(msg, "header"):
        return f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}"
    return "-"


def write_odom(filepath, label, bag_timestamp_ns, msg):
    with open(filepath, "w", encoding="utf-8") as f:
        f.write(f"{label}\n")
        f.write("TOPIC: /odom\n")
        f.write(f"bag_timestamp_ns: {bag_timestamp_ns}\n")
        f.write(f"header.stamp: {header_stamp_to_str(msg)}\n")
        f.write(f"header.frame_id: {msg.header.frame_id}\n")
        f.write(f"child_frame_id: {msg.child_frame_id}\n")
        f.write("\nPOSE\n")
        f.write(f"  position.x: {msg.pose.pose.position.x}\n")
        f.write(f"  position.y: {msg.pose.pose.position.y}\n")
        f.write(f"  position.z: {msg.pose.pose.position.z}\n")
        f.write(f"  orientation.x: {msg.pose.pose.orientation.x}\n")
        f.write(f"  orientation.y: {msg.pose.pose.orientation.y}\n")
        f.write(f"  orientation.z: {msg.pose.pose.orientation.z}\n")
        f.write(f"  orientation.w: {msg.pose.pose.orientation.w}\n")
        f.write("\nTWIST\n")
        f.write(f"  linear.x: {msg.twist.twist.linear.x}\n")
        f.write(f"  linear.y: {msg.twist.twist.linear.y}\n")
        f.write(f"  linear.z: {msg.twist.twist.linear.z}\n")
        f.write(f"  angular.x: {msg.twist.twist.angular.x}\n")
        f.write(f"  angular.y: {msg.twist.twist.angular.y}\n")
        f.write(f"  angular.z: {msg.twist.twist.angular.z}\n")
        f.write("\nPOSE COVARIANCE\n")
        f.write(pprint.pformat(list(msg.pose.covariance), width=120))
        f.write("\n\nTWIST COVARIANCE\n")
        f.write(pprint.pformat(list(msg.twist.covariance), width=120))
        f.write("\n")


def write_scan(filepath, label, bag_timestamp_ns, msg):
    with open(filepath, "w", encoding="utf-8") as f:
        f.write(f"{label}\n")
        f.write("TOPIC: /scan\n")
        f.write(f"bag_timestamp_ns: {bag_timestamp_ns}\n")
        f.write(f"header.stamp: {header_stamp_to_str(msg)}\n")
        f.write(f"header.frame_id: {msg.header.frame_id}\n")
        f.write(f"angle_min: {msg.angle_min}\n")
        f.write(f"angle_max: {msg.angle_max}\n")
        f.write(f"angle_increment: {msg.angle_increment}\n")
        f.write(f"time_increment: {msg.time_increment}\n")
        f.write(f"scan_time: {msg.scan_time}\n")
        f.write(f"range_min: {msg.range_min}\n")
        f.write(f"range_max: {msg.range_max}\n")
        f.write(f"jumlah_ranges: {len(msg.ranges)}\n")
        f.write(f"jumlah_intensities: {len(msg.intensities)}\n")
        f.write("\nRANGES (1 scan penuh)\n")
        f.write(pprint.pformat(list(msg.ranges), width=120))
        f.write("\n\nINTENSITIES\n")
        f.write(pprint.pformat(list(msg.intensities), width=120))
        f.write("\n")


def main():
    if len(sys.argv) != 2:
        usage()

    bag_path = sys.argv[1]
    if not os.path.isdir(bag_path):
        print(f"Folder bag tidak ditemukan: {bag_path}")
        sys.exit(1)

    storage_options = rosbag2_py.StorageOptions(
        uri=bag_path,
        storage_id="sqlite3"
    )
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr"
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topics_and_types = reader.get_all_topics_and_types()
    type_map = {item.name: item.type for item in topics_and_types}

    targets = ["/odom", "/scan"]
    for topic in targets:
        if topic not in type_map:
            print(f"Topic {topic} tidak ditemukan di bag.")
            print("Topic yang tersedia:")
            for name in sorted(type_map.keys()):
                print(f"  - {name} : {type_map[name]}")
            sys.exit(1)

    msg_classes = {topic: get_message(type_map[topic]) for topic in targets}

    first = {}
    last = {}

    while reader.has_next():
        topic_name, serialized_data, bag_timestamp_ns = reader.read_next()
        if topic_name in targets:
            msg = deserialize_message(serialized_data, msg_classes[topic_name])

            if topic_name not in first:
                first[topic_name] = (bag_timestamp_ns, msg)

            last[topic_name] = (bag_timestamp_ns, msg)

    if "/odom" not in first or "/scan" not in first:
        print("Bag terbaca, tetapi /odom atau /scan tidak ditemukan.")
        sys.exit(1)

    odom_first_path = os.path.join(bag_path, "odom_first.txt")
    odom_last_path = os.path.join(bag_path, "odom_last.txt")
    scan_first_path = os.path.join(bag_path, "scan_first.txt")
    scan_last_path = os.path.join(bag_path, "scan_last.txt")

    write_odom(odom_first_path, "PESAN PERTAMA /odom", first["/odom"][0], first["/odom"][1])
    write_odom(odom_last_path, "PESAN TERAKHIR /odom", last["/odom"][0], last["/odom"][1])
    write_scan(scan_first_path, "SCAN PERTAMA /scan", first["/scan"][0], first["/scan"][1])
    write_scan(scan_last_path, "SCAN TERAKHIR /scan", last["/scan"][0], last["/scan"][1])

    print("Selesai.")
    print("File hasil:")
    print(f"  {odom_first_path}")
    print(f"  {odom_last_path}")
    print(f"  {scan_first_path}")
    print(f"  {scan_last_path}")


if __name__ == "__main__":
    main()
