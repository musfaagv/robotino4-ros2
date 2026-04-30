#!/usr/bin/env python3
import math
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


def load_yaml_file(path):
    with open(path, "r", encoding="utf-8") as f:
        docs = list(yaml.safe_load_all(f))
    # ambil dokumen pertama yang valid
    for d in docs:
        if d is not None:
            return d
    raise RuntimeError(f"Tidak ada data valid di file: {path}")


def to_float(v):
    if isinstance(v, str):
        s = v.strip().lower()
        if s == "nan":
            return float("nan")
        if s in ("inf", "+inf"):
            return float("inf")
        if s == "-inf":
            return float("-inf")
    return float(v)


def build_scan_msg(scan_dict, new_frame_id):
    msg = LaserScan()
    msg.header.frame_id = new_frame_id
    msg.angle_min = float(scan_dict["angle_min"])
    msg.angle_max = float(scan_dict["angle_max"])
    msg.angle_increment = float(scan_dict["angle_increment"])
    msg.time_increment = float(scan_dict["time_increment"])
    msg.scan_time = float(scan_dict["scan_time"])
    msg.range_min = float(scan_dict["range_min"])
    msg.range_max = float(scan_dict["range_max"])
    msg.ranges = [to_float(x) for x in scan_dict["ranges"]]
    msg.intensities = [to_float(x) for x in scan_dict.get("intensities", [])]
    return msg


def build_tf(parent_frame, child_frame, odom_dict):
    t = TransformStamped()
    t.header.frame_id = parent_frame
    t.child_frame_id = child_frame

    pose = odom_dict["pose"]["pose"]
    t.transform.translation.x = float(pose["position"]["x"])
    t.transform.translation.y = float(pose["position"]["y"])
    t.transform.translation.z = float(pose["position"]["z"])

    t.transform.rotation.x = float(pose["orientation"]["x"])
    t.transform.rotation.y = float(pose["orientation"]["y"])
    t.transform.rotation.z = float(pose["orientation"]["z"])
    t.transform.rotation.w = float(pose["orientation"]["w"])
    return t


class TwoScanVisualizer(Node):
    def __init__(self):
        super().__init__("two_scan_visualizer")

        scan_first_dict = load_yaml_file("scan_first.txt")
        scan_last_dict = load_yaml_file("scan_last.txt")
        odom_first_dict = load_yaml_file("odom_first.txt")
        odom_last_dict = load_yaml_file("odom_last.txt")

        self.odom_frame = odom_first_dict["header"]["frame_id"]
        odom_frame_last = odom_last_dict["header"]["frame_id"]

        if self.odom_frame != odom_frame_last:
            raise RuntimeError(
                f"Frame odom pertama ({self.odom_frame}) != odom terakhir ({odom_frame_last})"
            )

        # Nama frame baru untuk dua scan
        self.scan_frame_1 = "scan_pose_1"
        self.scan_frame_2 = "scan_pose_2"

        # Build LaserScan msgs
        self.scan1 = build_scan_msg(scan_first_dict, self.scan_frame_1)
        self.scan2 = build_scan_msg(scan_last_dict, self.scan_frame_2)

        # Publisher scan
        self.pub1 = self.create_publisher(LaserScan, "/scan_pose_1", qos_profile_sensor_data)
        self.pub2 = self.create_publisher(LaserScan, "/scan_pose_2", qos_profile_sensor_data)

        # TF statik dari odom -> pose scan 1 dan odom -> pose scan 2
        # CATATAN:
        # Ini memakai pose odom langsung untuk frame scan.
        # Untuk visualisasi dua snapshot biasanya cukup.
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        tf1 = build_tf(self.odom_frame, self.scan_frame_1, odom_first_dict)
        tf2 = build_tf(self.odom_frame, self.scan_frame_2, odom_last_dict)
        self.tf_broadcaster.sendTransform([tf1, tf2])

        self.timer = self.create_timer(0.5, self.publish_cb)

        self.get_logger().info(f"Fixed/parent frame: {self.odom_frame}")
        self.get_logger().info("Publishing /scan_pose_1 dan /scan_pose_2")
        self.get_logger().info("TF statik telah dikirim:")
        self.get_logger().info(f"  {self.odom_frame} -> {self.scan_frame_1}")
        self.get_logger().info(f"  {self.odom_frame} -> {self.scan_frame_2}")

    def publish_cb(self):
        now = self.get_clock().now().to_msg()
        self.scan1.header.stamp = now
        self.scan2.header.stamp = now
        self.pub1.publish(self.scan1)
        self.pub2.publish(self.scan2)


def main():
    rclpy.init()
    node = TwoScanVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
