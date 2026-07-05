#!/usr/bin/env python3
"""
scan_merger.py
Merges two LaserScan topics (/scan_front, /scan_rear) into a single
/scan topic, using TF2 to correctly place each lidar's points in a
common frame (base_link) regardless of mounting angle.
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import LaserScan

import tf2_ros
from tf2_ros import TransformException
from message_filters import Subscriber, ApproximateTimeSynchronizer


class ScanMerger(Node):
    def __init__(self):
        super().__init__('scan_merger')

        # ---- Parameters ----
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('front_topic', '/scan_front')
        self.declare_parameter('rear_topic', '/scan_rear')
        self.declare_parameter('output_topic', '/scan')
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment', 0.0058)  # ~0.33 deg, matches common RPLIDAR A1 output
        self.declare_parameter('range_min', 0.05)
        self.declare_parameter('range_max', 12.0)
        self.declare_parameter('sync_slop', 0.05)

        self.target_frame = self.get_parameter('target_frame').value
        front_topic = self.get_parameter('front_topic').value
        rear_topic = self.get_parameter('rear_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.angle_min = self.get_parameter('angle_min').value
        self.angle_max = self.get_parameter('angle_max').value
        self.angle_increment = self.get_parameter('angle_increment').value
        self.range_min = self.get_parameter('range_min').value
        self.range_max = self.get_parameter('range_max').value
        slop = self.get_parameter('sync_slop').value

        self.num_bins = int(round((self.angle_max - self.angle_min) / self.angle_increment)) + 1

        # ---- TF ----
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ---- QoS matching typical lidar drivers (best effort, sensor data) ----
        scan_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # ---- Pub/Sub ----
        self.pub = self.create_publisher(LaserScan, output_topic, 10)

        self.sub_front = Subscriber(self, LaserScan, front_topic, qos_profile=scan_qos)
        self.sub_rear = Subscriber(self, LaserScan, rear_topic, qos_profile=scan_qos)

        self.ts = ApproximateTimeSynchronizer(
            [self.sub_front, self.sub_rear],
            queue_size=10,
            slop=slop,
        )
        self.ts.registerCallback(self.callback)

        self.get_logger().info(
            f'scan_merger started: {front_topic} + {rear_topic} -> {output_topic} '
            f'in frame "{self.target_frame}", {self.num_bins} bins'
        )

    def scan_to_points(self, scan: LaserScan):
        """Convert a LaserScan to (N,2) array of (x, y) points in the scan's own frame."""
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment

        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        ranges = ranges[valid]
        angles = angles[valid]

        xs = ranges * np.cos(angles)
        ys = ranges * np.sin(angles)
        return np.stack([xs, ys], axis=1), scan.header.frame_id

    def transform_points(self, points: np.ndarray, source_frame: str, stamp):
        """Transform Nx2 points from source_frame into self.target_frame."""
        if points.shape[0] == 0:
            return points

        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame, source_frame, stamp,
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
        except TransformException as ex:
            self.get_logger().warn(f'TF lookup failed {source_frame}->{self.target_frame}: {ex}')
            return np.empty((0, 2))

        t = tf.transform.translation
        q = tf.transform.rotation
        # yaw from quaternion (2D robot, so we only need yaw)
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        rot = np.array([[cos_y, -sin_y], [sin_y, cos_y]])
        transformed = points @ rot.T
        transformed[:, 0] += t.x
        transformed[:, 1] += t.y
        return transformed

    def points_to_scan_bins(self, points: np.ndarray, ranges_out: np.ndarray):
        """Bin Cartesian points (already in target_frame) into the merged ranges array by angle."""
        if points.shape[0] == 0:
            return

        r = np.hypot(points[:, 0], points[:, 1])
        theta = np.arctan2(points[:, 1], points[:, 0])

        valid = (r >= self.range_min) & (r <= self.range_max) & \
                (theta >= self.angle_min) & (theta <= self.angle_max)
        r = r[valid]
        theta = theta[valid]

        bin_idx = np.round((theta - self.angle_min) / self.angle_increment).astype(int)
        bin_idx = np.clip(bin_idx, 0, self.num_bins - 1)

        # keep closest range per bin (handles overlap between the two lidars)
        for idx, rng in zip(bin_idx, r):
            if rng < ranges_out[idx]:
                ranges_out[idx] = rng

    def callback(self, front: LaserScan, rear: LaserScan):
        ranges_out = np.full(self.num_bins, np.inf)

        front_pts, front_frame = self.scan_to_points(front)
        rear_pts, rear_frame = self.scan_to_points(rear)

        front_pts_tf = self.transform_points(front_pts, front_frame, front.header.stamp)
        rear_pts_tf = self.transform_points(rear_pts, rear_frame, rear.header.stamp)

        self.points_to_scan_bins(front_pts_tf, ranges_out)
        self.points_to_scan_bins(rear_pts_tf, ranges_out)

        merged = LaserScan()
        merged.header.stamp = front.header.stamp
        merged.header.frame_id = self.target_frame
        merged.angle_min = self.angle_min
        merged.angle_max = self.angle_max
        merged.angle_increment = self.angle_increment
        merged.time_increment = 0.0
        merged.scan_time = front.scan_time
        merged.range_min = self.range_min
        merged.range_max = self.range_max
        merged.ranges = ranges_out.tolist()

        self.pub.publish(merged)


def main(args=None):
    rclpy.init(args=args)
    node = ScanMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()