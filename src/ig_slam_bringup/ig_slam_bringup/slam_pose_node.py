#!/usr/bin/env python3
"""Publish SLAM estimated robot pose and trajectory path from TF (map -> base_footprint)."""

import math
from typing import Optional, Tuple

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
import tf2_ros
import tf_transformations as tft

from ig_slam_bringup.ros_utils import default_sim_time_overrides


def shortest_angular_diff(a: float, b: float) -> float:
    """Return absolute shortest angular difference in radians."""
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def should_append_path_pose(
    last_pose: Optional[Tuple[float, float, float]],
    x: float,
    y: float,
    yaw: float,
    min_step_m: float,
    min_yaw_rad: float,
) -> bool:
    """Return True if pose is the first sample or moved/rotated beyond thresholds."""
    if last_pose is None:
        return True
    lx, ly, lyaw = last_pose
    return math.hypot(x - lx, y - ly) >= min_step_m or shortest_angular_diff(yaw, lyaw) >= min_yaw_rad


class SlamPoseNode(Node):
    """Samples map -> base_footprint TF at 10 Hz and publishes /slam/pose and /slam/path."""

    def __init__(self) -> None:
        super().__init__('slam_pose_node', parameter_overrides=default_sim_time_overrides())

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('path_min_step_m', 0.05)
        self.declare_parameter('path_min_yaw_rad', 0.1)

        self._map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        self._base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        publish_rate_hz = self.get_parameter('publish_rate_hz').get_parameter_value().double_value
        self._path_min_step = (
            self.get_parameter('path_min_step_m').get_parameter_value().double_value
        )
        self._path_min_yaw = (
            self.get_parameter('path_min_yaw_rad').get_parameter_value().double_value
        )

        self._pose_pub = self.create_publisher(PoseStamped, '/slam/pose', 10)
        self._path_pub = self.create_publisher(Path, '/slam/path', 10)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._last_stamp_ns: Optional[int] = None
        self._last_path_pose: Optional[Tuple[float, float, float]] = None

        self._path = Path()
        self._path.header.frame_id = self._map_frame

        period_sec = 1.0 / max(publish_rate_hz, 0.1)
        self._timer = self.create_timer(period_sec, self._on_timer)

    def _on_timer(self) -> None:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, rclpy.time.Time()
            )
        except tf2_ros.TransformException:
            return

        stamp = tf.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns <= 0:
            return
        if self._last_stamp_ns is not None and stamp_ns <= self._last_stamp_ns:
            return
        self._last_stamp_ns = stamp_ns

        t = tf.transform.translation
        q = tf.transform.rotation

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self._map_frame
        pose_msg.pose.position.x = t.x
        pose_msg.pose.position.y = t.y
        pose_msg.pose.position.z = t.z
        pose_msg.pose.orientation = q
        self._pose_pub.publish(pose_msg)

        _, _, yaw = tft.euler_from_quaternion((q.x, q.y, q.z, q.w))
        if should_append_path_pose(
            self._last_path_pose, t.x, t.y, yaw, self._path_min_step, self._path_min_yaw
        ):
            self._last_path_pose = (t.x, t.y, yaw)
            self._path.header.stamp = stamp
            self._path.poses.append(pose_msg)
            self._path_pub.publish(self._path)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SlamPoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
