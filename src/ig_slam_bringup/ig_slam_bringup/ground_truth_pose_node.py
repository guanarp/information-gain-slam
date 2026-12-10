#!/usr/bin/env python3
"""Extract robot ground-truth pose from Gazebo dynamic_pose/info bridge.

Publishes:
  - /ground_truth/pose (geometry_msgs/msg/PoseStamped, frame_id: world)
  - /ground_truth/odom (nav_msgs/msg/Odometry, frame_id: world)
  - /ground_truth/path (nav_msgs/msg/Path, frame_id: map, relative to initial spawn pose)
  - /ground_truth/distance_traveled (std_msgs/msg/Float64, cumulative distance in meters)
"""

import math
from typing import Optional, Tuple

from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
import tf_transformations as tft

from ig_slam_bringup.ros_utils import default_sim_time_overrides
from ig_slam_bringup.slam_pose_node import should_append_path_pose


def _transform_to_matrix(
    translation: Tuple[float, float, float],
    quaternion: Tuple[float, float, float, float],
) -> np.ndarray:
    """Build a 4x4 homogeneous transformation matrix from translation and xyzw quaternion."""
    return tft.concatenate_matrices(
        tft.translation_matrix(translation),
        tft.quaternion_matrix(quaternion),
    )


def accumulate_travel_distance(
    last_xy: Optional[Tuple[float, float]],
    x: float,
    y: float,
    min_step_m: float = 1e-4,
    max_step_m: float = 2.0,
) -> Tuple[Tuple[float, float], float]:
    """Return updated anchor (x, y) and accepted travel increment, avoiding deadband drift."""
    if last_xy is None:
        return (x, y), 0.0
    step = math.hypot(x - last_xy[0], y - last_xy[1])
    if step >= max_step_m:
        # Ignore spawn/teleport spikes by re-anchoring without adding distance.
        return (x, y), 0.0
    if step > min_step_m:
        return (x, y), step
    return last_xy, 0.0


class GroundTruthPoseNode(Node):
    """Republishes Gazebo ground-truth robot pose, aligned path, and travel distance."""

    def __init__(self) -> None:
        super().__init__(
            'ground_truth_pose_node', parameter_overrides=default_sim_time_overrides()
        )

        self.declare_parameter('robot_name', 'waffle_pi')
        self.declare_parameter('input_topic', '/gazebo/dynamic_poses')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('path_min_step_m', 0.05)
        self.declare_parameter('path_min_yaw_rad', 0.1)

        self._robot_name = self.get_parameter('robot_name').get_parameter_value().string_value
        input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        self._world_frame = self.get_parameter('world_frame').get_parameter_value().string_value
        self._map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        self._base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self._path_min_step = (
            self.get_parameter('path_min_step_m').get_parameter_value().double_value
        )
        self._path_min_yaw = (
            self.get_parameter('path_min_yaw_rad').get_parameter_value().double_value
        )

        self._pose_pub = self.create_publisher(PoseStamped, '/ground_truth/pose', 10)
        self._odom_pub = self.create_publisher(Odometry, '/ground_truth/odom', 10)
        self._path_pub = self.create_publisher(Path, '/ground_truth/path', 10)
        self._dist_pub = self.create_publisher(Float64, '/ground_truth/distance_traveled', 10)

        self._map_from_world: Optional[np.ndarray] = None
        self._last_xy: Optional[Tuple[float, float]] = None
        self._last_path_pose: Optional[Tuple[float, float, float]] = None
        self._distance_traveled = 0.0

        self._path = Path()
        self._path.header.frame_id = self._map_frame

        self._matched_logged = False
        self._sub = self.create_subscription(TFMessage, input_topic, self._on_poses, 10)
        self.get_logger().info(
            f"Listening on '{input_topic}' for robot model '{self._robot_name}'"
        )

    def _on_poses(self, msg: TFMessage) -> None:
        if not msg.transforms:
            return

        robot_tf = None
        for transform in msg.transforms:
            if transform.child_frame_id == self._robot_name:
                robot_tf = transform
                break

        if robot_tf is None:
            # Gazebo Harmonic's /world/*/dynamic_pose/info bridges model poses with empty
            # frame IDs; index 0 is the root dynamic model (the spawned TurtleBot3).
            if all(t.child_frame_id == '' for t in msg.transforms):
                robot_tf = msg.transforms[0]
                if not self._matched_logged:
                    self.get_logger().info(
                        'Gazebo dynamic_pose/info has empty child_frame_id; '
                        'tracking root dynamic model (transforms[0]) as ground truth.'
                    )
                    self._matched_logged = True
            else:
                return
        elif not self._matched_logged:
            self.get_logger().info(f"Tracking ground truth for child_frame_id='{self._robot_name}'")
            self._matched_logged = True

        stamp = robot_tf.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        tx = robot_tf.transform.translation.x
        ty = robot_tf.transform.translation.y
        tz = robot_tf.transform.translation.z
        rx = robot_tf.transform.rotation.x
        ry = robot_tf.transform.rotation.y
        rz = robot_tf.transform.rotation.z
        rw = robot_tf.transform.rotation.w

        # World-frame ground-truth pose
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self._world_frame
        pose_msg.pose = Pose()
        pose_msg.pose.position.x = tx
        pose_msg.pose.position.y = ty
        pose_msg.pose.position.z = tz
        pose_msg.pose.orientation.x = rx
        pose_msg.pose.orientation.y = ry
        pose_msg.pose.orientation.z = rz
        pose_msg.pose.orientation.w = rw
        self._pose_pub.publish(pose_msg)

        # World-frame ground-truth odometry
        odom_msg = Odometry()
        odom_msg.header = pose_msg.header
        odom_msg.child_frame_id = self._base_frame
        odom_msg.pose.pose = pose_msg.pose
        self._odom_pub.publish(odom_msg)

        # Cumulative travel distance (only advance anchor when step exceeds jitter deadband)
        self._last_xy, delta = accumulate_travel_distance(self._last_xy, tx, ty)
        self._distance_traveled += delta

        dist_msg = Float64()
        dist_msg.data = self._distance_traveled
        self._dist_pub.publish(dist_msg)

        # Map-aligned trajectory via SE(3) homogeneous transforms:
        # T_map_robot = (T_world_initial)^-1 * T_world_robot
        world_from_robot = _transform_to_matrix((tx, ty, tz), (rx, ry, rz, rw))
        if self._map_from_world is None:
            self._map_from_world = tft.inverse_matrix(world_from_robot)

        map_from_robot = tft.concatenate_matrices(
            self._map_from_world, world_from_robot
        )
        rel_x, rel_y, rel_z = tft.translation_from_matrix(map_from_robot)
        _, _, rel_yaw = tft.euler_from_matrix(map_from_robot)

        if should_append_path_pose(
            self._last_path_pose,
            float(rel_x),
            float(rel_y),
            float(rel_yaw),
            self._path_min_step,
            self._path_min_yaw,
        ):
            self._last_path_pose = (float(rel_x), float(rel_y), float(rel_yaw))
            qx, qy, qz, qw = tft.quaternion_from_matrix(map_from_robot)

            rel_pose = PoseStamped()
            rel_pose.header.stamp = stamp
            rel_pose.header.frame_id = self._map_frame
            rel_pose.pose.position.x = float(rel_x)
            rel_pose.pose.position.y = float(rel_y)
            rel_pose.pose.position.z = float(rel_z)
            rel_pose.pose.orientation.x = float(qx)
            rel_pose.pose.orientation.y = float(qy)
            rel_pose.pose.orientation.z = float(qz)
            rel_pose.pose.orientation.w = float(qw)

            self._path.header.stamp = stamp
            self._path.poses.append(rel_pose)
            self._path_pub.publish(self._path)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GroundTruthPoseNode()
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
