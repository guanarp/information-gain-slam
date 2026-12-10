#!/usr/bin/env python3
"""Experiment data logger recording SLAM, ground-truth, map coverage, and exploration decisions."""

import copy
import csv
import json
import os
import re
from typing import Any, Dict, Optional, Sequence, Tuple

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String
import yaml

from ig_slam_bringup.experiment_config import (
    default_experiment_config_path,
    load_experiment_config,
)
from ig_slam_bringup.ros_utils import default_sim_time_overrides


def stamp_to_str(stamp: Any) -> str:
    """Format a ROS builtin_interfaces/Time as decimal seconds with nanosecond precision."""
    return f'{int(stamp.sec)}.{int(stamp.nanosec):09d}'


def format_sec_float(sec: float) -> str:
    """Format floating-point simulation seconds consistently with stamp_to_str."""
    whole = int(sec)
    nanos = int(round((sec - whole) * 1_000_000_000))
    if nanos >= 1_000_000_000:
        whole += 1
        nanos -= 1_000_000_000
    return f'{whole}.{max(nanos, 0):09d}'


def compute_observed_area_m2(grid_data: Sequence[int], resolution: float) -> Tuple[int, float]:
    """Return (known_cells, observed_area_m2) from OccupancyGrid data (-1 = unknown)."""
    if resolution <= 0.0:
        raise ValueError(f'Map resolution must be positive, got {resolution}')
    arr = np.asarray(grid_data, dtype=np.int16)
    known_cells = int(np.sum(arr >= 0))
    return known_cells, known_cells * float(resolution) * float(resolution)


def _sanitize_token(value: str) -> str:
    """Use only alphanumeric characters for dirs"""
    base = os.path.splitext(os.path.basename(value))[0]
    cleaned = re.sub(r'[^A-Za-z0-9_-]+', '_', base).strip('_')
    return cleaned or 'unknown'


def create_unique_run_dir(output_dir: str, world: str, policy: str, policy_seed: int) -> str:
    """Create the next trial directory under output_dir."""
    os.makedirs(output_dir, exist_ok=True)
    prefix = f'{_sanitize_token(world)}_{_sanitize_token(policy)}_seed{int(policy_seed)}'
    trial = 1
    while True:
        run_dir = os.path.join(output_dir, f'{prefix}_trial{trial:02d}')
        try:
            os.makedirs(run_dir, exist_ok=False)
            return run_dir
        except FileExistsError:
            trial += 1


def format_decision_row(payload: Dict[str, Any], fallback_stamp: str) -> Sequence[Any]:
    """Convert an /exploration/decision JSON payload into a decisions.csv row.

    Returns [timestamp, event, goal pose x y yaw, latency, outcome, duration, termination reason] with
    possible blank fields.
    """
    stamp_val = payload.get('stamp_sec')
    stamp_str = format_sec_float(float(stamp_val)) if stamp_val is not None else fallback_stamp
    lat = payload.get('latency_ms')
    dur = payload.get('duration_sec')
    return [
        stamp_str,
        payload.get('event', ''),
        payload.get('goal_x', ''),
        payload.get('goal_y', ''),
        payload.get('goal_yaw', ''),
        f'{float(lat):.4f}' if lat is not None else '',
        payload.get('outcome', ''),
        f'{float(dur):.4f}' if dur is not None else '',
        payload.get('termination_reason', ''),
    ]


def write_run_config(run_dir: str, config: Dict[str, Any]) -> None:
    """Write the active experiment configuration YAML into run_dir/config.yaml."""
    with open(os.path.join(run_dir, 'config.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f, sort_keys=False)


class EvalLoggerNode(Node):
    """Logs independent SLAM/GT trajectories, map coverage, distance, and exploration decisions."""

    def __init__(self) -> None:
        super().__init__('eval_logger_node', parameter_overrides=default_sim_time_overrides())

        self.declare_parameter('experiment_config', default_experiment_config_path())
        cfg_path = self.get_parameter('experiment_config').get_parameter_value().string_value
        base_cfg = load_experiment_config(cfg_path)
        exp_cfg = base_cfg.get('exploration', {})

        self.declare_parameter('output_dir', 'runs')
        self.declare_parameter('world', '')
        self.declare_parameter('policy', '')
        self.declare_parameter('policy_seed', -1)
        self.declare_parameter('metrics_rate_hz', 1.0)

        output_dir = self.get_parameter('output_dir').get_parameter_value().string_value
        world = self.get_parameter('world').get_parameter_value().string_value or str(
            base_cfg.get('world', 'house')
        )
        policy = self.get_parameter('policy').get_parameter_value().string_value or str(
            exp_cfg.get('policy', 'temporary_goal')
        )
        seed_param = self.get_parameter('policy_seed').get_parameter_value().integer_value
        policy_seed = seed_param if seed_param >= 0 else int(exp_cfg.get('policy_seed', 42))
        metrics_rate_hz = self.get_parameter('metrics_rate_hz').get_parameter_value().double_value

        self.run_dir = create_unique_run_dir(output_dir, world, policy, policy_seed)

        self._recorded_cfg: Dict[str, Any] = copy.deepcopy(base_cfg)
        self._recorded_cfg['world'] = world
        self._recorded_cfg.setdefault('exploration', {})
        self._recorded_cfg['exploration']['policy'] = policy
        self._recorded_cfg['exploration']['policy_seed'] = int(policy_seed)
        write_run_config(self.run_dir, self._recorded_cfg)

        self._files = []
        self._est_writer = self._open_csv(
            'estimated_trajectory.csv', ['stamp_sec', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']
        )
        self._gt_writer = self._open_csv(
            'ground_truth.csv', ['stamp_sec', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']
        )
        self._metrics_writer = self._open_csv(
            'metrics.csv',
            ['stamp_sec', 'observed_area_m2', 'known_cells', 'distance_traveled_m'],
        )
        self._decisions_writer = self._open_csv(
            'decisions.csv',
            [
                'stamp_sec',
                'event',
                'goal_x',
                'goal_y',
                'goal_yaw',
                'latency_ms',
                'outcome',
                'duration_sec',
                'termination_reason',
            ],
        )

        self._map_msg: Optional[OccupancyGrid] = None
        self._distance_traveled: Optional[float] = None
        self._last_stamp_str = '0.000000000'
        self._termination_recorded = False
        self._closed = False

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(PoseStamped, '/slam/pose', self._on_slam_pose, 50)
        self.create_subscription(PoseStamped, '/ground_truth/pose', self._on_gt_pose, 50)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(
            Float64, '/ground_truth/distance_traveled', self._on_gt_distance, 20
        )
        self.create_subscription(String, '/exploration/decision', self._on_decision, 20)
        self.create_subscription(
            String, '/exploration/run_config', self._on_run_config, latched_qos
        )
        self.create_subscription(
            String, '/exploration/termination_reason', self._on_termination, latched_qos
        )

        period = 1.0 / max(metrics_rate_hz, 0.1)
        self._metrics_timer = self.create_timer(period, self._on_metrics_timer)
        self.get_logger().info(f'Evaluation logger writing run data to {self.run_dir}')

    def _open_csv(self, filename: str, header: Sequence[str]):
        f = open(os.path.join(self.run_dir, filename), 'w', newline='', encoding='utf-8')
        writer = csv.writer(f)
        self._files.append((f, writer))
        writer.writerow(header)
        f.flush()
        return f, writer

    def _current_stamp_str(self) -> str:
        stamp = self.get_clock().now().to_msg()
        if stamp.sec > 0 or stamp.nanosec > 0:
            self._last_stamp_str = stamp_to_str(stamp)
        return self._last_stamp_str

    def _write_pose_row(self, file_and_writer, msg: PoseStamped) -> None:
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            return
        stamp_str = stamp_to_str(stamp)
        self._last_stamp_str = stamp_str
        p = msg.pose.position
        q = msg.pose.orientation
        _, writer = file_and_writer
        writer.writerow([stamp_str, p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def _on_slam_pose(self, msg: PoseStamped) -> None:
        self._write_pose_row(self._est_writer, msg)

    def _on_gt_pose(self, msg: PoseStamped) -> None:
        self._write_pose_row(self._gt_writer, msg)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map_msg = msg

    def _on_gt_distance(self, msg: Float64) -> None:
        self._distance_traveled = float(msg.data)

    def _on_metrics_timer(self) -> None:
        for f, _ in self._files:
            f.flush()
        stamp = self.get_clock().now().to_msg()
        if stamp.sec == 0 and stamp.nanosec == 0:
            return
        self._last_stamp_str = stamp_to_str(stamp)
        if self._map_msg is None or self._distance_traveled is None:
            return
        known_cells, area_m2 = compute_observed_area_m2(
            self._map_msg.data, self._map_msg.info.resolution
        )
        f, writer = self._metrics_writer
        writer.writerow([self._last_stamp_str, f'{area_m2:.4f}', known_cells, f'{self._distance_traveled:.4f}'])
        f.flush()

    def _on_run_config(self, msg: String) -> None:
        runtime_exp = json.loads(msg.data)
        self._recorded_cfg.setdefault('exploration', {}).update(runtime_exp)
        write_run_config(self.run_dir, self._recorded_cfg)

    def _on_decision(self, msg: String) -> None:
        payload = json.loads(msg.data)
        row = format_decision_row(payload, self._current_stamp_str())
        f, writer = self._decisions_writer
        writer.writerow(row)
        f.flush()
        if payload.get('event') == 'terminated':
            self._termination_recorded = True

    def _on_termination(self, msg: String) -> None:
        if self._termination_recorded:
            return
        f, writer = self._decisions_writer
        writer.writerow([
            self._current_stamp_str(),
            'terminated',
            '',
            '',
            '',
            '',
            '',
            '',
            msg.data,
        ])
        f.flush()
        self._termination_recorded = True

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if not self._termination_recorded:
            f, writer = self._decisions_writer
            writer.writerow([
                self._current_stamp_str(),
                'terminated',
                '',
                '',
                '',
                '',
                '',
                '',
                'interrupted',
            ])
        for f, _ in self._files:
            f.flush()
            f.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EvalLoggerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
