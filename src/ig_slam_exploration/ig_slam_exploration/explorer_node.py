#!/usr/bin/env python3
"""Timer-driven asynchronous exploration executive node."""

import json
import math
import time
from typing import Any, List, Optional, Sequence, Tuple

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String
import tf2_ros
import tf_transformations as tft

from ig_slam_bringup.experiment_config import (
    default_experiment_config_path,
    load_experiment_config,
)
from ig_slam_bringup.ros_utils import default_sim_time_overrides
from ig_slam_exploration.blacklist import GoalBlacklist
from ig_slam_exploration.grid_utils import compute_path_length, is_valid_path_endpoint
from ig_slam_exploration.policy_interface import (
    Candidate,
    ExplorationContext,
    POLICIES,
)

# ComputePathToPose error codes indicating an invalid/unreachable destination rather than
# a transient TF, planner configuration, or server failure.
_DESTINATION_PLANNER_ERRORS = {
    ComputePathToPose.Result.GOAL_OUTSIDE_MAP,
    ComputePathToPose.Result.GOAL_OCCUPIED,
    ComputePathToPose.Result.NO_VALID_PATH,
}


def classify_plan_result(
    status: int,
    error_code: int,
    path_poses: Sequence[Any],
    goal_x: float,
    goal_y: float,
    endpoint_tolerance_m: float,
) -> Tuple[str, Optional[float]]:
    """Classify a ComputePathToPose result as ('valid', length), ('bad_goal', None), or ('infra_error', None)."""
    if status == GoalStatus.STATUS_SUCCEEDED:
        if is_valid_path_endpoint(path_poses, goal_x, goal_y, endpoint_tolerance_m):
            return ('valid', compute_path_length(path_poses))
        return ('bad_goal', None)

    if error_code in _DESTINATION_PLANNER_ERRORS or (
        status == GoalStatus.STATUS_ABORTED and error_code == ComputePathToPose.Result.NONE
    ):
        return ('bad_goal', None)

    return ('infra_error', None)


class ExplorerNode(Node):
    """Coordinates map/TF readiness, policy selection, path validation, and Nav2 execution."""

    _MAP_FRAME = 'map'
    _BASE_FRAME = 'base_footprint'

    def __init__(self) -> None:
        super().__init__('explorer_node', parameter_overrides=default_sim_time_overrides())

        self.declare_parameter('experiment_config', default_experiment_config_path())
        cfg_path = self.get_parameter('experiment_config').get_parameter_value().string_value
        exp_cfg = load_experiment_config(cfg_path).get('exploration', {})

        self.declare_parameter('policy', '')
        self.declare_parameter('policy_seed', -1)
        self.declare_parameter('experiment_duration_sec', -1.0)
        self.declare_parameter('goal_timeout_sec', -1.0)
        self.declare_parameter('blacklist_radius_m', -1.0)
        self.declare_parameter('blacklist_expiration_sec', -1.0)
        self.declare_parameter('path_endpoint_tolerance_m', 0.55)
        self.declare_parameter('planning_timeout_sec', 10.0)
        self.declare_parameter('max_goals', 0)
        self._frontier_diagnostics = self.declare_parameter('frontier_diagnostics', False).value
        self._endpoint_distances: dict[int, float] = {}

        policy_param = self.get_parameter('policy').get_parameter_value().string_value
        self._policy_name = policy_param or str(exp_cfg.get('policy', 'temporary_goal'))
        if self._policy_name not in POLICIES:
            available = ', '.join(sorted(POLICIES))
            raise ValueError(
                f"Unknown policy '{self._policy_name}'. Available policies: [{available}]"
            )
        self._policy_spec = POLICIES[self._policy_name]

        seed_param = self.get_parameter('policy_seed').get_parameter_value().integer_value
        seed = seed_param if seed_param >= 0 else int(exp_cfg.get('policy_seed', 42))
        self._rng = np.random.default_rng(seed)

        dur_param = self.get_parameter('experiment_duration_sec').get_parameter_value().double_value
        self._duration_sec = (
            dur_param if dur_param >= 0.0 else float(exp_cfg.get('experiment_duration_sec', 300.0))
        )

        timeout_param = self.get_parameter('goal_timeout_sec').get_parameter_value().double_value
        self._goal_timeout_sec = (
            timeout_param if timeout_param >= 0.0 else float(exp_cfg.get('goal_timeout_sec', 45.0))
        )

        bl_rad_param = self.get_parameter('blacklist_radius_m').get_parameter_value().double_value
        bl_radius = (
            bl_rad_param if bl_rad_param >= 0.0 else float(exp_cfg.get('blacklist_radius_m', 0.5))
        )

        bl_exp_param = (
            self.get_parameter('blacklist_expiration_sec').get_parameter_value().double_value
        )
        bl_exp = (
            bl_exp_param
            if bl_exp_param >= 0.0
            else float(exp_cfg.get('blacklist_expiration_sec', 120.0))
        )

        self._blacklist = GoalBlacklist(radius_m=bl_radius, expiration_sec=bl_exp)
        self._path_endpoint_tol = (
            self.get_parameter('path_endpoint_tolerance_m').get_parameter_value().double_value
        )
        self._planning_timeout_sec = (
            self.get_parameter('planning_timeout_sec').get_parameter_value().double_value
        )
        self._max_goals = self.get_parameter('max_goals').get_parameter_value().integer_value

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

        self._map_msg: Optional[OccupancyGrid] = None
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')

        self._goal_pub = self.create_publisher(PoseStamped, '/exploration/goal', 10)
        self._latency_pub = self.create_publisher(Float64, '/exploration/policy_latency_ms', 10)
        self._outcome_pub = self.create_publisher(String, '/exploration/nav_outcome', 10)
        self._decision_pub = self.create_publisher(String, '/exploration/decision', 20)
        self._run_cfg_pub = self.create_publisher(String, '/exploration/run_config', latched_qos)
        self._term_pub = self.create_publisher(
            String, '/exploration/termination_reason', latched_qos
        )

        run_cfg_msg = String()
        run_cfg_msg.data = json.dumps({
            'policy': self._policy_name,
            'policy_seed': seed,
            'experiment_duration_sec': self._duration_sec,
            'goal_timeout_sec': self._goal_timeout_sec,
            'blacklist_radius_m': bl_radius,
            'blacklist_expiration_sec': bl_exp,
        })
        self._run_cfg_pub.publish(run_cfg_msg)

        self._state = 'WAITING_FOR_READY'
        self.finished = False
        self._bt_active = False
        self._bt_state_future = None
        self._experiment_start_sec: Optional[float] = None
        self._empty_selection_rounds = 0
        self._goals_succeeded = 0

        # Active ComputePathToPose state
        self._pending_goal: Optional[Candidate] = None
        self._pending_latency_ms: float = 0.0
        self._plan_send_future = None
        self._plan_goal_handle = None
        self._plan_result_future = None
        self._plan_start_sec: float = 0.0

        # Snapshot + queue for frontier candidate evaluation
        self._eval_map_msg: Optional[OccupancyGrid] = None
        self._eval_robot_pose: Optional[Tuple[float, float, float]] = None
        self._eval_queue: List[Candidate] = []
        self._eval_reachable: List[Candidate] = []
        self._eval_gen_ms: float = 0.0

        # Active NavigateToPose state
        self._active_goal: Optional[Candidate] = None
        self._nav_send_future = None
        self._nav_goal_handle = None
        self._nav_result_future = None
        self._nav_start_sec: float = 0.0

        # Cancellation state
        self._cancel_future = None
        self._cancel_reason: str = ''
        self._cancel_start_sec: float = 0.0

        self._timer = self.create_timer(0.1, self._on_timer)
        self.get_logger().info(
            f"Explorer initialized: policy='{self._policy_name}', seed={seed}, "
            f"duration={self._duration_sec:.1f}s, goal_timeout={self._goal_timeout_sec:.1f}s"
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map_msg = msg

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._MAP_FRAME, self._BASE_FRAME, rclpy.time.Time()
            )
        except tf2_ros.TransformException:
            return None
        q = tf.transform.rotation
        _, _, yaw = tft.euler_from_quaternion((q.x, q.y, q.z, q.w))
        return (tf.transform.translation.x, tf.transform.translation.y, float(yaw))

    def _make_pose_stamped(self, x: float, y: float, yaw: float) -> PoseStamped:
        qx, qy, qz, qw = tft.quaternion_from_euler(0.0, 0.0, yaw)
        pose = PoseStamped()
        pose.header.frame_id = self._MAP_FRAME
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.x = float(qx)
        pose.pose.orientation.y = float(qy)
        pose.pose.orientation.z = float(qz)
        pose.pose.orientation.w = float(qw)
        return pose

    def _publish_decision(self, payload: dict) -> None:
        msg = String()
        msg.data = json.dumps(payload)
        self._decision_pub.publish(msg)

    def _publish_outcome(self, outcome: str, goal: Candidate, duration_sec: float, now: float) -> None:
        msg = String()
        msg.data = json.dumps({
            'outcome': outcome,
            'goal_x': round(goal.x, 4),
            'goal_y': round(goal.y, 4),
            'goal_yaw': round(goal.yaw, 4),
            'duration_sec': round(duration_sec, 4),
        })
        self._outcome_pub.publish(msg)
        self._publish_decision({
            'stamp_sec': now,
            'event': 'nav_outcome',
            'goal_x': goal.x,
            'goal_y': goal.y,
            'goal_yaw': goal.yaw,
            'outcome': outcome,
            'duration_sec': duration_sec,
        })

    def _finish(self, reason: str, now: Optional[float] = None) -> None:
        if self.finished:
            return
        self.finished = True
        self._state = 'FINISHED'
        stamp_sec = now if now is not None else self._now_sec()
        self._publish_decision({
            'stamp_sec': stamp_sec,
            'event': 'terminated',
            'termination_reason': reason,
        })
        msg = String()
        msg.data = reason
        self._term_pub.publish(msg)
        self.get_logger().info(f'Exploration finished: {reason}')
        self._timer.cancel()

    def _on_timer(self) -> None:
        if self.finished:
            return

        now = self._now_sec()
        if self._state == 'WAITING_FOR_READY':
            self._step_waiting_for_ready(now)
            return

        if (
            self._experiment_start_sec is not None
            and self._duration_sec > 0.0
            and (now - self._experiment_start_sec) >= self._duration_sec
            and self._state != 'CANCELING'
        ):
            self._handle_time_budget_exceeded(now)
            return

        if self._state == 'SELECTING':
            self._step_selecting(now)
        elif self._state in ('PLANNING', 'EVALUATING_CANDIDATES'):
            self._check_planning_timeout(now)
        elif self._state == 'NAVIGATING':
            self._step_navigating(now)
        elif self._state == 'CANCELING':
            self._step_canceling(now)

    def _step_waiting_for_ready(self, now: float) -> None:
        if now <= 0.0:
            return
        if self._map_msg is None or not self._map_msg.data:
            return
        if self._lookup_robot_pose() is None:
            return
        if not (self._plan_client.server_is_ready() and self._nav_client.server_is_ready()):
            return

        if not self._bt_active:
            if not self._bt_state_client.service_is_ready():
                return
            if self._bt_state_future is None:
                self._bt_state_future = self._bt_state_client.call_async(GetState.Request())
                return
            if not self._bt_state_future.done():
                return
            res = self._bt_state_future.result()
            self._bt_state_future = None
            if res is None or res.current_state.id != State.PRIMARY_STATE_ACTIVE:
                return
            self._bt_active = True

        self._experiment_start_sec = now
        self._state = 'SELECTING'
        self._publish_decision({'stamp_sec': now, 'event': 'exploration_started'})
        self.get_logger().info('Map, TF, and Nav2 ready; starting exploration.')

    def _cancel_pending_plan(self) -> None:
        if self._plan_goal_handle is not None:
            try:
                self._plan_goal_handle.cancel_goal_async()
            except Exception:
                pass
        elif self._plan_send_future is not None and not self._plan_send_future.done():
            self._plan_send_future.add_done_callback(
                lambda fut: fut.result().cancel_goal_async()
                if fut.result() is not None and fut.result().accepted
                else None
            )
        self._plan_send_future = None
        self._plan_goal_handle = None
        self._plan_result_future = None
        self._pending_goal = None

    def _handle_time_budget_exceeded(self, now: float) -> None:
        if self._state in ('PLANNING', 'EVALUATING_CANDIDATES'):
            self._cancel_pending_plan()
        if self._state == 'NAVIGATING' and (
            self._nav_goal_handle is not None or self._nav_send_future is not None
        ):
            self.get_logger().info('Experiment time budget reached; canceling active goal.')
            self._begin_navigation_cancel('time_budget_reached', now)
            return
        self._finish('time_budget_reached', now)

    def _build_context(
        self,
        map_msg: OccupancyGrid,
        robot_pose: Tuple[float, float, float],
        now: float,
        candidates: Optional[List[Candidate]] = None,
    ) -> ExplorationContext:
        return ExplorationContext(
            map_msg=map_msg,
            robot_pose=robot_pose,
            rng=self._rng,
            is_blacklisted=lambda x, y: self._blacklist.is_blacklisted(x, y, now),
            candidates=candidates or [],
        )

    def _record_empty_round(self, now: float, reason: str) -> None:
        self._empty_selection_rounds += 1
        if self._empty_selection_rounds >= 5:
            self._finish(reason, now)
        else:
            self._state = 'SELECTING'

    def _step_selecting(self, now: float) -> None:
        if self._map_msg is None:
            return
        robot_pose = self._lookup_robot_pose()
        if robot_pose is None:
            self.get_logger().warning('TF unavailable during goal selection; waiting.', throttle_duration_sec=5.0)
            return
        if not (self._plan_client.server_is_ready() and self._nav_client.server_is_ready()):
            self.get_logger().warning('Nav2 servers unavailable; waiting.', throttle_duration_sec=5.0)
            return

        map_snap = self._map_msg
        ctx = self._build_context(map_snap, robot_pose, now)

        if self._policy_spec.candidate_generator is not None:
            if self._frontier_diagnostics:
                ctx.frontier_stats = {}
                self._endpoint_distances.clear()
            t0 = time.perf_counter()
            candidates = self._policy_spec.candidate_generator(ctx)
            gen_ms = (time.perf_counter() - t0) * 1000.0
            candidates = [c for c in candidates if not ctx.is_blacklisted(c.x, c.y)]
            if self._frontier_diagnostics:
                stamp = map_snap.header.stamp
                stats = ' '.join(f'{k}={v}' for k, v in ctx.frontier_stats.items())
                self.get_logger().info(
                    f'Frontiers map={stamp.sec}.{stamp.nanosec:09d} {stats} '
                    f'generated={len(candidates)}' + ('' if candidates else ' reachable=0')
                )
            if not candidates:
                self._record_empty_round(now, 'no_frontiers_remaining')
                return
            self._eval_map_msg = map_snap
            self._eval_robot_pose = robot_pose
            self._eval_gen_ms = gen_ms
            self._eval_queue = candidates
            self._eval_reachable = []
            self._state = 'EVALUATING_CANDIDATES'
            self._send_plan_request(self._eval_queue.pop(0), now)
            return

        t0 = time.perf_counter()
        candidate = self._policy_spec.select_goal(ctx)
        self._pending_latency_ms = (time.perf_counter() - t0) * 1000.0
        if candidate is None:
            self._record_empty_round(now, 'no_goals_remaining')
            return

        self._state = 'PLANNING'
        self._send_plan_request(candidate, now)

    def _send_plan_request(self, candidate: Candidate, now: float) -> None:
        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal = self._make_pose_stamped(candidate.x, candidate.y, candidate.yaw)
        goal_msg.use_start = False

        self._pending_goal = candidate
        self._plan_goal_handle = None
        self._plan_result_future = None
        self._plan_start_sec = now
        self._plan_send_future = self._plan_client.send_goal_async(goal_msg)
        self._plan_send_future.add_done_callback(self._on_plan_goal_response)

    def _on_plan_goal_response(self, future) -> None:
        if self.finished or future is not self._plan_send_future:
            return
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self._handle_plan_outcome('infra_error', None)
            return
        self._plan_goal_handle = goal_handle
        self._plan_result_future = goal_handle.get_result_async()
        self._plan_result_future.add_done_callback(self._on_plan_result)

    def _on_plan_result(self, future) -> None:
        if self.finished or future is not self._plan_result_future:
            return
        res = future.result()
        if res is None or self._pending_goal is None:
            self._handle_plan_outcome('infra_error', None)
            return
        error_code = (
            res.result.error_code if res.result is not None else ComputePathToPose.Result.UNKNOWN
        )
        poses = res.result.path.poses if res.result is not None else []
        outcome, path_len = classify_plan_result(
            res.status,
            error_code,
            poses,
            self._pending_goal.x,
            self._pending_goal.y,
            self._path_endpoint_tol,
        )
        if self._frontier_diagnostics and self._state == 'EVALUATING_CANDIDATES' and outcome == 'valid':
            # Candidate objects remain alive through selection. Measure from the same
            # map-frame robot pose used to generate the candidates.
            rx, ry, _ = self._eval_robot_pose
            end = poses[-1].pose.position
            self._endpoint_distances[id(self._pending_goal)] = math.hypot(end.x - rx, end.y - ry)
        self._handle_plan_outcome(outcome, path_len)

    def _check_planning_timeout(self, now: float) -> None:
        if (now - self._plan_start_sec) > self._planning_timeout_sec:
            self.get_logger().warning('ComputePathToPose timed out; canceling.')
            self._cancel_pending_plan()
            if self._state == 'EVALUATING_CANDIDATES':
                self._advance_candidate_evaluation(now)
            else:
                self._record_empty_round(now, 'no_goals_remaining')

    def _handle_plan_outcome(self, outcome: str, path_len: Optional[float]) -> None:
        now = self._now_sec()
        candidate = self._pending_goal
        self._pending_goal = None
        self._plan_send_future = None
        self._plan_goal_handle = None
        self._plan_result_future = None

        if candidate is None:
            return

        if self._state == 'EVALUATING_CANDIDATES':
            if outcome == 'valid':
                candidate.path_length = path_len
                self._eval_reachable.append(candidate)
            elif outcome == 'bad_goal':
                self._blacklist.add(candidate.x, candidate.y, now)
            self._advance_candidate_evaluation(now)
            return

        if self._state != 'PLANNING':
            return

        if outcome == 'valid':
            candidate.path_length = path_len
            self._dispatch_navigation(candidate, self._pending_latency_ms, now)
            return

        if outcome == 'bad_goal':
            self._blacklist.add(candidate.x, candidate.y, now)
        else:
            self.get_logger().warning('ComputePathToPose failed due to infrastructure error; retrying.')
        self._record_empty_round(now, 'no_goals_remaining')

    def _advance_candidate_evaluation(self, now: float) -> None:
        if self._eval_queue:
            self._send_plan_request(self._eval_queue.pop(0), now)
            return

        if self._frontier_diagnostics:
            self.get_logger().info(f'Frontiers reachable={len(self._eval_reachable)}')
        if not self._eval_reachable:
            self._record_empty_round(now, 'no_frontiers_remaining')
            return

        ctx = self._build_context(
            self._eval_map_msg,
            self._eval_robot_pose,
            now,
            candidates=self._eval_reachable,
        )
        t0 = time.perf_counter()
        selected = self._policy_spec.select_goal(ctx)
        select_ms = (time.perf_counter() - t0) * 1000.0
        if selected is None:
            self._record_empty_round(now, 'no_frontiers_remaining')
            return

        if self._frontier_diagnostics:
            rx, ry, _ = self._eval_robot_pose
            distance = math.hypot(selected.x - rx, selected.y - ry)
            endpoint = self._endpoint_distances.get(id(selected), math.nan)
            self.get_logger().info(
                f'Frontier goal=({selected.x:.4f}, {selected.y:.4f}) '
                f'distance_m={distance:.4f} path_length_m={selected.path_length:.4f} '
                f'endpoint_displacement_m={endpoint:.4f}'
            )
        self._dispatch_navigation(selected, self._eval_gen_ms + select_ms, now)

    def _dispatch_navigation(self, candidate: Candidate, latency_ms: float, now: float) -> None:
        self._empty_selection_rounds = 0
        pose_msg = self._make_pose_stamped(candidate.x, candidate.y, candidate.yaw)
        self._goal_pub.publish(pose_msg)

        latency_msg = Float64()
        latency_msg.data = float(latency_ms)
        self._latency_pub.publish(latency_msg)

        self._publish_decision({
            'stamp_sec': now,
            'event': 'goal_selected',
            'goal_x': candidate.x,
            'goal_y': candidate.y,
            'goal_yaw': candidate.yaw,
            'latency_ms': latency_ms,
        })

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = pose_msg

        self._active_goal = candidate
        self._nav_send_future = self._nav_client.send_goal_async(nav_goal)
        self._nav_goal_handle = None
        self._nav_result_future = None
        self._nav_start_sec = now
        self._state = 'NAVIGATING'

        self.get_logger().info(
            f'Navigating to ({candidate.x:.2f}, {candidate.y:.2f}), '
            f'path_len={candidate.path_length or 0.0:.2f}m, latency={latency_ms:.2f}ms'
        )

    def _begin_navigation_cancel(self, reason: str, now: float) -> None:
        self._cancel_reason = reason
        self._cancel_start_sec = now
        self._cancel_future = None
        if self._nav_goal_handle is not None:
            self._cancel_future = self._nav_goal_handle.cancel_goal_async()
        self._state = 'CANCELING'

    def _reset_navigation(self) -> None:
        self._active_goal = None
        self._nav_send_future = None
        self._nav_goal_handle = None
        self._nav_result_future = None
        self._cancel_future = None

    def _step_navigating(self, now: float) -> None:
        goal = self._active_goal
        elapsed = now - self._nav_start_sec

        if self._goal_timeout_sec > 0.0 and elapsed >= self._goal_timeout_sec:
            self.get_logger().warning(
                f'Navigation goal ({goal.x:.2f}, {goal.y:.2f}) timed out after {elapsed:.1f}s; canceling.'
            )
            self._begin_navigation_cancel('timeout', now)
            return

        if self._nav_result_future is None:
            if not self._nav_send_future.done():
                return
            goal_handle = self._nav_send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().warning('NavigateToPose goal rejected by server.')
                if self._nav_client.server_is_ready():
                    self._blacklist.add(goal.x, goal.y, now)
                self._publish_outcome('rejected', goal, elapsed, now)
                self._reset_navigation()
                self._state = 'SELECTING'
                return
            self._nav_goal_handle = goal_handle
            self._nav_result_future = goal_handle.get_result_async()
            return

        if not self._nav_result_future.done():
            return

        res = self._nav_result_future.result()
        status = res.status if res is not None else GoalStatus.STATUS_UNKNOWN
        self._reset_navigation()

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._publish_outcome('succeeded', goal, elapsed, now)
            self._goals_succeeded += 1
            if self._max_goals > 0 and self._goals_succeeded >= self._max_goals:
                self._finish('goal_limit_reached', now)
                return
        elif status == GoalStatus.STATUS_ABORTED:
            self._blacklist.add(goal.x, goal.y, now)
            self._publish_outcome('aborted', goal, elapsed, now)
        elif status == GoalStatus.STATUS_CANCELED:
            self._publish_outcome('canceled', goal, elapsed, now)
        else:
            self._publish_outcome('unknown', goal, elapsed, now)

        self._state = 'SELECTING'

    def _step_canceling(self, now: float) -> None:
        # If cancel began before send_goal_async resolved, catch the late goal handle and cancel it.
        if self._nav_goal_handle is None and self._nav_send_future is not None:
            if self._nav_send_future.done():
                goal_handle = self._nav_send_future.result()
                if goal_handle is not None and goal_handle.accepted:
                    self._nav_goal_handle = goal_handle
                    self._nav_result_future = goal_handle.get_result_async()
                    self._cancel_future = goal_handle.cancel_goal_async()
                else:
                    self._finalize_cancel(now, accepted=False)
                    return

        result_done = self._nav_result_future is not None and self._nav_result_future.done()
        cancel_rejected = False
        if self._cancel_future is not None and self._cancel_future.done():
            cres = self._cancel_future.result()
            if cres is not None and cres.return_code != CancelGoal.Response.ERROR_NONE:
                cancel_rejected = True

        timed_out = (now - self._cancel_start_sec) >= 3.0
        if not (result_done or cancel_rejected or timed_out):
            return

        self._finalize_cancel(now, accepted=True)

    def _finalize_cancel(self, now: float, accepted: bool) -> None:
        goal = self._active_goal
        elapsed = now - self._nav_start_sec
        self._reset_navigation()

        if self._cancel_reason == 'time_budget_reached':
            if goal is not None and accepted:
                self._publish_outcome('canceled', goal, elapsed, now)
            self._finish('time_budget_reached', now)
            return

        if goal is not None:
            if accepted:
                self._blacklist.add(goal.x, goal.y, now)
            self._publish_outcome('timeout', goal, elapsed, now)
        self._state = 'SELECTING'

    def cancel_active_goal(self):
        self._cancel_pending_plan()
        if self._nav_goal_handle is not None:
            try:
                return self._nav_goal_handle.cancel_goal_async()
            except Exception:
                return None
        return None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ExplorerNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
        if rclpy.ok() and node.finished:
            # Spin briefly so latched /exploration/termination_reason flushes to subscribers.
            end_t = time.monotonic() + 0.3
            while rclpy.ok() and time.monotonic() < end_t:
                rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        fut = node.cancel_active_goal()
        if fut is not None and rclpy.ok():
            rclpy.spin_until_future_complete(node, fut, timeout_sec=1.0)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
