"""Coordinate one fresh ROS experiment inside the project container."""
import argparse
import csv
from dataclasses import dataclass
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import traceback
import threading
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = 'src/ig_slam_bringup/config/experiment.yaml'
POLICIES = ('random_walk', 'random_frontier', 'nearest_frontier', 'info_gain')
TOPICS = '/clock /tf /tf_static /map /scan /robot_description /ground_truth/path /slam/path /exploration/goal /plan'.split()


def arguments(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--policy', required=True, choices=POLICIES)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--duration', type=float, help='simulation seconds')
    parser.add_argument('--world', choices=('house', 'world'))
    parser.add_argument('--config', default=DEFAULT, help='shared YAML relative to checkout')
    parser.add_argument('--output-dir', default='submission_smoke_runs',
                        help='top-level directory, e.g. runs or submission_smoke_runs')
    parser.add_argument('--gui', action='store_true', help='enable Gazebo GUI and RViz')
    parser.add_argument('--ready-timeout', type=int, default=180, help='wall seconds')
    parser.add_argument('--wall-timeout', type=int, help='explorer wall seconds')
    a = parser.parse_args(argv)
    a.config = (ROOT / a.config).resolve()
    if not a.config.is_relative_to(ROOT) or not a.config.is_file():
        parser.error('config must be a file inside this checkout')
    output = (ROOT / a.output_dir).resolve()
    if output.parent != ROOT or output.name.startswith('.') or output.name in (
            'analysis', 'src', 'scripts', 'docker', 'doc', 'build', 'install', 'log'):
        parser.error('choose a top-level data directory inside this checkout')
    a.output_dir = output
    try:
        cfg = yaml.safe_load(a.config.read_text())
        exp = cfg['exploration']
        a.world = a.world or cfg['world']
        if a.seed is None:
            a.seed = exp['policy_seed']
        if a.duration is None:
            a.duration = float(exp['experiment_duration_sec'])
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(f'invalid experiment YAML: {exc}')
    if a.world not in ('world', 'house') or type(a.seed) is not int or not 0 <= a.seed < 2**63:
        parser.error('expected house or world and a nonnegative signed 64-bit seed')
    if not math.isfinite(a.duration) or a.duration <= 0 or a.ready_timeout <= 0:
        parser.error('duration and readiness timeout must be positive and finite')
    if a.wall_timeout is None:
        a.wall_timeout = max(180, 10 * a.duration)
    if a.wall_timeout <= 0:
        parser.error('wall timeout must be positive')
    return a


def commands(a):
    cfg = f'experiment_config:={a.config}'
    world = f'world:={a.world}'
    shared = [cfg, f'policy:={a.policy}', f'policy_seed:={a.seed}']
    return {
        'base': ['ros2', 'launch', 'ig_slam_bringup', 'base.launch.py', cfg, world,
                 f'headless:={str(not a.gui).lower()}', f'use_rviz:={str(a.gui).lower()}'],
        'logger': ['ros2', 'launch', 'ig_slam_eval', 'eval.launch.py', *shared, world,
                   f'output_dir:={a.output_dir}'],
        'explorer': ['ros2', 'launch', 'ig_slam_exploration', 'explore.launch.py', *shared,
                     f'experiment_duration_sec:={a.duration}'],
    }


MANAGER = '/lifecycle_manager_navigation/manage_nodes'


@dataclass(frozen=True)
class StopResult:
    status: int | None
    escalated: bool
    group_gone: bool
    timed_out: bool
    abnormal_output: bool = False

    @property
    def ok(self):
        return (self.status == 0 and self.group_gone and not self.escalated
                and not self.timed_out and not self.abnormal_output)


def group_exists(pid):
    try:
        os.killpg(pid, 0)  # existence probe only
    except ProcessLookupError:
        return False
    return True


@dataclass(frozen=True)
class GroupSnapshot:
    live: tuple = ()
    zombies: tuple = ()
    uncertain: bool = False

    @property
    def state(self):
        if self.live:
            return 'live'
        if self.uncertain:
            return 'unverified'
        return 'zombie-only' if self.zombies else 'gone'


def inspect_group(pgid, root=Path('/proc')):
    """Classify remaining Linux group members without treating zombies as reaped."""
    if not group_exists(pgid):
        return GroupSnapshot()
    live, zombies = [], []
    uncertain = False
    try:
        for entry in root.iterdir():
            if not entry.name.isdigit():
                continue
            try:
                # comm may contain spaces and closing parentheses. After its
                # last ')' the first three fields are state, ppid and pgrp.
                fields = (entry / 'stat').read_text(errors='replace').rsplit(')', 1)[1].split()
                if int(fields[2]) != pgid:
                    continue
                if fields[0] == 'Z':
                    zombies.append(int(entry.name))
                elif fields[0] in ('R', 'S', 'D', 'T', 't', 'I'):
                    live.append(int(entry.name))
                else:
                    uncertain = True
            except (FileNotFoundError, ProcessLookupError):
                continue  # vanished between listing and read
            except (OSError, IndexError, ValueError):
                uncertain = True
    except OSError:
        uncertain = True
    if not group_exists(pgid):
        return GroupSnapshot()
    return GroupSnapshot(tuple(sorted(live)), tuple(sorted(zombies)),
                         uncertain or not (live or zombies))


def stop_process(proc):
    escalated = timed_out = False
    for sig, timeout in ((signal.SIGINT, 30), (signal.SIGTERM, 8), (signal.SIGKILL, 3)):
        status = proc.poll()
        if status is not None:
            remaining = inspect_group(proc.pid)
            if remaining.state == 'gone':
                break
            print(f'Group {proc.pid} after parent exit: {remaining.state} {remaining}')
            if remaining.state == 'zombie-only':
                # Signals cannot reap a zombie. Allow init a brief chance to
                # collect orphans, then fail verification if the group remains.
                for _ in range(10):
                    if not group_exists(proc.pid):
                        break
                    time.sleep(.1)
                if inspect_group(proc.pid).state in ('gone', 'zombie-only'):
                    break
        try:
            if sig == signal.SIGINT and status is None:
                # ROS launch forwards this to children. Avoid duplicate delivery.
                proc.send_signal(sig)
            else:
                os.killpg(proc.pid, sig)
                escalated = sig != signal.SIGINT
        except ProcessLookupError:
            break
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if proc.poll() is not None and not group_exists(proc.pid):
                break
            time.sleep(.1)
        else:
            timed_out = True
            snapshot = inspect_group(proc.pid)
            print(f'PID {proc.pid} group exceeded {timeout}s after {sig.name}: '
                  f'{snapshot.state} {snapshot}', file=sys.stderr)
            continue
        break
    return proc.poll(), escalated, not group_exists(proc.pid), timed_out


class Children:
    """Manage only process groups started by this invocation."""

    def __init__(self):
        self.jobs = {}
        self.reported = None
        self.interrupted = False
        self.explored = self.csv_done = self.mcap_done = False
        self.stops = {}
        self.readers = {}
        self.abnormal = set()
        self.crashes = set()
        self.issues = []

    def start(self, name, cmd):
        print('Starting', name)
        proc = subprocess.Popen(cmd, start_new_session=True, stdin=subprocess.DEVNULL,
                                stdout=subprocess.PIPE, errors='replace',
                                stderr=subprocess.STDOUT, text=True)
        self.jobs[name] = proc
        reader = threading.Thread(target=self.read_logger, args=(proc.stdout, name), daemon=True)
        self.readers[name] = reader
        reader.start()

    def read_logger(self, stream, name='logger'):
        # Forward all output, including child crashes hidden by a zero launch return code.
        for line in stream:
            print(line, end='', flush=True)
            message = line.lower()
            if any(x in message for x in (
                'process has died', 'malloc():', 'corrupted double-linked list',
                'segmentation fault', 'required gazebo process',
            )):
                self.crashes.add(name)
                self.abnormal.add(name)
            elif any(marker in message for marker in (
                'failed to terminate', 'cannot shutdown a ros adapter', 'publisher is invalid',
                'invalid publisher', 'invalidpublisher', "publisher's context is invalid",
                'traceback (most recent call last)', 'caught exception in launch',
            )):
                self.abnormal.add(name)
            if name == 'logger':
                _, found, path = line.partition('Evaluation logger writing run data to ')
                if found:
                    self.reported = Path(path.split('\x1b')[0].strip()).resolve()

    def wait(self, description, seconds, predicate):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if self.interrupted:
                raise KeyboardInterrupt
            for name, proc in self.jobs.items():
                if name in self.crashes:
                    raise RuntimeError(f'{name} reported a process failure during {description}')
                status = proc.poll()
                if status is not None and (name != 'explorer' or status):
                    raise RuntimeError(f'{name} exited early ({status}) during {description}')
            if predicate():
                return
            time.sleep(.1)
        raise RuntimeError(f'timed out after {seconds:g} wall seconds waiting for {description}')

    def warn(self, message):
        self.issues.append(message)
        print('[CLEANUP]', message, file=sys.stderr)

    def stop(self, name):
        proc = self.jobs.pop(name, None)
        if proc is None:
            return self.stops.get(name)
        print('Stopping', name)
        try:
            status, escalated, gone, timeout = stop_process(proc)
            if not gone:
                snapshot = inspect_group(proc.pid)
                print(f'{name}: remaining group {proc.pid}: {snapshot.state} {snapshot}',
                      file=sys.stderr)
            reader = self.readers.get(name)
            if reader:
                reader.join(timeout=2)
                if reader.is_alive():
                    self.warn(f'{name}: output stream still open')
            result = StopResult(status, escalated, gone, timeout, name in self.abnormal)
        except OSError as exc:
            self.warn(f'{name}: cannot verify process group: {exc}')
            result = StopResult(proc.poll(), False, False, False, name in self.abnormal)
        self.stops[name] = result
        print(f'{name}: parent={result.status} escalated={result.escalated} '
              f'group_gone={result.group_gone} timeout={result.timed_out} '
              f'abnormal_output={result.abnormal_output}')
        if not result.ok:
            self.warn(f'{name} failed observable process checks')
        return result


def wait_for_base(jobs, node, timeout):
    import rclpy
    from lifecycle_msgs.srv import GetState
    from lifecycle_msgs.msg import State
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    clocks = set()
    observed = []
    def clock(msg):
        if len(clocks) < 2:
            clocks.add((msg.clock.sec, msg.clock.nanosec))

    def grid(msg):
        if not observed and 0 in msg.data:
            observed.append(True)

    sub = node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
    maps = node.create_subscription(OccupancyGrid, '/map', grid,
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    plan = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    clients = [node.create_client(GetState, f'/{name}/get_state')
               for name in ('bt_navigator', 'planner_server', 'controller_server')]
    pending = {}

    def ready():
        rclpy.spin_once(node, timeout_sec=.05)
        if len(clocks) < 2 or not observed or not nav.server_is_ready() or not plan.server_is_ready():
            return False
        for client in clients:
            if not client.service_is_ready():
                return False
            if client not in pending:
                pending[client] = client.call_async(GetState.Request())
            future = pending[client]
            if not future.done():
                return False
            if future.result().current_state.id != State.PRIMARY_STATE_ACTIVE:
                del pending[client]
                return False
        return True

    jobs.wait('advancing /clock, free /map cells and active Nav2 actions', timeout, ready)
    node.destroy_subscription(sub)
    node.destroy_subscription(maps)


def finalized(bag):
    metadata = bag / 'metadata.yaml'
    if not metadata.is_file():
        return False
    info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
    entries = info['topics_with_message_count']
    topics = {t['topic_metadata']['name'] for t in entries if t['message_count'] > 0}
    missing = sorted(set(TOPICS) - topics)
    if missing:
        raise ValueError('missing or empty recorded topics: ' + ', '.join(missing))
    paths = info['relative_file_paths']
    if (info['storage_identifier'] != 'mcap' or not paths
            or sum(t['message_count'] for t in entries) != info['message_count']):
        raise ValueError('inconsistent MCAP metadata')
    magic = b'\x89MCAP0\r\n'
    for filename in paths:
        if Path(filename).name != filename or not filename.endswith('.mcap'):
            raise ValueError(f'invalid MCAP filename: {filename}')
        path = bag / filename
        if not path.is_file():
            return False
        with path.open('rb') as stream:
            header = stream.read(8)
            stream.seek(-8, 2)
            if header != magic or stream.read() != magic:
                raise ValueError(f'invalid MCAP header or trailer: {filename}')
    return True


def isolate_discovery():
    # Scope the supervisor and its descendants to a private CycloneDDS discovery
    # tag, even if another experiment starts later with the same ROS_DOMAIN_ID.
    if os.environ.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp':
        raise RuntimeError('use the project CycloneDDS container for isolated shutdown')
    tag = secrets.token_hex(16)
    os.environ['CYCLONEDDS_URI'] += (
        f',<CycloneDDS><Domain><Discovery><Tag>{tag}</Tag></Discovery></Domain></CycloneDDS>')


def shutdown_nav2(node):
    import rclpy
    from nav2_msgs.srv import ManageLifecycleNodes

    client = node.create_client(ManageLifecycleNodes, MANAGER)
    try:
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('Nav2 lifecycle service unavailable')
        if node.get_node_names_and_namespaces().count(('lifecycle_manager_navigation', '/')) != 1:
            raise RuntimeError('Nav2 lifecycle manager missing or ambiguous')
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.SHUTDOWN
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if not future.done():
            future.cancel()
            raise RuntimeError('Nav2 lifecycle shutdown response timed out')
        if not future.result().success:
            raise RuntimeError('Nav2 lifecycle shutdown rejected')
        print('[PASS] Nav2 lifecycle manager acknowledged shutdown')
    finally:
        node.destroy_client(client)


def run(a, jobs, node):
    cmd = commands(a)
    # Give DDS a bounded discovery window before launching any publishers.
    until = time.monotonic() + 2
    while time.monotonic() < until:
        if jobs.interrupted:
            raise KeyboardInterrupt
        if any(node.count_publishers(topic) for topic in ('/clock', '/map', '/exploration/decision')):
            raise RuntimeError('ROS domain already active. Choose an unused ROS_DOMAIN_ID.')
        time.sleep(.1)
    jobs.start('base', cmd['base'])
    wait_for_base(jobs, node, a.ready_timeout)
    jobs.start('logger', cmd['logger'])
    jobs.wait('logger output path', 45, lambda: jobs.reported is not None)
    folder = jobs.reported
    prefix = f'{a.world}_{a.policy}_seed{a.seed}_trial'
    if folder.parent != a.output_dir or not folder.name.startswith(prefix):
        raise RuntimeError(f'unexpected logger directory: {folder}')
    print('Run directory:', folder.relative_to(ROOT))
    bag = folder / 'bag'
    if bag.exists():
        raise RuntimeError(f'refusing to reuse {bag}')
    jobs.start('recorder', ['ros2', 'bag', 'record', '--disable-keyboard-controls',
                            '--node-name', 'trial_recorder', '-s', 'mcap', '-o', str(bag),
                            '--topics', *TOPICS])

    def recording():
        return any(bag.glob('*.mcap')) and all(
            any(s.node_name == 'trial_recorder' for s in node.get_subscriptions_info_by_topic(topic))
            for topic in ('/clock', '/map', '/tf'))

    jobs.wait('MCAP file and recorder subscriptions', 45, recording)
    def logging_samples():
        for name in ('estimated_trajectory', 'ground_truth', 'metrics'):
            with (folder / (name + '.csv')).open() as stream:
                if next(csv.DictReader(stream), None) is None:
                    return False
        return True

    jobs.wait('logger pose and metric samples', 45, logging_samples)
    jobs.start('explorer', cmd['explorer'])
    jobs.wait('explorer completion', a.wall_timeout, lambda: jobs.jobs['explorer'].poll() == 0)

    def terminated():
        with (folder / 'decisions.csv').open() as stream:
            events = [row['event'] for row in csv.DictReader(stream)]
        return 'exploration_started' in events and 'terminated' in events

    jobs.wait('logged exploration_started and terminated', 15, terminated)
    explorer = jobs.stop('explorer')
    if not explorer.ok:
        raise RuntimeError('explorer exit was abnormal or unverifiable')
    jobs.explored = True
    print('[PASS] Explorer exited and termination was logged')
    jobs.stop('recorder')
    # Preserve the metadata wait even if the base exits during finalization.
    deadline = time.monotonic() + 15
    while not (bag / 'metadata.yaml').is_file() and time.monotonic() < deadline:
        if jobs.interrupted:
            raise KeyboardInterrupt
        time.sleep(.1)
    jobs.stop('logger')
    jobs.csv_done = (folder / 'config.yaml').is_file() and logging_samples() and terminated()
    if jobs.csv_done:
        print('[PASS] CSV samples and exploration events present')
    else:
        print(f'[ERROR] missing CSV samples, events or config in {folder}', file=sys.stderr)
    jobs.mcap_done = finalized(bag)
    if not jobs.mcap_done:
        raise RuntimeError(f'incomplete MCAP metadata or files in {bag}')
    print('[PASS] MCAP structural checks and ten populated topics')


def cleanup(jobs, node):
    # On interruption, allow ExplorerNode's SIGINT path to cancel active goals
    # before taking down any action servers or recording processes.
    explorer = jobs.stop('explorer')
    jobs.stop('recorder')
    jobs.stop('logger')
    base = jobs.jobs.get('base')
    if jobs.explored and jobs.csv_done and jobs.mcap_done:
        try:
            if not explorer or not explorer.group_gone or not base or base.poll() is not None:
                raise RuntimeError('cannot verify explorer exit and live base')
            shutdown_nav2(node)
        except Exception as exc:
            jobs.warn(f'Nav2 shutdown failed: {exc}')
    jobs.stop('base')


def summary(jobs, failed=False):
    recorded = jobs.explored and jobs.csv_done and jobs.mcap_done
    if jobs.interrupted:
        code = 130
    elif failed or not recorded:
        code = 1
    else:
        code = 2 if jobs.issues else 0
    print('Final supervisor summary')
    for label, ok in [('Exploration', jobs.explored), ('CSV', jobs.csv_done),
                      ('MCAP structure', jobs.mcap_done), ('Observable cleanup', not jobs.issues)]:
        print(f'  {label}: {"PASS" if ok else "FAILED or unverified"}')
    if jobs.reported:
        print(f'  Output retained: {jobs.reported}')
    print({0: 'Recording completed and observable cleanup checks passed.',
           1: 'Experiment or recording failed. Inspect retained data.',
           2: 'Recording completed with cleanup errors. Review diagnostics above.',
           130: 'Interrupted. Check retained files before use.'}[code])
    return code


def main():
    try:
        args = arguments(sys.argv[1:])
    except SystemExit as exc:
        return 1 if exc.code else 0
    isolate_discovery()
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    jobs = Children()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('experiment_supervisor')
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: setattr(jobs, 'interrupted', True))
    failed = False
    try:
        run(args, jobs, node)
    except KeyboardInterrupt:
        jobs.interrupted = True
    except Exception:
        traceback.print_exc()
        failed = True
    finally:
        cleanup(jobs, node)
        for release in (node.destroy_node, rclpy.shutdown):
            try:
                release()
            except Exception as exc:
                jobs.warn(f'ROS supervisor cleanup failed: {exc}')
    return summary(jobs, failed)


if __name__ == '__main__':
    sys.exit(main())
