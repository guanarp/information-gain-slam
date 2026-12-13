"""No live ROS graph, Docker daemon or recordings needed."""
from io import StringIO
import signal
import subprocess
from unittest.mock import Mock

import pytest
import yaml

from scripts import run_experiment as runner


@pytest.mark.parametrize('policy', runner.POLICIES)
def test_launch_consistency(policy):
    args = runner.arguments(['--policy', policy, '--seed', '0', '--duration', '60'])
    cmds = runner.commands(args)
    for cmd in cmds.values():
        assert f'experiment_config:={args.config}' in cmd
    for role in ('logger', 'explorer'):
        assert f'policy:={policy}' in cmds[role]
        assert 'policy_seed:=0' in cmds[role]
    assert 'experiment_duration_sec:=60.0' in cmds['explorer']
    assert 'headless:=true' in cmds['base']
    assert 'use_rviz:=false' in cmds['base']
    assert 'world:=house' in cmds['logger'] and 'world:=house' in cmds['base']


@pytest.mark.parametrize('flag,value', [
    ('--duration', 'nan'), ('--duration', '0'), ('--seed', '-1'),
    ('--world', 'missing'), ('--output-dir', 'analysis/results'),
    ('--output-dir', '../external'), ('--config', 'missing.yaml'),
    ('--wall-timeout', '-1'), ('--policy', 'temporary_goal'),
])
def test_bad_inputs(flag, value):
    with pytest.raises(SystemExit) as exc:
        runner.arguments(['--policy', 'info_gain', flag, value])
    assert exc.value.code == 2


def test_logger_reports_actual_trial(tmp_path):
    jobs = runner.Children()
    path = tmp_path / 'house_info_gain_seed44_trial09'
    jobs.read_logger(StringIO(f'noise\n[INFO] Evaluation logger writing run data to {path}\x1b[0m\n'))
    assert jobs.reported == path


def test_bag_finalization(tmp_path):
    assert not runner.finalized(tmp_path)
    info = dict(storage_identifier='mcap', message_count=len(runner.TOPICS), relative_file_paths=['bag_0.mcap'],
                topics_with_message_count=[dict(topic_metadata=dict(name=t), message_count=1)
                                           for t in runner.TOPICS])
    (tmp_path/'metadata.yaml').write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=info)))
    assert not runner.finalized(tmp_path)
    (tmp_path/'bag_0.mcap').write_bytes(b'\x89MCAP0\r\nfixture\x89MCAP0\r\n')
    assert runner.finalized(tmp_path)


def test_timeout_and_interruption():
    jobs = runner.Children()
    with pytest.raises(RuntimeError, match='waiting for readiness'):
        jobs.wait('readiness', 0, lambda: False)
    jobs.interrupted = True
    with pytest.raises(KeyboardInterrupt):
        jobs.wait('test', 1, lambda: True)


def test_replay_topics():
    path = runner.ROOT / 'src/ig_slam_bringup/rviz/benchmark_replay.rviz'
    view = yaml.safe_load(path.read_text())['Visualization Manager']
    assert view['Global Options']['Fixed Frame'] == 'map'
    topics = {d.get('Topic', d.get('Description Topic'))['Value'] for d in view['Displays']}
    assert topics == set(runner.TOPICS) - {'/tf', '/tf_static', '/clock'}


def test_replay_rejects_missing_run():
    result = subprocess.run([runner.ROOT/'scripts/replay_bag.sh', 'nonexistent_test_run'])
    assert result.returncode == 2


@pytest.mark.parametrize('method', ['absent', 'empty'])
def test_incomplete_topics(tmp_path, method):
    test_bag_finalization(tmp_path)
    metadata = tmp_path/'metadata.yaml'
    doc = yaml.safe_load(metadata.read_text())
    entries = doc['rosbag2_bagfile_information']['topics_with_message_count']
    if method == 'absent':
        entries.pop()
    else:
        entries[-1]['message_count'] = 0
    metadata.write_text(yaml.safe_dump(doc))
    with pytest.raises(ValueError, match='/plan'):
        runner.finalized(tmp_path)


@pytest.mark.parametrize('case,reason', [
    ('success', None), ('unavailable', 'unavailable'), ('timeout', 'timed out'),
    ('rejected', 'rejected'), ('duplicate', 'ambiguous'),
])
def test_lifecycle(monkeypatch, case, reason):
    ros = pytest.importorskip('rclpy')
    from nav2_msgs.srv import ManageLifecycleNodes
    node = Mock()
    node.get_node_names_and_namespaces.return_value = [
        ('lifecycle_manager_navigation', '/')] * (2 if case == 'duplicate' else 1)
    client = node.create_client.return_value
    client.wait_for_service.return_value = case != 'unavailable'
    future = client.call_async.return_value
    future.done.return_value = case != 'timeout'
    future.result.return_value.success = case != 'rejected'
    spin = Mock()
    monkeypatch.setattr(ros, 'spin_until_future_complete', spin)
    if reason:
        with pytest.raises(RuntimeError, match=reason):
            runner.shutdown_nav2(node)
    else:
        runner.shutdown_nav2(node)
    node.create_client.assert_called_once_with(
        ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
    node.destroy_client.assert_called_once_with(client)
    client.wait_for_service.assert_called_once_with(timeout_sec=3.0)
    if case in ('duplicate', 'unavailable'):
        client.call_async.assert_not_called()
    else:
        assert client.call_async.call_args.args[0].command == ManageLifecycleNodes.Request.SHUTDOWN
        spin.assert_called_once_with(node, future, timeout_sec=10.0)
    if case == 'timeout':
        future.cancel.assert_called_once()


@pytest.mark.parametrize('exit_status', [0, -6, -11])
def test_exited_parent_not_signaled(monkeypatch, exit_status):
    jobs = runner.Children()
    proc = jobs.jobs['base'] = Mock(pid=4321)
    proc.poll.return_value = exit_status
    monkeypatch.setattr(runner, 'group_exists', lambda pid: False)
    send = Mock()
    monkeypatch.setattr(runner.os, 'killpg', send)
    result = jobs.stop('base')
    assert result.group_gone and result.status == exit_status
    assert result.ok == (exit_status == 0)
    assert jobs.stop('base') is result
    proc.send_signal.assert_not_called()
    send.assert_not_called()


def test_parent_first_and_escalation(monkeypatch):
    proc = Mock(pid=123)
    proc.poll.return_value = None
    monkeypatch.setattr(runner, 'group_exists', lambda pid: proc.poll.return_value is None)
    monkeypatch.setattr(runner.time, 'monotonic', Mock(side_effect=[0, 31, 31, 32]))
    def escalate(pid, sig):
        proc.send_signal.assert_called_once_with(signal.SIGINT)
        assert pid == 123 and sig == signal.SIGTERM
        proc.poll.return_value = -15
    monkeypatch.setattr(runner.os, 'killpg', escalate)
    assert runner.stop_process(proc) == (-15, True, True, True)


def test_child_crash_even_when_parent_returns_zero(monkeypatch, capsys):
    jobs = runner.Children()
    jobs.jobs['base'] = Mock(pid=123)
    monkeypatch.setattr(runner, 'stop_process', lambda proc: (0, False, True, False))
    message = '[ERROR] collision_monitor: process has died, exit code -11'
    jobs.read_logger(StringIO(message), 'base')
    assert not jobs.stop('base').ok
    assert message in capsys.readouterr().out


@pytest.mark.parametrize('scenario,code', [
    ('recorded', 0), ('incomplete', 1), ('cleanup', 2), ('interrupt', 130),
])
def test_final_summary(scenario, code, capsys):
    jobs = runner.Children()
    jobs.explored = jobs.csv_done = True
    jobs.mcap_done = scenario != 'incomplete'
    jobs.interrupted = scenario == 'interrupt'
    if scenario == 'cleanup':
        jobs.warn('base shutdown failed')
    assert runner.summary(jobs) == code
    out = capsys.readouterr().out
    assert 'Exploration: PASS' in out and 'Observable cleanup:' in out
    if scenario == 'cleanup':
        assert 'MCAP structure: PASS' in out and 'cleanup errors' in out


@pytest.mark.parametrize('scenario', ['partial', 'interrupt', 'recorded', 'dead_base'])
def test_cleanup_order_and_preservation(monkeypatch, scenario, tmp_path):
    jobs = runner.Children()
    jobs.explored = jobs.csv_done = jobs.mcap_done = scenario in ('recorded', 'dead_base')
    jobs.interrupted = scenario == 'interrupt'
    jobs.reported = tmp_path
    artifact = tmp_path/'decisions.csv'
    artifact.write_text('retained')
    calls = []
    for name in (['base'] if scenario == 'partial' else ['base', 'logger', 'recorder', 'explorer']):
        child = jobs.jobs[name] = Mock()
        child.poll.return_value = 1 if name == 'base' and scenario == 'dead_base' else None
        child.label = name

    def stop(child):
        calls.append(child.label)
        return 0, False, True, False

    def shutdown(node):
        calls.append('lifecycle')
        raise RuntimeError('mock unavailable')

    monkeypatch.setattr(runner, 'stop_process', stop)
    monkeypatch.setattr(runner, 'shutdown_nav2', shutdown)
    runner.cleanup(jobs, Mock())
    assert calls[-1] == 'base' and not jobs.jobs
    if scenario == 'partial':
        assert calls == ['base']
    else:
        assert calls[:3] == ['explorer', 'recorder', 'logger']
    assert ('lifecycle' in calls) == (scenario == 'recorded')
    if scenario in ('recorded', 'dead_base'):
        assert runner.summary(jobs) == 2
    assert artifact.read_text() == 'retained'


def test_active_crash_is_experiment_failure():
    jobs = runner.Children()
    jobs.jobs['base'] = Mock()
    jobs.read_logger(StringIO('malloc(): unsorted double linked list corrupted\n'), 'base')
    with pytest.raises(RuntimeError, match='process failure'):
        jobs.wait('exploration', 1, lambda: True)
    assert runner.summary(jobs, failed=True) == 1


def test_lingering_group_blocks_lifecycle(monkeypatch):
    jobs = runner.Children()
    jobs.explored = jobs.csv_done = jobs.mcap_done = True
    jobs.stops['explorer'] = runner.StopResult(0, True, False, True)
    jobs.jobs['base'] = Mock()
    lifecycle = Mock()
    monkeypatch.setattr(runner, 'shutdown_nav2', lifecycle)
    monkeypatch.setattr(runner, 'stop_process', lambda proc: (0, False, True, False))
    runner.cleanup(jobs, Mock())
    lifecycle.assert_not_called()
    assert runner.summary(jobs) == 2
    assert jobs.stops['base'].ok


def test_group_members_and_reaping(tmp_path, monkeypatch):
    monkeypatch.setattr(runner, 'group_exists', lambda pid: True)
    for pid, state, group in [(20, 'S', 10), (21, 'Z', 10), (22, 'R', 11)]:
        folder = tmp_path / str(pid)
        folder.mkdir()
        (folder / 'stat').write_text(f'{pid} (name ) with spaces) {state} 1 {group} 10')
    snapshot = runner.inspect_group(10, tmp_path)
    assert snapshot.state == 'live'
    assert snapshot.live == (20,) and snapshot.zombies == (21,)
    (tmp_path / '20/stat').write_text('20 (proc) Z 1 10 10')
    assert runner.inspect_group(10, tmp_path).state == 'zombie-only'
    (tmp_path / '20/stat').write_text('unreadable')
    assert runner.inspect_group(10, tmp_path).state == 'unverified'
    monkeypatch.setattr(runner, 'group_exists', lambda pid: False)
    assert runner.inspect_group(10, tmp_path).state == 'gone'


def test_group_probe_without_members_is_inconclusive(tmp_path, monkeypatch):
    monkeypatch.setattr(runner, 'group_exists', lambda pid: True)
    assert runner.inspect_group(10, tmp_path).state == 'unverified'


def test_zombies_are_not_signaled_or_accepted(monkeypatch):
    jobs = runner.Children()
    proc = jobs.jobs['base'] = Mock(pid=10)
    proc.poll.return_value = 0
    monkeypatch.setattr(runner, 'inspect_group', lambda pid: runner.GroupSnapshot(zombies=(21,)))
    monkeypatch.setattr(runner, 'group_exists', lambda pid: True)
    monkeypatch.setattr(runner.time, 'sleep', lambda _: None)
    send = Mock()
    monkeypatch.setattr(runner.os, 'killpg', send)
    result = jobs.stop('base')
    send.assert_not_called()
    proc.send_signal.assert_not_called()
    assert not result.ok and not result.group_gone and not result.escalated


def test_native_allocator_diagnostic_is_visible(capsys):
    jobs = runner.Children()
    jobs.read_logger(StringIO('[parameter_bridge-4] corrupted double-linked list\n'), 'base')
    assert 'base' in jobs.abnormal and 'base' in jobs.crashes
    assert 'corrupted double-linked list' in capsys.readouterr().out


@pytest.fixture
def gazebo_guard():
    import runpy
    pytest.importorskip('launch_ros')
    path = runner.ROOT/'src/ig_slam_bringup/launch/sim.launch.py'
    return runpy.run_path(str(path))['_gazebo_exit']


@pytest.mark.parametrize('status', [0, -15])
def test_gazebo_exit_guard(gazebo_guard, status):
    event = Mock(process_name='gazebo-12', returncode=status)
    assert gazebo_guard(event, Mock(is_shutdown=True)) is None
    with pytest.raises(RuntimeError, match='Required Gazebo process'):
        gazebo_guard(event, Mock(is_shutdown=False))
    event.process_name = 'create-3'
    assert gazebo_guard(event, Mock(is_shutdown=False)) is None


@pytest.mark.parametrize('orderly', [True, False])
def test_launch_service_exit_guard(gazebo_guard, orderly):
    # Real Jazzy launch events with a short-lived stand-in, no Gazebo or ROS graph.
    import sys
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess, RegisterEventHandler, Shutdown
    from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown

    shutdowns = []
    stub = ExecuteProcess(name='gazebo', cmd=[sys.executable, '-c', 'pass'])
    actions = [
        RegisterEventHandler(OnProcessExit(on_exit=gazebo_guard)),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda event, ctx: shutdowns.append(event))),
    ]
    if orderly:
        actions.append(RegisterEventHandler(OnProcessStart(target_action=stub, on_start=[Shutdown()])))
    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription([*actions, stub]))
    assert service.run() == (0 if orderly else 1)
    assert len(shutdowns) == 1
