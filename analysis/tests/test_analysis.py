"""Offline checks with synthetic events, metrics and poses."""

import numpy as np
import pytest

from analysis import analyze_benchmarks as a


def history(outcomes, reason="time_budget_reached"):
    rows = [dict(event="exploration_started", stamp_sec=10)]
    for i, outcome in enumerate(outcomes):
        pose = dict(goal_x=1, goal_y=2, goal_yaw=0)
        rows.append(dict(event="goal_selected", stamp_sec=11+2*i, latency_ms=i, **pose))
        rows.append(dict(event="nav_outcome", stamp_sec=12+2*i, duration_sec=1,
                         outcome=outcome, **pose))
    rows.append(dict(event="terminated", stamp_sec=10+2*len(outcomes), termination_reason=reason))
    return rows


def test_window_and_duplicate_end():
    rows = history(["timeout", "aborted"], "no_frontiers_remaining")
    metrics, duplicates = a.events(rows + [rows[-1].copy()])
    assert duplicates == 1
    assert (metrics["start_s"], metrics["end_s"], metrics["duration_s"]) == (10, 14, 4)
    assert metrics["aborted"] == metrics["timed_out"] == 1
    assert metrics["unique_xy"] == 1


def test_outcomes_and_denominator():
    metrics, _ = a.events(history(["succeeded", "canceled", "rejected", "timeout", "aborted", "canceled"]))
    assert metrics["resolved"] == 5 and metrics["success_rate"] == 0.2
    assert metrics["budget_canceled"] == 1 and metrics["other_outcomes"] == 2
    other, _ = a.events(history(["canceled"], "no_frontiers_remaining"))
    assert other["resolved"] == 1 and other["success_rate"] == 0


def test_zero_denominators_and_sample_std():
    assert a.events(history(["canceled"]))[0]["success_rate"] is None
    assert a.ratio(1, 0) is None
    assert a.stats([2])["std"] is None
    assert a.stats([1, 3])["std"] == pytest.approx(2**0.5)


def test_pooled_is_weighted_by_attempts(monkeypatch):
    monkeypatch.setattr(a, "POLICIES", ["test"])
    trials = [(dict(policy="test", **a.events(history(outcomes))[0]), None, None)
              for outcomes in (["succeeded"], ["timeout"] * 3)]
    row = next(r for r in a.aggregate(trials) if r["metric"] == "success_rate")
    assert row["mean"] == 0.5
    assert row["pooled_success_rate"] == 0.25


@pytest.mark.parametrize("index", [0, 1, 2, 3])
def test_missing_event(index):
    rows = history(["succeeded"])
    rows.pop(index)
    with pytest.raises(ValueError):
        a.events(rows)


def test_conflicting_end_and_wrong_goal():
    rows = history(["succeeded"])
    with pytest.raises(ValueError):
        a.events(rows + [dict(rows[-1], stamp_sec=13)])
    rows[2]["goal_y"] = 99
    with pytest.raises(ValueError):
        a.events(rows)


def test_planar_path_and_early_hold():
    poses = np.array([[10, 0, 0, 0], [11, 3, 4, 9], [12.5, 3, 1, 8]])
    assert list(a.distance(poses)) == [0, 5, 8]
    metrics = np.array([[10.2, 4], [11, 6], [12, 5]])
    series = a.resample(metrics, poses, 10, 12.5, 4)
    assert list(series["gt_distance_m"]) == [0, 5, 7, 8, 8]
    assert list(series["net_area_m2"]) == [0, 2, 1, 1, 1]
    assert list(series["carried_forward"]) == [False, False, False, True, True]
    assert list(series["exact_metric_sample"]) == [False, True, True, False, False]


def test_strict_window(tmp_path):
    path = tmp_path / "metrics.csv"
    path.write_text(a.METRICS + "\n9,1,400,1\n10,3,1200,2\n11,2,800,5\n12,8,3200,8\n")
    data = a.read_numeric(path, a.METRICS, 10, 11, [], 0.05)
    assert data[:, 1].tolist() == [3, 2]
    assert data[-1, 3] - data[0, 3] == 3


def test_different_map_resolution(tmp_path):
    path = tmp_path / "metrics.csv"
    path.write_text(a.METRICS + "\n10,1,100,1\n11,2.5,250,2\n")
    data = a.read_numeric(path, a.METRICS, 10, 11, [], 0.1)
    assert data[:, 1].tolist() == [1, 2.5]
    with pytest.raises(ValueError, match="inconsistent metrics"):
        a.read_numeric(path, a.METRICS, 10, 11, [], 0.05)


@pytest.mark.parametrize("bad", ["2,nan,400,2", "2,1,400", "0,1,400,2", "1,1,400,2"])
def test_malformed_metrics(tmp_path, bad):
    path = tmp_path / "metrics.csv"
    path.write_text(a.METRICS + "\n1,1,400,1\n" + bad + "\n")
    with pytest.raises(ValueError):
        a.read_numeric(path, a.METRICS, 0, 3, [], 0.05)


def test_missing_and_malformed_decisions(tmp_path):
    path = tmp_path / "decisions.csv"
    with pytest.raises(FileNotFoundError):
        a.decisions(path)
    path.write_text(a.DECISIONS + "\n1,goal_selected,0,1,2,,,,\n")
    with pytest.raises(ValueError, match="fields"):
        a.decisions(path)
