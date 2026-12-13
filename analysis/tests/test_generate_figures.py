"""Offline publication checks using the formal, read-only analysis inputs."""
import csv

import numpy as np
import pytest

from analysis import generate_figures as f


@pytest.fixture(scope="module", autouse=True)
def inputs():
    f.load()


def test_trial_markers_and_aggregates():
    fig, ax = f.plt.subplots()
    f.points(ax, "final_area_m2", f.AREA)
    for i, p in enumerate(f.POL):
        values = f.values(p, "final_area_m2")
        points = [line for line in ax.lines if line.get_markeredgecolor() == f.COLOR[p]]
        assert [line.get_marker() for line in points] == list(f.MARK)
        np.testing.assert_allclose([line.get_ydata()[0] for line in points], values)
        mean, _, bars = ax.containers[i].lines
        assert mean.get_ydata()[0] == pytest.approx(values.mean())
        np.testing.assert_allclose(bars[0].get_segments()[0][:, 1],
                                   values.mean() + np.array([-1, 1])*values.std(ddof=1))
    f.plt.close(fig)


def test_carry_only_for_early_stops():
    fig, ax = f.plt.subplots()
    for k, trial in f.trial.items():
        ax.clear()
        f.trial_line(ax, k, hold=True)
        end = float(trial["duration_s"])
        assert ax.lines[0].get_xdata()[-1] == min(end, f.budget)
        if end < f.budget:
            np.testing.assert_equal(ax.lines[1].get_xdata(), [end, f.budget])
            assert np.all(ax.lines[1].get_ydata() == float(trial["final_area_m2"]))
        else:
            assert len(ax.lines) == 1
    f.plt.close(fig)


def test_distance_preserves_decreases():
    fig, ax = f.plt.subplots()
    k = f.NF, 44
    f.trial_line(ax, k, by_distance=True)
    x, y = ax.lines[0].get_data()
    assert np.any(np.diff(y) < 0)
    assert x[-1] == float(f.trial[k]["gt_distance_m"])
    assert y[-1] == float(f.trial[k]["net_area_m2"])
    f.plt.close(fig)


def test_map_orientation_and_scale():
    fig, ax = f.plt.subplots()
    k = f.RW, 44
    snap = f.snaps[k]["final"]
    a, tr = f.archive(k, snap)
    f.spatial(ax, k, f.bounds([k], ["final"]), "final")
    im, = ax.images
    assert im.origin == "lower" and ax.get_aspect() == 1
    np.testing.assert_array_equal(np.array([-1, 0, 100])[im.get_array()], a)
    m = tr.get_matrix()[:2, :2]
    res = float(snap["resolution_m"])
    assert np.linalg.det(m) == pytest.approx(res**2)
    np.testing.assert_allclose(m.T @ m, np.eye(2)*res**2, atol=1e-12)
    assert float(snap["known_m2"]) != float(f.trial[k]["final_area_m2"])
    f.plt.close(fig)


def test_path_cutoff():
    for k in f.runs:
        end = float(f.snaps[k]["final"]["stamp_s"])
        rows = f.poses[k]
        assert float(rows[-1]["stamp_sec"]) <= float(f.trial[k]["end_s"])
        n = sum(float(r["stamp_sec"]) <= end for r in rows)
        for prefix in ("gt", "initial"):
            np.testing.assert_equal(f.xy(k, prefix, end), f.xy(k, prefix)[:n])


def test_event_table_distinguishes_zero_and_missing(tmp_path, monkeypatch):
    monkeypatch.setattr(f, "OUT", tmp_path)
    (tmp_path/"tables").mkdir()
    f.tables()
    with (tmp_path/"tables/T05_events.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == len(f.events)
    assert any(r["Change (m²)"] == "0.0000" for r in rows)
    for r in rows:
        assert (r["Change (m²)"] == "—") == (r["Maps"] == "Before only")
