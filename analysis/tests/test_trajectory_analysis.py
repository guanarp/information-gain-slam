"""Synthetic trajectory tests. No simulation or formal data needed."""

import numpy as np
import pytest

from analysis import analyze_trajectories as a


def path():
    return np.array([[0., 0., 0.], [1., 0., 0.4], [1., 2., 1.2], [3., 2., -2.8]])


def test_yaw_xyzw_and_quaternion_sign():
    # roll=pi/2 followed by yaw=pi/2
    q = np.array([0.5, 0.5, 0.5, 0.5])
    np.testing.assert_allclose(a.yaw_xyzw([q, -q]), np.pi/2)
    with pytest.raises(ValueError):
        a.yaw_xyzw(np.zeros(4))


def test_wrap_at_branch_cut():
    np.testing.assert_allclose(np.degrees(a.wrap(np.radians([358, -358]))), [-2, 2])


def test_interpolate_shortest_arc():
    s = np.array([[0, 1, 3, np.radians(179)], [0.2, 5, 1, np.radians(-179)]])
    p, valid = a.interpolate(s, np.array([0.1]))
    assert valid[0]
    np.testing.assert_allclose(abs(p[0]), [3, 2, np.pi])


def test_no_extrapolation_and_exact_gap_boundary():
    s = np.array([[1, 0, 0, 0], [1.25, 1, 0, 0]])
    p, valid = a.interpolate(s, np.array([0.99, 1, 1.1, 1.25, 1.26]))
    assert valid.tolist() == [False, True, True, True, False]
    assert np.isnan(p[~valid]).all()


def test_gap_rejected_but_endpoints_preserved():
    s = np.array([[0, 0, 0, 0], [0.4, 1, 1, 0], [0.5, 1, 1, 0]])
    t, _, _, rejected = a.synchronize(s, s)
    np.testing.assert_allclose(t, [0, 0.4, 0.5])
    assert rejected == 3


@pytest.mark.parametrize("method", ["initial", "whole"])
def test_known_rigid_transform(method):
    p = path()
    # Independent 90-degree transform into world.
    world = np.column_stack((2-p[:, 1], p[:, 0]-1, p[:, 2]+np.pi/2))
    r, t = a.alignment(p, world, method)
    np.testing.assert_allclose(t, [2, -1], atol=1e-12)
    assert np.linalg.det(r) == pytest.approx(1)
    pos, angle, _ = a.absolute_errors(a.transform(p, r, t), world)
    assert pos.max() < 1e-12 and angle.max() < 1e-10


def test_no_reflection_or_scale():
    p = path()
    for other in (p * [-1, 1, 1], p * [2, 2, 1]):
        r, t = a.alignment(p, other, "whole")
        assert np.linalg.det(r) == pytest.approx(1)
        np.testing.assert_allclose(r.T @ r, np.eye(2), atol=1e-12)
        assert a.absolute_errors(a.transform(p, r, t), other)[0].max() > 0.1


def test_unidentifiable_alignment():
    with pytest.raises(ValueError, match="spread"):
        a.alignment(path(), np.zeros((4, 3)), "whole")
    square = np.array([[0, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 0]])
    with pytest.raises(ValueError, match="rotation"):
        a.alignment(square, square * [-1, 1, 1], "whole")


def test_line_and_constant_drift():
    gt = np.column_stack((np.arange(4), np.zeros((4, 2))))
    est = gt * [2, 1, 1]
    p = a.transform(est, *a.alignment(est, gt, "initial"))
    _, _, metrics = a.absolute_errors(p, gt)
    assert metrics["ate_final_m"] == 3
    assert metrics["ate_rmse_m"] == pytest.approx(np.sqrt(3.5))
    assert metrics["ate_std_m"] == pytest.approx(np.sqrt(5/3))
    fitted = a.transform(est, *a.alignment(est, gt, "whole"))
    np.testing.assert_allclose(fitted[:, 0], [-1.5, 0.5, 2.5, 4.5])


def test_perfect_trajectory():
    p = path()
    _, _, m = a.absolute_errors(p, p)
    assert all(v == 0 for v in m.values())
    _, d, theta = a.rpe(np.arange(4), p, p, 1, step=1)
    assert np.max(d) < 1e-12 and np.max(theta) < 1e-12


@pytest.mark.parametrize("lag", [1, 5])
def test_linear_and_angular_drift(lag):
    t = np.arange(61) / 10
    gt = np.zeros((len(t), 3))
    est = np.column_stack((t, np.zeros(len(t)), np.radians(10*t)))
    ends, d, theta = a.rpe(t, est, gt, lag)
    assert len(ends) == len(t)-lag*10
    np.testing.assert_allclose(d, lag)
    np.testing.assert_allclose(theta, 10*lag)
    assert a.absolute_errors(est, gt)[2]["yaw_max_deg"] == pytest.approx(60)


def test_rpe_uses_body_frames():
    gt = np.array([[0, 0, 0], [1, 0, 0]])
    est = np.array([[0, 0, np.pi/2], [1, 0, np.pi/2]])
    _, d, theta = a.rpe(np.arange(2), est, gt, 1, step=1)
    assert d[0] == pytest.approx(np.sqrt(2))
    assert theta[0] == pytest.approx(0)


def test_rpe_invariant_under_independent_global_transforms():
    t = np.arange(4)
    p, q = path(), path() * [1.2, 0.9, 0.6]
    expected = a.rpe(t, p, q, 1, step=1)
    result = a.rpe(t, a.transform(p, a.rotation(0.8), [4, 5]),
                   a.transform(q, a.rotation(-1.1), [-2, 1]), 1, step=1)
    np.testing.assert_allclose(result, expected, atol=1e-11)


def test_rpe_never_bridges_missing_ticks():
    times = np.delete(np.arange(21)/10, 5)
    p = np.zeros((len(times), 3))
    ends, _, _ = a.rpe(times, p, p, 1)
    np.testing.assert_allclose(times[ends], np.arange(16, 21)/10)


def test_early_termination_and_overlap(tmp_path):
    file = tmp_path / "poses.csv"
    file.write_text(a.base.POSE + "\n" + "".join(
        f"{t},{x},0,0,0,0,0,1\n" for t, x in [(1, 99), (2, 0), (2.1, 1), (2.2, 2), (2.3, 99)]))
    meta = {}
    p = a.read_pose(file, 2, 2.2, [], "est", meta)
    assert meta["est_outside"] == 2
    t, est, _, _ = a.synchronize(p, p[1:])
    np.testing.assert_allclose(t, [2.1, 2.2])
    np.testing.assert_allclose(est[:, 0], [1, 2])
    with pytest.raises(ValueError, match="overlap"):
        a.synchronize(p, p + [1, 0, 0, 0])
