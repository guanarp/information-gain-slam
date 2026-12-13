"""Planar ATE and fixed-time SE(2) RPE on the formal house benchmark."""

import numpy as np
import yaml

if __package__:
    from . import analyze_benchmarks as base
else:
    import analyze_benchmarks as base

STEP = 0.1
MAX_GAP = 0.25
EPS = 1e-9  # simulation timestamps are logged to nanoseconds


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def yaw_xyzw(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    base.check(np.all(np.isfinite(norm) & (norm > 0)), "invalid quaternion")
    x, y, z, w = np.moveaxis(q / norm, -1, 0)
    return np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def interpolate(samples, times, max_gap=MAX_GAP):
    """Input columns t, x, y, yaw. Exact observations need no interpolation."""
    t = samples[:, 0]
    base.check(len(t) >= 2 and np.all(np.diff(t) > 0), "invalid pose timestamps")
    right = np.searchsorted(t, times).clip(1, len(t)-1)
    a, b = t[right-1], t[right]
    exact = (times == a) | (times == b)
    supported = (times >= t[0]) & (times <= t[-1]) & (exact | (b-a <= max_gap + 1e-12))
    pose = np.full((len(times), 3), np.nan)
    for i, values in enumerate((samples[:, 1], samples[:, 2], np.unwrap(samples[:, 3]))):
        pose[supported, i] = np.interp(times[supported], t, values)
    pose[:, 2] = wrap(pose[:, 2])
    return pose, supported


def synchronize(est, gt, step=STEP, max_gap=MAX_GAP):
    lo = max(est[0, 0], gt[0, 0])
    hi = min(est[-1, 0], gt[-1, 0])
    base.check(hi > lo and 0 < step <= max_gap, "no usable overlap or invalid sampling interval")
    times = np.round(lo + np.arange(int(np.floor((hi-lo + EPS/2)/step))+1)*step, 9)
    times = times[(times >= lo) & (times <= hi)]
    e, valid_e = interpolate(est, times, max_gap)
    g, valid_g = interpolate(gt, times, max_gap)
    keep = valid_e & valid_g
    base.check(keep.sum() >= 2, "insufficient synchronized support")
    return times[keep], e[keep], g[keep], len(times) - int(keep.sum())


def rotation(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


def alignment(est, gt, method):
    """Return R, t for column-vector transformation p_world = R p_map + t."""
    x, y = est[:, :2], gt[:, :2]
    if method == "initial":
        r = rotation(gt[0, 2] - est[0, 2])
        return r, y[0] - r @ x[0]
    base.check(method == "whole", "unknown alignment method")
    a, b = x - x.mean(axis=0), y - y.mean(axis=0)
    spread = np.linalg.norm(a) * np.linalg.norm(b)
    base.check(min(np.linalg.norm(a), np.linalg.norm(b)) > 1e-8 * np.sqrt(len(x)),
               "degenerate positional spread")
    u, singular, vt = np.linalg.svd(a.T @ b)
    sign = np.sign(np.linalg.det(vt.T @ u.T))
    # In 2D a line can fix a proper rotation. An isotropic mirror cannot.
    base.check(singular[0] + sign * singular[1] > 1e-8 * spread,
               "degenerate rotation fit")
    r = vt.T @ np.diag([1, sign]) @ u.T
    return r, y.mean(axis=0) - r @ x.mean(axis=0)


def transform(poses, r, t):
    return np.column_stack((poses[:, :2] @ r.T + t,
                            wrap(poses[:, 2] + np.arctan2(r[1, 0], r[0, 0]))))


def matrices(poses):
    m = np.zeros((len(poses), 3, 3))
    c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
    m[:, 0, 0], m[:, 0, 1] = c, -s
    m[:, 1, 0], m[:, 1, 1] = s, c
    m[:, :2, 2], m[:, 2, 2] = poses[:, :2], 1
    return m


def inverse(m):
    inv = m.copy()
    inv[:, :2, :2] = m[:, :2, :2].transpose(0, 2, 1)
    inv[:, :2, 2:] = -inv[:, :2, :2] @ m[:, :2, 2:]
    return inv


def rpe(times, est, gt, seconds, step=STEP):
    """Attach each error to the later sample. Never bridge missing grid ticks."""
    n = round(seconds / step)
    base.check(n > 0 and abs(n*step-seconds) < EPS, "lag must be a multiple of step")
    ends = np.flatnonzero(abs(times[n:] - times[:-n] - seconds) < EPS) + n

    def relative(poses):
        m = matrices(poses)
        return inverse(m[ends-n]) @ m[ends]

    error = inverse(relative(gt)) @ relative(est)
    translation = np.linalg.norm(error[:, :2, 2], axis=1)
    angle = np.abs(np.degrees(np.arctan2(error[:, 1, 0], error[:, 0, 0])))
    return ends, translation, angle


def rmse(values):
    return np.sqrt(np.mean(values**2))


def absolute_errors(aligned, gt):
    pos = np.linalg.norm(aligned[:, :2] - gt[:, :2], axis=1)
    yaw = np.abs(np.degrees(wrap(aligned[:, 2] - gt[:, 2])))
    metrics = dict(ate_rmse_m=rmse(pos), ate_mean_m=pos.mean(), ate_median_m=np.median(pos),
                   ate_std_m=pos.std(ddof=1), ate_max_m=pos.max(), ate_p95_m=np.percentile(pos, 95),
                   ate_final_m=pos[-1], yaw_rmse_deg=rmse(yaw), yaw_mae_deg=yaw.mean(),
                   yaw_max_deg=yaw.max())
    return pos, yaw, metrics


def read_pose(path, start, end, notes, prefix, summary):
    data = base.read_numeric(path, base.POSE, start, end, notes)
    with path.open() as stream:
        total = sum(bool(line.strip()) for line in stream) - 1
    t = data[:, 0]
    summary.update({prefix + "_raw": total, prefix + "_in_window": len(data),
                    prefix + "_outside": total-len(data), prefix + "_hz": (len(t)-1)/np.ptp(t),
                    prefix + "_max_gap_s": np.diff(t).max()})
    return np.column_stack((data[:, :3], yaw_xyzw(data[:, 4:])))


def pose_columns(prefix, poses):
    return {prefix + "_" + name: column for name, column in zip(("x_m", "y_m", "yaw_rad"), poses.T)}


def trial(name):
    folder = base.ROOT / name
    cfg = yaml.safe_load((folder / "config.yaml").read_text())["exploration"]
    identity = dict(policy=cfg["policy"], seed=cfg["policy_seed"], run_dir=name)
    base.check(name.startswith(f"runs/house_{cfg['policy']}_seed{cfg['policy_seed']}_trial"),
               f"manifest/config mismatch: {name}")
    nav, _ = base.decisions(folder / "decisions.csv")
    start, end = nav["start_s"], nav["end_s"]
    summary = dict(**identity, start_s=start, end_s=end, duration_s=end-start,
                   termination_reason=nav["termination_reason"])
    notes = []
    est = read_pose(folder / "estimated_trajectory.csv", start, end, notes, "est", summary)
    gt = read_pose(folder / "ground_truth.csv", start, end, notes, "gt", summary)
    times, e, g, rejected = synchronize(est, gt)
    elapsed = times - start
    summary.update(gt_distance_m=base.distance(gt)[-1], overlap_start_s=max(est[0, 0], gt[0, 0]),
                   overlap_end_s=min(est[-1, 0], gt[-1, 0]), first_sync_s=times[0], last_sync_s=times[-1],
                   sync_count=len(times), rejected_ticks=rejected, sync_coverage=len(times)/(len(times)+rejected),
                   span_fraction=np.ptp(times)/(end-start))
    shared = dict(stamp_sec=times, elapsed_s=elapsed)
    synced = dict(**shared, **pose_columns("est", e), **pose_columns("gt", g))
    errors = shared.copy()
    for method in ("initial", "whole"):
        r, t = alignment(e, g, method)
        aligned = transform(e, r, t)
        synced.update(pose_columns(method, aligned))
        pos, yaw, metrics = absolute_errors(aligned, g)
        metrics.update(rotation_deg=np.degrees(np.arctan2(r[1, 0], r[0, 0])),
                       tx_m=t[0], ty_m=t[1], peak_elapsed_s=elapsed[pos.argmax()])
        summary.update({method + "_" + k: v for k, v in metrics.items()})
        errors[method + "_ate_m"] = pos
        errors[method + "_abs_yaw_deg"] = yaw

    for lag in (1, 5):
        ends, pos, angle = rpe(times, e, g, lag)
        prefix = f"rpe_{lag}s_"
        summary[prefix + "pairs"] = len(ends)
        for key, func, values in (("rmse_m", rmse, pos), ("mean_m", np.mean, pos),
                                  ("median_m", np.median, pos), ("max_m", np.max, pos),
                                  ("rmse_deg", rmse, angle), ("mae_deg", np.mean, angle)):
            summary[prefix + key] = func(values) if len(ends) else None
        for key, values in (("translation_m", pos), ("abs_rotation_deg", angle)):
            column = np.full(len(times), None)
            column[ends] = values
            errors[prefix + key] = column

    # Compare simultaneous steps, retaining every correction in all error metrics.
    valid = np.diff(times) < STEP + EPS
    for label, poses in (("est", e), ("gt", g)):
        xy = np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1)
        angle = abs(np.degrees(wrap(np.diff(poses[:, 2]))))
        for unit, values, limit in (("m", xy, 0.10), ("deg", angle, 10)):
            errors[label + "_step_" + unit] = np.r_[None, np.where(valid, values, None)]
            summary[label + "_large_steps_" + unit] = int(np.sum(valid & (values > limit)))
            summary[label + "_max_step_" + unit] = values[valid].max() if valid.any() else None
    return summary, synced, errors, notes


def policy_rows(summaries):
    for policy in base.POLICIES:
        group = [row for row in summaries if row["policy"] == policy]
        base.check(sorted(r["seed"] for r in group) == [42, 43, 44], "invalid trial set")
        for metric in group[0]:
            if metric in {"policy", "run_dir", "seed", "termination_reason"}:
                continue
            result = base.stats([r[metric] for r in group])
            yield dict(policy=policy, metric=metric, n=result["n"], mean=result["mean"],
                       std=result["std"])


def long_rows(trials, index):
    for trial_data in trials:
        row, columns = trial_data[0], trial_data[index]
        identity = {k: row[k] for k in ("policy", "seed", "run_dir")}
        for values in zip(*columns.values(), strict=True):
            yield {**identity, **dict(zip(columns, values))}


def validation(trials):
    lines = [
        "# Trajectory validation",
        "",
        f"Grid {STEP} s, maximum interpolation gap {MAX_GAP} s. All times are simulation seconds.",
        "Raw counts include the entire CSV. Window counts exclude startup and post-termination.",
        "Coverage is accepted ticks / proposed overlap ticks. The summary also reports the",
        "fraction of the experiment spanned by the first and last synchronized samples.",
        "",
        "| Policy | Seed | Est raw / window | GT raw / window | GT Hz | Max gaps E / G (ms) | Overlap (absolute s) | Sync | Rejected | Coverage |",
        "|---|---:|---:|---:|---:|---:|---|---:|---:|---:|",
    ]
    notes, jumps, errors = [], [], []
    for r, _, data, warnings in trials:
        label = f"{r['policy']} {r['seed']}"
        lines.append(f"| {r['policy']} | {r['seed']} | {r['est_raw']} / {r['est_in_window']} | "
                     f"{r['gt_raw']} / {r['gt_in_window']} | {r['gt_hz']:.2f} | "
                     f"{1000*r['est_max_gap_s']:.1f} / {1000*r['gt_max_gap_s']:.1f} | "
                     f"{r['overlap_start_s']:.3f}–{r['overlap_end_s']:.3f} | {r['sync_count']} | "
                     f"{r['rejected_ticks']} | {r['sync_coverage']:.3%} |")
        notes.extend(f"- {label} — {w}" for w in warnings)
        for i, step in enumerate(data["est_step_m"]):
            if step is not None and step > 0.5:
                jumps.append(f"| {label} | {data['elapsed_s'][i]:.2f} | {step:.5f} | "
                             f"{data['gt_step_m'][i]:.5f} | {data['initial_ate_m'][i-1]:.4f} | "
                             f"{data['initial_ate_m'][i]:.4f} |")
        yaw = data["initial_abs_yaw_deg"]
        errors.append(f"| {label} | {r['initial_ate_rmse_m']:.4f} | {r['whole_ate_rmse_m']:.4f} | "
                      f"{r['initial_ate_max_m']:.4f} | {r['initial_peak_elapsed_s']:.2f} | "
                      f"{yaw.max():.2f} | {data['elapsed_s'][yaw.argmax()]:.2f} | "
                      f"{(yaw > 30).sum()} | {r['est_max_step_deg']:.2f} | {r['gt_max_step_deg']:.2f} |")
    lines += ["", "## Input notes", "", *(notes or ["No input warnings."]), "",
              "## Estimated steps above 0.5 m", "",
              "Steps use adjacent supported ticks. Position errors here use initial alignment.",
              "These comparisons flag changes in the estimate, without identifying a cause.", "",
              "| Trial | Elapsed end s | Est step m | GT step m | Error before m | Error after m |",
              "|---|---:|---:|---:|---:|---:|", *jumps, "",
              "## Peak and sustained discrepancies", "",
              "RMSE columns are positional ATE in meters. Peak errors use initial alignment.",
              "Yaw counts use wrapped absolute errors. Step maxima compare adjacent poses in each stream.",
              "Large corrections and yaw errors remain included. No pose is removed based on error.", "",
              "| Trial | Initial RMSE | Whole RMSE | Peak m | At s | Peak yaw ° | At s | Ticks over 30° | Max est step ° | Max GT step ° |",
              "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|", *errors, "",
              "See the [trajectory methodology](../README.md#part-2--trajectory-accuracy) for frame, "
              "sampling and alignment limitations."]
    return "\n".join(lines) + "\n"


def main():
    names = yaml.safe_load((base.HERE / "benchmark_manifest.yaml").read_text())["runs"]
    base.check(len(names) == len(set(names)) == 12, "expected 12 unique formal runs")
    trials = []
    for name in names:
        try:
            trials.append(trial(name))
        except (ValueError, KeyError, OSError) as exc:
            raise ValueError(f"{name}: {exc}") from exc
    summaries = [t[0] for t in trials]
    policies = list(policy_rows(summaries))
    base.RESULTS.mkdir(exist_ok=True)
    base.write_csv("trajectory_trial_summary.csv", summaries)
    base.write_csv("trajectory_policy_summary.csv", policies)
    base.write_csv("synchronized_trajectories.csv", list(long_rows(trials, 1)))
    base.write_csv("trajectory_error_timeseries.csv", list(long_rows(trials, 2)))
    (base.RESULTS / "trajectory_validation_report.md").write_text(validation(trials))
    print(f"{len(trials)} trials, {sum(r['sync_count'] for r in summaries)} synchronized poses, "
          f"{sum(r['rejected_ticks'] for r in summaries)} rejected ticks")


if __name__ == "__main__":
    main()
