"""Offline analysis of the explicitly selected house experiments."""

from collections import Counter
import csv
from pathlib import Path
import re

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
RESULTS = HERE / "results"
POSE = "stamp_sec,x,y,z,qx,qy,qz,qw"
METRICS = "stamp_sec,observed_area_m2,known_cells,distance_traveled_m"
DECISIONS = "stamp_sec,event,goal_x,goal_y,goal_yaw,latency_ms,outcome,duration_sec,termination_reason"
POLICIES = ("random_walk", "random_frontier", "nearest_frontier", "info_gain")
SERIES = ("observed_area_m2", "net_area_m2", "gt_distance_m")


def check(condition, message):
    if not condition:
        raise ValueError(message)


def ratio(a, b):
    return a / b if b else None


def stats(values):
    x = np.array([v for v in values if v is not None])
    return dict(n=len(x), mean=x.mean() if len(x) else None,
                std=x.std(ddof=1) if len(x) > 1 else None,
                min=x.min() if len(x) else None, max=x.max() if len(x) else None)


def bag_check(folder):
    meta = yaml.safe_load((folder / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    paths = meta["relative_file_paths"]
    count = meta["message_count"]
    check(meta["storage_identifier"] == "mcap" and count > 0 and
          meta["duration"]["nanoseconds"] > 0 and meta["starting_time"]["nanoseconds_since_epoch"] > 0,
          "invalid bag metadata")
    check(paths and len(set(paths)) == len(paths) and paths == [f["path"] for f in meta["files"]],
          "inconsistent bag paths")
    for group in ("files", "topics_with_message_count"):
        check(sum(f["message_count"] for f in meta[group]) == count, "bag count mismatch")
    for name in paths:
        check(Path(name).name == name and name.endswith(".mcap"), "invalid bag filename")
        with (folder / name).open("rb") as f:
            magic = b"\x89MCAP0\r\n"
            check(f.read(8) == magic, "bad MCAP header")
            f.seek(-8, 2)
            check(f.read() == magic, "bad MCAP trailer")
    return count


def read_numeric(path, schema, start, end, notes, resolution=None):
    with path.open() as f:
        check(f.readline().strip() == schema, f"{path.name} header")
        data = np.loadtxt(f, delimiter=",", comments=None, ndmin=2)
    check(len(data) and data.shape[1] == len(schema.split(",")) and np.isfinite(data).all(),
          f"{path.name} invalid shape or nonfinite values")
    t = data[:, 0]
    check(t[0] >= 0 and np.all(np.diff(t) >= 0), f"{path.name} clock reversal")
    if schema == METRICS:
        check(resolution is not None and np.isfinite(resolution) and resolution > 0,
              "invalid map resolution")
        check(np.all(data >= 0) and np.all(data[:, 2] == np.floor(data[:, 2])) and
              np.allclose(data[:, 1], data[:, 2] * resolution**2, atol=0.000051, rtol=0)
              and np.all(np.diff(data[:, 3]) >= 0), "inconsistent metrics")
    else:
        check(np.allclose(np.linalg.norm(data[:, 4:], axis=1), 1, atol=0.001),
              f"{path.name} invalid quaternion")
    duplicates = t[1:][np.diff(t) == 0]
    if len(duplicates):
        check(not np.any((duplicates >= start) & (duplicates <= end)),
              f"{path.name} repeated in-window timestamp")
        notes.append(f"{path.name} has {len(duplicates)} repeated timestamps outside the window "
                     f"({duplicates.min():.3f}–{duplicates.max():.3f} s)")
    window = data[(t >= start) & (t <= end)]
    check(len(window) >= 2, f"{path.name} lacks in-window samples")
    gap = max(np.diff(np.r_[start, window[:, 0], end]))
    limit = 1.1 if schema == METRICS else 0.25
    if gap > limit:
        notes.append(f"{path.name} maximum gap {gap:.3f} s")
    return window


def decisions(path):
    with path.open(newline="") as f:
        reader = csv.DictReader(f, strict=True)
        check(reader.fieldnames == DECISIONS.split(","), "decisions header")
        rows = list(reader)
    fields = {
        "exploration_started": set(),
        "terminated": {"termination_reason"},
        "goal_selected": {"goal_x", "goal_y", "goal_yaw", "latency_ms"},
        "nav_outcome": {"goal_x", "goal_y", "goal_yaw", "outcome", "duration_sec"},
    }
    for row in rows:
        check(None not in row and None not in row.values(), "malformed decision row")
        populated = {k for k, v in row.items() if v.strip()} - {"stamp_sec", "event"}
        check(populated == fields.get(row["event"]), "missing or unexpected decision fields")
        for key in ("stamp_sec", "goal_x", "goal_y", "goal_yaw", "latency_ms", "duration_sec"):
            if row[key] or key == "stamp_sec":
                row[key] = float(row[key])
                check(np.isfinite(row[key]), f"nonfinite {key}")
    return events(rows)


def events(rows):
    check(rows and rows[0]["event"] == "exploration_started", "missing start")
    start = rows[0]["stamp_sec"]
    check(start >= 0 and all(a["stamp_sec"] <= b["stamp_sec"] for a, b in zip(rows, rows[1:])),
          "invalid decision chronology")
    ends = [r for r in rows if r["event"] == "terminated"]
    check(ends and ends[0]["termination_reason"], "missing termination")
    end, reason = ends[0]["stamp_sec"], ends[0]["termination_reason"]
    check(end > start and all(r == ends[0] for r in ends), "conflicting termination")
    check(reason in {"time_budget_reached", "goal_limit_reached", "no_frontiers_remaining",
                     "no_goals_remaining"}, f"incomplete or unknown termination {reason}")
    pending = None
    goals, latency = set(), []
    counts = Counter()
    for row in rows[1:]:
        event, t = row["event"], row["stamp_sec"]
        if event == "terminated":
            continue
        check(t <= end and event in {"goal_selected", "nav_outcome"}, "unexpected decision")
        pose = tuple(row[k] for k in ("goal_x", "goal_y", "goal_yaw"))
        check("" not in pose, "missing goal pose")
        if event == "goal_selected":
            check(pending is None and row["latency_ms"] >= 0, "unresolved goal or invalid latency")
            pending = (pose, t)
            goals.add(pose[:2])
            latency.append(row["latency_ms"])
        else:
            check(pending and pose == pending[0] and row["outcome"], "unmatched navigation outcome")
            check(row["duration_sec"] >= 0 and abs(t - pending[1] - row["duration_sec"]) < 0.000051,
                  "inconsistent navigation duration")
            outcome = row["outcome"]
            check(outcome != "budget_cancel", "reserved outcome label")
            if outcome == "canceled" and reason == "time_budget_reached" and t == end:
                outcome = "budget_cancel"
            counts[outcome] += 1
            pending = None
    check(pending is None, "missing navigation outcome")
    resolved = len(latency) - counts["budget_cancel"]
    other = {k: v for k, v in counts.items() if k not in {"succeeded", "timeout", "aborted", "budget_cancel"}}
    result = dict(start_s=start, end_s=end, duration_s=end-start, termination_reason=reason,
                  selected=len(latency), succeeded=counts["succeeded"], timed_out=counts["timeout"],
                  aborted=counts["aborted"], budget_canceled=counts["budget_cancel"],
                  other_outcomes=sum(other.values()), other_details=" ".join(f"{k}={v}" for k,v in other.items()),
                  unique_xy=len(goals), resolved=resolved, success_rate=ratio(counts["succeeded"], resolved))
    for key, value in stats(latency).items():
        if key != "n":
            result[f"latency_{key}_ms"] = value
    result["latency_median_ms"] = np.median(latency) if latency else None
    return result, len(ends)-1


def distance(poses):
    return np.r_[0., np.cumsum(np.hypot(np.diff(poses[:, 1]), np.diff(poses[:, 2])))]


def resample(metrics, poses, start, end, budget):
    elapsed = np.arange(budget + 1)
    carried = start + elapsed > end
    times = np.minimum(start + elapsed, end)
    # Use absolute simulation times to keep exact matches at whole-second boundaries.
    indices = np.maximum(np.searchsorted(metrics[:, 0], times, side="right") - 1, 0)
    area = metrics[indices, 1]
    travel = np.interp(times, poses[:, 0], distance(poses))
    return dict(elapsed_s=elapsed, observed_area_m2=area, net_area_m2=area-area[0],
                gt_distance_m=travel, carried_forward=carried,
                exact_metric_sample=(metrics[indices, 0] == times) & ~carried)


def trial(name, manifest):
    match = re.fullmatch(r"runs/house_([a-z_]+)_seed(42|43|44)_trial\d+", name)
    check(match and match[1] in POLICIES, "unexpected run name")
    policy, seed = match[1], int(match[2])
    folder = ROOT / name
    config = yaml.safe_load((folder / "config.yaml").read_text())
    expected = dict(manifest["exploration"], policy=policy, policy_seed=seed)
    check(config["world"] == manifest["world"] and config["initial_pose"] == manifest["initial_pose"]
          and all(config["exploration"][k] == v for k, v in expected.items()), "config mismatch")
    budget = expected["experiment_duration_sec"]
    messages = bag_check(folder / "bag")
    nav, duplicates = decisions(folder / "decisions.csv")
    start, end, duration = nav["start_s"], nav["end_s"], nav["duration_s"]
    notes = []
    if duration > budget + 3.2 or (nav["termination_reason"] == "time_budget_reached"
                                    and duration < budget - 1e-6):
        notes.append("duration inconsistent with configured budget and cancellation allowance")
    m = read_numeric(folder / "metrics.csv", METRICS, start, end, notes, manifest["map_resolution"])
    g = read_numeric(folder / "ground_truth.csv", POSE, start, end, notes)
    read_numeric(folder / "estimated_trajectory.csv", POSE, start, end, notes)
    gt = distance(g)
    logged = m[-1, 3] - m[0, 3]
    net = m[-1, 1] - m[0, 1]
    matched = np.diff(np.interp(m[[0, -1], 0], g[:, 0], gt))[0]
    if np.any(np.diff(gt) >= 2):
        notes.append("ground-truth step >= 2 m retained")
    info = dict(policy=policy, seed=seed, run_dir=name)
    summary = dict(**info, **nav, initial_area_m2=m[0, 1], final_area_m2=m[-1, 1],
                   net_area_m2=net, max_area_m2=m[:, 1].max(), initial_known_cells=int(m[0, 2]),
                   final_known_cells=int(m[-1, 2]), gt_distance_m=gt[-1], logged_distance_m=logged,
                   gt_minus_logged_m=gt[-1]-logged, efficiency_m2_per_m=ratio(net, gt[-1]),
                   active_rate_m2_s=ratio(net, duration), fixed_rate_m2_s=ratio(net, budget))
    audit = (f"| {policy} | {seed} | {duration:.3f} | {nav['termination_reason']} | {duplicates} | "
             f"{messages} | {m[0,0]-start:.3f} | {end-m[-1,0]:.3f} | {gt[-1]-logged:+.5f} | "
             f"{matched-logged:+.5f} | {np.sum(np.diff(m[:,1]) < 0)} | {' / '.join(notes) or 'OK'} |")
    return summary, resample(m, g, start, end, budget), audit


def write_csv(filename, rows):
    with (RESULTS / filename).open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: f"{v:.12g}" if isinstance(v, float) else v for k,v in row.items()})


def aggregate(trials):
    for policy in POLICIES:
        group = [s for s, _, _ in trials if s["policy"] == policy]
        pooled = ratio(sum(r["succeeded"] for r in group), sum(r["resolved"] for r in group))
        for key in group[0]:
            if key not in {"policy", "seed", "run_dir", "termination_reason", "other_details"}:
                yield dict(policy=policy, trials=len(group), metric=key,
                           **stats([r[key] for r in group]),
                           pooled_success_rate=pooled if key == "success_rate" else None)


def curves(trials):
    for policy in POLICIES:
        series = [s for r, s, _ in trials if r["policy"] == policy]
        for i in series[0]["elapsed_s"]:
            row = dict(policy=policy, elapsed_s=i, trials=len(series),
                       carried_trials=sum(int(s["carried_forward"][i]) for s in series))
            for key in SERIES:
                values = [s[key][i] for s in series]
                row[key + "_mean"] = np.mean(values)
                row[key + "_std"] = np.std(values, ddof=1)
            yield row


def main():
    manifest = yaml.safe_load((HERE / "benchmark_manifest.yaml").read_text())
    trials, errors = [], []
    for name in manifest["runs"]:
        try:
            trials.append(trial(name, manifest))
        except (OSError, ValueError, TypeError, KeyError, csv.Error, yaml.YAMLError) as exc:
            errors.append(f"{name} — {exc}")
    RESULTS.mkdir(exist_ok=True)
    report = RESULTS / "validation_report.md"
    if len(trials) != 12 or len({(r["policy"], r["seed"]) for r, _, _ in trials}) != 12:
        errors.append("Expected one valid run per policy and seed")
    if errors:
        report.write_text("# Validation failed\n\nCSV outputs were not refreshed.\n\n- " + "\n- ".join(errors))
        raise SystemExit("\n".join(errors))
    write_csv("trial_summary.csv", [r for r, _, _ in trials])
    write_csv("policy_summary.csv", list(aggregate(trials)))
    rows = [dict(policy=r["policy"], seed=r["seed"], run_dir=r["run_dir"],
                 **{k: values[i] for k, values in s.items()})
            for r, s, _ in trials for i in s["elapsed_s"]]
    write_csv("timeseries_per_trial.csv", rows)
    write_csv("timeseries_per_policy.csv", list(curves(trials)))
    summaries = [r for r, _, _ in trials]
    report.write_text(f"""# Validation of 12 formal house trials

All configurations matched the manifest. All four CSV schemas, event pairs, pose streams,
bag metadata counts and MCAP signatures passed structural checks. No bag messages were decoded.
There were {sum(r['selected'] for r in summaries)} paired attempts, including
{sum(r['budget_canceled'] for r in summaries)} cancellations at budget termination.
{sum(r['duration_s'] < 300 for r in summaries)} trials ended before 300 s. Exact duplicate
termination rows were collapsed in memory. The original data is unchanged.

| Policy | Seed | Duration s | End reason | Extra ends | Bag messages | First metric lag s | Last metric lag s | GT − logged m | Matched Δ m | Area drops | Notes |
|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
""" + "\n".join(audit for _, _, audit in trials) + """

## Distance reconciliation

GT − logged compares the full in-window planar trajectory with the change between
first and last in-window metrics. Matched Δ restricts the same trajectory to those metric
timestamps by linear interpolation of cumulative length, clamped to available samples.
The change between columns measures the contribution of unmatched observation times.
The residual can include asynchronous sampling, four-decimal logging, and the ground-truth
publisher's 0.0001 m motion deadband and 2 m jump rejection. No correction was imposed.
Area drops are counts of negative consecutive changes, all retained. See the [method](../README.md).
""")
    print(f"Validated {len(trials)} trials and wrote {len(rows)} trial time points to {RESULTS}")


if __name__ == "__main__":
    main()
