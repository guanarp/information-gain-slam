"""Extract formal /map snapshots from MCAP and diagnose changes in map coordinates."""

from collections import defaultdict
import csv
from dataclasses import dataclass

import numpy as np
import yaml

if __package__:
    from . import analyze_benchmarks as base, analyze_trajectories as traj
else:
    import analyze_benchmarks as base
    import analyze_trajectories as traj

OUT = base.RESULTS
MAPS = OUT / "maps"
IMAGES = MAPS / "diagnostic_images"
EXTRACT = MAPS / "extracted_maps"
NS = 1_000_000_000


@dataclass
class Grid:
    data: np.ndarray
    origin: np.ndarray
    resolution: float
    stamp_ns: int
    storage_ns: int
    clock_ns: int
    load_ns: int = 0
    frame: str = "map"

    @property
    def stamp(self):
        return self.stamp_ns / NS

    @property
    def clock(self):
        return self.clock_ns / NS

    @property
    def yaw(self):
        return traj.yaw_xyzw(self.origin[3:])

    def to_map(self, cr):
        """Continuous grid corner coordinates (column, row) to map XY."""
        return np.asarray(cr) * self.resolution @ traj.rotation(self.yaw).T + self.origin[:2]

    def cells(self, xy):
        local = (np.asarray(xy) - self.origin[:2]) @ traj.rotation(self.yaw)
        return np.floor(local / self.resolution).astype(int)

    def counts(self):
        a = self.data
        known = int(np.count_nonzero(a >= 0))
        free = int(np.count_nonzero(a == 0))
        occupied = int(np.count_nonzero(a == 100))
        return dict(unknown_cells=a.size-known, known_cells=known, free_cells=free,
                    occupied_cells=occupied, intermediate_cells=known-free-occupied,
                    known_m2=known*self.resolution**2, free_m2=free*self.resolution**2,
                    occupied_m2=occupied*self.resolution**2)


def ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def decode(msg, storage_ns, clock_ns):
    info = msg.info
    p, q = info.origin.position, info.origin.orientation
    origin = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    data = np.asarray(msg.data)
    base.check(msg.header.frame_id == "map" and np.isfinite(origin).all() and
               abs(np.linalg.norm(origin[3:])-1) < 1e-5 and np.allclose(origin[3:5], 0) and
               np.isfinite(info.resolution) and info.resolution > 0 and
               len(data) == info.width*info.height > 0 and data.min() >= -1 and data.max() <= 100,
               "invalid planar OccupancyGrid")
    return Grid(data.astype(np.int8).reshape(info.height, info.width), origin, info.resolution,
                ns(msg.header.stamp), storage_ns, clock_ns, ns(info.map_load_time), msg.header.frame_id)


def read_bag(folder):
    import rosbag2_py as bag
    from nav_msgs.msg import OccupancyGrid
    from rosgraph_msgs.msg import Clock
    from rclpy.serialization import deserialize_message

    meta = yaml.safe_load((folder / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    expected = {x["topic_metadata"]["name"]: x["message_count"] for x in meta["topics_with_message_count"]}
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(folder), storage_id="mcap"), bag.ConverterOptions("", ""))
    reader.set_filter(bag.StorageFilter(topics=["/clock", "/map"]))
    latest = None
    grids, clocks = [], 0
    while reader.has_next():
        topic, payload, storage = reader.read_next()
        if topic == "/clock":
            # Only the latest clock preceding each map in storage order is needed.
            latest = payload
            clocks += 1
        else:
            clock = ns(deserialize_message(latest, Clock).clock) if latest else -1
            grids.append(decode(deserialize_message(payload, OccupancyGrid), storage, clock))
    base.check(len(grids) == expected["/map"] and clocks == expected["/clock"] and clocks > 0,
               "topic counts differ from metadata")
    return grids


def window(grids, start, end):
    # Bound both the header and the last observed simulation clock at receipt.
    return [m for m in grids if start <= m.stamp <= end and start <= m.clock <= end]


def select(grids, start, end):
    valid = window(grids, start, end)
    base.check(bool(valid), "no clock-supported maps inside exploration")
    base.check(all(a.stamp <= b.stamp and a.clock <= b.clock for a,b in zip(valid,valid[1:])),
               "clock or map header reversal")
    yield "first", start, valid[0]
    for delta in range(30, int(np.ceil(end-start)), 30):
        requested = round(start+delta, 9)
        if requested < end and delta < 300:
            m = min(valid, key=lambda x: abs(x.stamp-requested))
            if abs(m.stamp-requested) <= 2:
                yield f"t{delta:03d}", requested, m
    yield "final", end, valid[-1]


def bracket(valid, event):
    before = [m for m in valid if max(m.stamp, m.clock) < event]
    after = [m for m in valid if min(m.stamp, m.clock) > event]
    return (before[-1] if before else None, after[0] if after else None)


def world_to_map(poses, alignment):
    angle = np.radians(float(alignment["initial_rotation_deg"]))
    shift = np.array([float(alignment[k]) for k in ("initial_tx_m", "initial_ty_m")])
    r = traj.rotation(-angle)
    return traj.transform(poses, r, -r @ shift)


def snapshot(m, key, target, start, metrics, identity):
    name = f"{identity['policy']}_{identity['seed']}_{key}.npz"
    h,w = m.data.shape
    np.savez_compressed(EXTRACT / name, **vars(m), width=w, height=h)
    near = metrics[np.argmin(abs(metrics[:,0]-m.stamp))]
    counts = m.counts()
    fields = dict(zip(("origin_x","origin_y","origin_z","qx","qy","qz","qw"), m.origin))
    return dict(**identity, snapshot=key, file="maps/extracted_maps/"+name, requested_s=target,
                stamp_s=m.stamp, elapsed_s=m.stamp-start, offset_s=m.stamp-target,
                clock_s=m.clock, clock_minus_header_s=m.clock-m.stamp, storage_ns=m.storage_ns,
                frame=m.frame, width=w, height=h, resolution_m=m.resolution, **fields, **counts,
                metric_stamp_s=near[0], metric_minus_header_s=near[0]-m.stamp,
                metric_known_cells=int(near[2]), metric_area_m2=near[1],
                delta_cells=counts["known_cells"]-int(near[2]), delta_m2=counts["known_m2"]-near[1])


def categories(grid):
    # Color order: unknown, free, occupied, intermediate.
    return np.select([grid == -1, grid == 0, grid == 100], [0,1,2], default=3)


def compare(before, after):
    """Query after at before's cell centers. Outside cells are not comparable."""
    rows, cols = np.indices(before.data.shape)
    xy = before.to_map(np.stack((cols, rows), axis=-1)+0.5)
    col, row = after.cells(xy).transpose(2,0,1)
    inside = (row >= 0) & (col >= 0) & (row < after.data.shape[0]) & (col < after.data.shape[1])
    a = before.data[inside]
    b = after.data[row[inside], col[inside]]
    return dict(overlapping_centers=int(inside.sum()), lost_known=int(((a >= 0) & (b < 0)).sum()),
                gained_known=int(((a < 0) & (b >= 0)).sum()),
                occupied_to_free=int(((a == 100) & (b == 0)).sum()),
                free_to_occupied=int(((a == 0) & (b == 100)).sum()))


def grouped(file):
    groups = defaultdict(list)
    with (OUT / file).open() as stream:
        for row in csv.DictReader(stream):
            groups[row["run_dir"]].append(row)
    return groups


def series(rows, keys):
    return np.array([[float(r[k]) if r[k] else np.nan for k in keys.split()] for r in rows])


def plot_maps(items, identity, start, times, est, truth, tag, event=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    from matplotlib.transforms import Affine2D

    colors = ["#c4ced7", "#faf9f4", "#162839", "#d5a448"]
    labels = ["Unknown", "Free", "Occupied", "Intermediate"]
    paths = [(est, "#0068bc", "SLAM estimate", "-"), (truth, "#d3411b", "GT (initial alignment)", "--")]
    fig, axes = plt.subplots(1, len(items), figsize=(13 if len(items)>1 else 9, 7),
                             squeeze=False, sharex=True, sharey=True)
    title = f"{identity['policy'].replace('_',' ').title()}   /   Seed {identity['seed']}"
    if event is not None:
        title += f"   /   {tag.replace('_',' ')} at +{event-start:.2f} s"
    if event is not None and len(items) == 1:
        title += "  (no in-window after map)"
    fig.suptitle(title, fontsize=16, weight="bold", y=.97)
    bounds = []
    for ax, (label, m) in zip(axes[0], items):
        h, w = m.data.shape
        bounds.append(m.to_map([[0,0],[0,h],[w,0],[w,h]]))
        trans = Affine2D().scale(m.resolution).rotate(m.yaw).translate(*m.origin[:2])
        ax.imshow(categories(m.data), origin="lower", extent=(0,w,0,h), cmap=ListedColormap(colors),
                  vmin=0, vmax=3, interpolation="nearest", transform=trans+ax.transData)
        mask = (times <= m.stamp)
        if event is not None:
            mask &= times >= event-10
        for poses, color, _, style in paths:
            xy = poses[mask,:2]
            if len(xy):
                bounds.append(xy)
                ax.plot(*xy.T, color=color, lw=1.3, ls=style, alpha=.88)
                ax.scatter(*xy[-1], color=color, s=36, edgecolor="white", zorder=5)
        ax.set_facecolor("#edf1f5")
        ax.set_aspect("equal")
        ax.set_xlabel("Map x (m)")
        ax.set_title(f"{label}    ·    t = {m.stamp:.3f} s    (+{m.stamp-start:.3f} s)\n"
                     f"{m.counts()['known_m2']:.4f} m² known    ·    {w} × {h} cells", fontsize=11)
    all_xy = np.vstack(bounds)
    axes[0,0].set_xlim(all_xy[:,0].min()-.25, all_xy[:,0].max()+.25)
    axes[0,0].set_ylim(all_xy[:,1].min()-.25, all_xy[:,1].max()+.25)
    axes[0,0].set_ylabel("Map y (m)")
    handles = [Patch(color=c, label=l) for c,l in zip(colors[:3],labels)]
    if any(m.counts()["intermediate_cells"] for _,m in items):
        handles.append(Patch(color=colors[3], label=labels[3]))
    handles += [Line2D([],[],color=c,ls=s,label=l) for _,c,l,s in paths]
    fig.legend(handles=handles, ncol=len(handles), loc="lower center", frameon=False, fontsize=9)
    fig.subplots_adjust(left=.09,right=.975,top=.82,bottom=.16,wspace=.10)
    fig.savefig(IMAGES / f"{identity['policy']}_{identity['seed']}_{tag}.png", dpi=145)
    plt.close(fig)


def events(policy, seed, errors):
    # Use actual Part 2 extrema, not approximate times or expected errors.
    if seed == 44 and policy in ("random_frontier", "nearest_frontier"):
        for n,i in enumerate(np.flatnonzero(errors[:,3] > .5), 1):
            yield f"position_jump_{n}", i
    if policy == "info_gain" and seed in (43,44):
        yield "peak_yaw", np.argmax(errors[:,2])


def pose_record(index, times, est, truth, errors, prefix):
    fields = dict(pose_s=times[index], ate_m=errors[index,1], abs_yaw_deg=errors[index,2],
                  est_step_m=errors[index,3])
    for label, poses in (("est",est), ("gt_in_map",truth)):
        for k,v in zip(("x_m","y_m","yaw_rad"),poses[index]):
            fields[label+"_"+k] = v
    return {prefix+"_"+k:v for k,v in fields.items()}


def analyze(name, poses, error_rows, align):
    folder = base.ROOT/name
    nav, _ = base.decisions(folder / "decisions.csv")
    start,end = nav["start_s"],nav["end_s"]
    base.check(start == float(align["start_s"]) and end == float(align["end_s"]), "interval mismatch")
    policy, seed = align["policy"], int(align["seed"])
    identity = dict(policy=policy, seed=seed, run_dir=name)
    metrics = base.read_numeric(folder/"metrics.csv", base.METRICS, start, end, [])
    times = series(poses,"stamp_sec")[:,0]
    est = series(poses,"est_x_m est_y_m est_yaw_rad")
    truth = world_to_map(series(poses,"gt_x_m gt_y_m gt_yaw_rad"), align)
    errors = series(error_rows,"stamp_sec initial_ate_m initial_abs_yaw_deg est_step_m")
    base.check(np.array_equal(times, errors[:,0]) and times[0]>=start and times[-1]<=end,
               "Part 2 timestamps disagree")
    grids = read_bag(folder/"bag")
    valid = window(grids, start, end)
    selections = list(select(grids, start, end))
    offsets = np.array([m.clock-m.stamp for m in valid])
    base.check(np.max(abs(offsets)) < 1, "map header and clock disagree by >= 1 s")
    late = [m for m in grids if start <= m.stamp <= end and m.clock>end]
    snapshots = [snapshot(m,key,target,start,metrics,identity) for key,target,m in selections]
    plot_maps([("Final",valid[-1])], identity,start,times,est,truth,"final")
    changes = []
    for key,i in events(policy,seed,errors):
        event = times[i]
        a,b = bracket(valid,event)
        record = dict(**identity,event=key,event_elapsed_s=event-start,
                      **pose_record(i,times,est,truth,errors,"event"))
        panels = []
        if a is not None and key.startswith("position_jump"):
            # The map can change a publication before a TF discontinuity.
            prior = [m for m in valid if m.stamp < a.stamp]
            if prior and prior[-1].data.shape != a.data.shape:
                context = prior[-1]
                snapshots.append(snapshot(context,key+"_context",event,start,metrics,identity))
                plot_maps([("Earlier",context),("Last before",a)],identity,start,times,est,truth,
                          key+"_context",event)
        for label,m in (("before",a),("after",b)):
            # Keep empty columns for a missing side. Never substitute a late publication.
            fields = dict(stamp_s=None, clock_s=None, offset_s=None, area_m2=None, width=None,
                          height=None, origin_x=None, origin_y=None)
            pose = dict.fromkeys(pose_record(i,times,est,truth,errors,label))
            if m is not None:
                panels.append((label.title(),m))
                snap = snapshot(m,key+"_"+label,event,start,metrics,identity)
                snapshots.append(snap)
                fields.update({k:snap[k] for k in fields if k in snap})
                fields["area_m2"] = snap["known_m2"]
                j = np.searchsorted(times,m.stamp,side="right")-1
                if j >= 0:
                    pose = pose_record(j,times,est,truth,errors,label)
            record.update({label+"_"+k:v for k,v in fields.items()})
            record.update(pose)
        record.update(delta_m2=None, overlapping_centers=None, lost_known=None, gained_known=None,
                      occupied_to_free=None, free_to_occupied=None)
        if a and b:
            record.update(compare(a,b), delta_m2=b.counts()["known_m2"]-a.counts()["known_m2"])
        if panels:
            plot_maps(panels,identity,start,times,est,truth,key,event)
        changes.append(record)

    # Compare the latest received map at each metrics timer tick with the logger.
    clocks = np.array([m.clock for m in valid])
    indices = np.searchsorted(clocks, metrics[:,0],side="right")-1
    known = np.array([m.counts()["known_cells"] for m in valid])
    supported = indices >= 0
    diff = known[indices[supported]] - metrics[supported,2]
    mismatches = []
    for j in np.flatnonzero(supported & (known[indices] != metrics[:,2])):
        i = indices[j]
        mismatches.append(f"{metrics[j,0]:.3f}s logger={metrics[j,2]:.0f} latest={known[i]} "
                          f"clock={clocks[i]:.3f}s preceding={known[i-1] if i else 'missing'}")
    largest = np.argmin(np.diff(known))+1 if len(known)>1 else 0
    first,final = snapshots[0],snapshots[len(selections)-1]
    summary = dict(**identity,start_s=start,end_s=end,decoded=len(grids),valid=len(valid),
                   snapshots=len(snapshots), storage_start_ns=grids[0].storage_ns,
                   storage_end_ns=grids[-1].storage_ns, first_s=first["stamp_s"],final_s=final["stamp_s"],
                   first_known_m2=first["known_m2"], final_known_m2=final["known_m2"],
                   final_free_m2=final["free_m2"],final_occupied_m2=final["occupied_m2"],
                   final_unknown_cells=final["unknown_cells"],final_known_cells=final["known_cells"],
                   final_width=final["width"],final_height=final["height"],
                   final_metric_m2=metrics[-1,1],final_delta_m2=final["known_m2"]-metrics[-1,1],
                   min_lag_s=offsets.min(),median_lag_s=np.median(offsets),max_lag_s=offsets.max(),
                   excluded_late=len(late),late_header_s=late[0].stamp if late else None,
                   late_clock_s=late[0].clock if late else None,
                   late_known_m2=late[0].counts()["known_m2"] if late else None,
                   tick_details=" / ".join(mismatches), metric_ticks=len(metrics), comparable_ticks=len(diff), exact_cell_matches=int(sum(diff==0)),
                   max_abs_tick_diff_cells=max(abs(diff),default=None),
                   largest_drop_m2=min(0,int(known[largest]-known[largest-1]))*valid[largest].resolution**2,
                   drop_stamp_s=valid[largest].stamp if largest and known[largest]<known[largest-1] else None,
                   values=" ".join(map(str,np.unique(np.concatenate([m.data.ravel() for m in grids])))),
                   resolutions=" ".join(map(str,sorted({m.resolution for m in grids}))),
                   max_abs_origin_yaw=max(abs(m.yaw) for m in grids))
    return summary,snapshots,changes


def main():
    for d in (IMAGES,EXTRACT):
        d.mkdir(parents=True,exist_ok=True)
    poses = grouped("synchronized_trajectories.csv")
    errors = grouped("trajectory_error_timeseries.csv")
    align = grouped("trajectory_trial_summary.csv")
    manifest = yaml.safe_load((base.HERE/"benchmark_manifest.yaml").read_text())
    summaries,snapshots,changes,failures = [],[],[],[]
    for name in manifest["runs"]:
        try:
            summary,rows,delta = analyze(name,poses[name],errors[name],align[name][0])
        except (ValueError,RuntimeError,KeyError,IndexError,OSError) as exc:
            failures.append(f"{name}: {exc}")
            continue
        summaries.append(summary)
        snapshots.extend(rows)
        changes.extend(delta)
    for filename,rows in (("map_trial_summary",summaries),("map_snapshot_summary",snapshots),
                          ("map_event_summary",changes)):
        if rows:
            base.write_csv(filename+".csv",rows)
    (OUT/"map_validation_report.md").write_text(report(summaries,snapshots,changes,failures))
    print(len(summaries),"trials,",len(snapshots),"snapshot requests,",len(changes),"events",failures)
    if failures:
        raise SystemExit(1)



def report(trials, snapshots, changes, failures):
    def total(key):
        return sum(r[key] for r in trials)

    lines = [
        "# House occupancy-grid extraction audit", "",
        f"{len(trials)} completed runs, {total('decoded')} decoded maps, {total('valid')} "
        f"inside both time bounds and {len(snapshots)} snapshot requests saved.",
        "Failures: " + (" / ".join(failures) or "none") + ".", "",
        "## Time and area checks", "",
        "Header and preceding bag /clock must both lie inside the event window. Storage times "
        "are epoch-scale nanoseconds. Clock lag is preceding /clock minus header, not network latency. "
        "Counts use known cells only, without counting unknown parts of the rectangular grid.", "",
        "| Run | Decoded / valid | First / last header s | Clock lag min–max ms | Final size | Known m² | Logger final m² | Matching / comparable ticks |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in trials:
        lines.append(f"| {r['policy']} {r['seed']} | {r['decoded']} / {r['valid']} | "
                     f"{r['first_s']:.3f} / {r['final_s']:.3f} | {1000*r['min_lag_s']:.0f}–"
                     f"{1000*r['max_lag_s']:.0f} | {r['final_width']} × {r['final_height']} | "
                     f"{r['final_known_m2']:.4f} | {r['final_metric_m2']:.4f} | "
                     f"{r['exact_cell_matches']} / {r['comparable_ticks']} |")
    lines.extend(["", f"Recorded values: {sorted(set(r['values'] for r in trials))}. "
                  f"Resolution(s) in meters: {sorted(set(r['resolutions'] for r in trials))}.",
                  f"{sum(r['delta_cells']==0 for r in snapshots)} of {len(snapshots)} requested snapshots "
                  "match the nearest in-window logger row by known-cell count. This comparison may use "
                  "a logger tick before the selected map was available. The timer samples the latest "
                  "received map, without storing its header.", "",
                  f"Using the most recent map by associated /clock instead, {total('exact_cell_matches')} "
                  f"of {total('comparable_ticks')} supported timer ticks agree. "
                  f"{total('metric_ticks')-total('comparable_ticks')} ticks precede the first supported map. "
                  "At the following mismatches compare the preceding map, since equal simulation times "
                  "cannot resolve callback order.", ""])
    for r in trials:
        if r["tick_details"]:
            lines.append(f"- {r['policy']} {r['seed']} — {r['tick_details']}")
        if abs(r["final_delta_m2"]) > 0.0001:
            lines.append(f"- {r['policy']} {r['seed']} — final grid differs from last metric by "
                         f"{r['final_delta_m2']:+.4f} m². See the header and timer times in the snapshot CSV.")
    lines += ["", "### Excluded late publications", "",
              "The following map headers met the event cutoff, but the recorded simulation clock "
              "had already advanced past it. Values here document exclusion only.", "",
              "| Run | Header s | Clock s | End s | Excluded area m² |",
              "|---|---:|---:|---:|---:|"]
    for r in trials:
        if r["excluded_late"]:
            lines.append(f"| {r['policy']} {r['seed']} | {r['late_header_s']:.3f} | "
                         f"{r['late_clock_s']:.3f} | {r['end_s']:.3f} | {r['late_known_m2']:.4f} |")
    lines += ["", "## Localization events", "",
              "Times below are elapsed for events and absolute simulation times for map headers. "
              "Blank sides have no supported observation. See map_event_summary.csv for aligned "
              "poses, dimensions, origin changes and sampled cell transitions.", "",
              "| Run | Event | Elapsed s | Before header s | After header s | Change m² |",
              "|---|---|---:|---:|---:|---:|"]
    for r in changes:
        values = [f"{r[k]:.4f}" if r[k] is not None else "unavailable"
                  for k in ("before_stamp_s","after_stamp_s","delta_m2")]
        lines.append(f"| {r['policy']} {r['seed']} | {r['event']} | {r['event_elapsed_s']:.2f} | "
                     + " | ".join(values)+" |")
    lines += ["", "### Visual inspection of the formal recordings", "",
              "- Random frontier 44 has parallel dark bands in the upper room. The shape and area "
              "already changed one publication before the closest pair. See the extra context image.",
              "- Nearest frontier 44 shows a narrower extent and doubled near-vertical bands after "
              "the first jump. The last in-window map still shows parallel traces. No valid map "
              "follows the second jump, so recovery of map geometry cannot be established.",
              "- Information gain 43 and 44 show oblique traces near the lower room before and "
              "after the yaw peaks. The nearest pairs do not show a new wall at either peak.",
              "- Temporal proximity does not identify scan matching, loop closure or doorway effects.",
              "", "## Reference limitation", "",
              "No verified reference raster was found. The house visual meshes and collision proxies "
              "differ and the bags lack a runtime house-geometry snapshot. The diagnostics measure "
              "observed area and changes in SLAM output only. See [methodology](../README.md#part-3--occupancy-maps)."]
    return "\n".join(lines)+"\n"


if __name__ == "__main__":
    main()
