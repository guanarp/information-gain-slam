"""Render the verified house benchmark without ROS or bag access."""
import csv
from pathlib import Path
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.transforms import Affine2D
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
SRC = HERE / "results"
OUT = SRC / "publication"
POL = ("random_walk", "random_frontier", "nearest_frontier", "info_gain")
RW, RF, NF, IG = POL
LABELS = ("Random walk", "Random frontier", "Nearest frontier", "Information gain")
NAME = dict(zip(POL, LABELS))
COLOR = dict(zip(POL, ("#585F68", "#1669B2", "#00836C", "#8540A4")))
STYLES = ("-", "--", "-.", (0, (4, 1, 1, 1, 1, 1)))
MARK = "os^"
INK, GT = "#182A3A", "#CC500B"
PALETTE = ("#C4D0DC", "#FFFFFF", "#172839")
TIME = "Elapsed simulation time (s)"
AREA = "Observed area (m²)"
DIST = "Ground-truth distance (m)"
EFF = "Efficiency (m²/m)"
ATE = "Positional ATE RMSE (m)"
EXP = [
    ("final_area_m2", "Final area (m²)", 2), ("net_area_m2", "Net area (m²)", 2),
    ("gt_distance_m", "Distance (m)", 2), ("efficiency_m2_per_m", EFF, 3),
    ("active_rate_m2_s", "Active rate (m²/s)", 3), ("fixed_rate_m2_s", "Fixed rate (m²/s)", 3),
    ("duration_s", "Duration (s)", 1), ("latency_mean_ms", "Policy latency (ms)", 2),
    ("success_rate", "Success (%)", 2)]
LOC = [
    ("initial_ate_rmse_m", "Initial ATE (m)", 4), ("whole_ate_rmse_m", "Whole ATE (m)", 4),
    ("initial_yaw_rmse_deg", "Initial yaw (°)", 2),
    ("rpe_1s_rmse_m", "1 s translation (m)", 4), ("rpe_5s_rmse_m", "5 s translation (m)", 4),
    ("rpe_1s_rmse_deg", "1 s rotation (°)", 2), ("rpe_5s_rmse_deg", "5 s rotation (°)", 2)]
COUNTS = ["succeeded", "timed_out", "aborted", "budget_canceled"]


def read(name):
    with (SRC / (name+".csv")).open() as f:
        return list(csv.DictReader(f))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def numbers(rows, key):
    return np.array([float(r[key]) for r in rows])


def groups(name, expected):
    data = {k: [] for k in expected}
    for r in read(name):
        k = r["policy"], int(r["seed"])
        require(expected[k] == r["run_dir"], "Run outside manifest")
        data[k].append(r)
    return data


def load():
    global manifest, runs, seeds, budget, trial, curves, means, poses, errors, snaps, events
    manifest = yaml.safe_load((HERE/"benchmark_manifest.yaml").read_text())
    runs = {}
    for path in manifest["runs"]:
        p, s = re.fullmatch(r"runs/house_(.+)_seed(\d+)_trial\d+", path).groups()
        runs[p, int(s)] = path
    seeds = sorted({s for p,s in runs})
    require(len(seeds)==3 and list(runs)==[(p,s) for p in POL for s in seeds], "Formal trial order")
    budget = manifest["exploration"]["experiment_duration_sec"]
    raw, loc, maps = [groups(n, runs) for n in ("trial_summary","trajectory_trial_summary","map_trial_summary")]
    curves, poses, errors = [groups(n,runs) for n in
                              ("timeseries_per_trial","synchronized_trajectories","trajectory_error_timeseries")]
    snaps = {k:{r["snapshot"]:r for r in rows} for k,rows in groups("map_snapshot_summary",runs).items()}
    events = [(k,r) for k,rows in groups("map_event_summary",runs).items() for r in rows]
    trial = {}
    for k in runs:
        require(len(raw[k])==len(loc[k])==len(maps[k])==1,"Missing or duplicate summary")
        r = trial[k] = {**loc[k][0], **raw[k][0]}
        require(sum(int(r[c]) for c in COUNTS)==int(r["selected"]), "Unexpected outcome")
        require(np.isclose(float(r["success_rate"]),int(r["succeeded"])/(int(r["selected"])-int(r["budget_canceled"]))),"Success rate")
        require(np.isclose(float(snaps[k]["final"]["known_m2"]),float(maps[k][0]["final_known_m2"])),"Map summary")
        t = numbers(poses[k],"elapsed_s")
        require(np.array_equal(t,numbers(errors[k],"elapsed_s")) and 0<=t[0]<t[-1]<=float(r["duration_s"]),"Pose interval")
        require(np.array_equal(numbers(curves[k],"elapsed_s"),np.arange(budget+1)),"Time grid")
        carried = np.array([row["carried_forward"]=="True" for row in curves[k]])
        require(np.array_equal(carried,np.arange(budget+1)>float(r["duration_s"])), "Carry flag")
        require(np.allclose(numbers(curves[k],"observed_area_m2")[carried],float(r["final_area_m2"])), "Carried area")
    series = read("timeseries_per_policy")
    means = {p:[r for r in series if r["policy"]==p] for p in POL}
    for p in POL:
        a = np.array([numbers(curves[p,s],"observed_area_m2") for s in seeds])
        np.testing.assert_array_equal(numbers(means[p],"elapsed_s"),np.arange(budget+1))
        np.testing.assert_allclose(numbers(means[p],"observed_area_m2_mean"), a.mean(axis=0))
        np.testing.assert_allclose(numbers(means[p],"observed_area_m2_std"), a.std(axis=0,ddof=1))
    for file, fields in (("policy_summary",EXP),("trajectory_policy_summary",LOC)):
        source = {(r["policy"],r["metric"]):r for r in read(file)}
        for p in POL:
            for key,_,_ in fields:
                v = values(p,key,scale=False)
                np.testing.assert_allclose([v.mean(),v.std(ddof=1)],
                                           [float(source[p,key][j]) for j in ("mean","std")])
    for k,rows in snaps.items():
        for row in rows.values():
            require(float(row["clock_s"])<=float(trial[k]["end_s"]), "Late clock")
            archive(k,row)


def values(p,key,scale=True):
    return numbers([trial[p,s] for s in seeds],key)*(100 if scale and key=="success_rate" else 1)


def archive(k,r):
    with np.load(SRC/r["file"],allow_pickle=False) as z:
        a, origin, res = z["data"], z["origin"], float(z["resolution"])
        require(a.shape==(int(r["height"]),int(r["width"])) and np.isin(a,[-1,0,100]).all(),"Map cells")
        require(np.isclose((a>=0).sum()*res**2,float(r["known_m2"])),"Map area")
        require(int(z["stamp_ns"])==round(float(r["stamp_s"])*1e9) and
                float(r["stamp_s"])<=float(trial[k]["end_s"]), "Map timestamp")
    qx,qy,qz,qw = origin[3:]
    yaw = np.arctan2(2*(qx*qy+qw*qz),1-2*(qy*qy+qz*qz))
    transform = (Affine2D().scale(res).rotate(yaw).translate(*origin[:2])
                 .rotate_deg(float(trial[k]["initial_rotation_deg"]))
                 .translate(float(trial[k]["initial_tx_m"]),float(trial[k]["initial_ty_m"])))
    return a,transform


def setup():
    plt.rcParams.update({"font.family":"DejaVu Sans","font.size":9,"axes.titlesize":10,
        "axes.titleweight":"semibold","axes.titlepad":9,"axes.spines.right":False,
        "axes.spines.top":False,"axes.linewidth":.65,"axes.edgecolor":"#86919A",
        "axes.labelcolor":INK,"text.color":INK,"xtick.color":INK,"ytick.color":INK,
        "xtick.labelsize":8,"ytick.labelsize":8,"axes.axisbelow":True,"legend.frameon":False,
        "legend.fontsize":8,"lines.linewidth":1.65,"pdf.compression":0,"pdf.fonttype":42,"path.simplify":False,
        "figure.facecolor":"white","axes.facecolor":"white","mathtext.default":"regular"})
    for sub in ("figures/png","figures/pdf","tables"):
        (OUT/sub).mkdir(parents=True,exist_ok=True)


inventory = []


def save(fig,tag,details=""):
    require(tag not in [t for t,_ in inventory], "Duplicate figure")
    # Keep native grid cells in PDF. Disable palette compression to avoid striped map rasters.
    for fmt in ("png","pdf"):
        fig.savefig(OUT/"figures"/fmt/(tag+"."+fmt),dpi=300,bbox_inches="tight",pad_inches=.10,
                    metadata={"CreationDate":None,"ModDate":None} if fmt=="pdf" else None)
    inventory.append((tag,details))
    plt.close(fig)


def panel(ax,i,title):
    ax.set_title(f"({chr(97+i)})  {title}",loc="left")


def grid(ax,x,y):
    ax.set(xlabel=x,ylabel=y)
    ax.grid(axis="y",color="#DBE2E7",lw=.6)
    ax.margins(y=.10)


def symbol(label,marker,c=INK,**kw):
    return Line2D([],[],label=label,marker=marker,color=c,ls="none",**kw)


def legend(fig,handles,n=None,y=0):
    fig.legend(handles=handles,loc="upper center",bbox_to_anchor=(.5,y),
               ncol=n or len(handles),columnspacing=1.35,handletextpad=.45)


def seed_handles():
    return [symbol(f"Seed {s}",m,mfc="white") for s,m in zip(seeds,MARK)]


def ticks(ax):
    ax.set_xticks(range(4),[v.replace(" ","\n") for v in LABELS])
    ax.set_xlim(-.48,3.48)


def points(ax,key,unit):
    grid(ax,"",unit)
    ticks(ax)
    for i,p in enumerate(POL):
        v = values(p,key)
        ax.errorbar(i,v.mean(),yerr=v.std(ddof=1),fmt="D",color=INK,ms=5,capsize=4,lw=1.25,zorder=2)
        for off,y,m in zip((-.24,-.12,.17),v,MARK):
            ax.plot(i+off,y,marker=m,mec=COLOR[p],mew=1.35,mfc="white",ms=5,zorder=3)
    if key=="latency_mean_ms":
        ax.set_yscale("log")
        ax.set_yticks([5,10,30,100,300],["5","10","30","100","300"])
    elif key=="success_rate":
        ax.set_ylim(60,105)
    else:
        ax.set_ylim(bottom=min(ax.get_ylim()[0],0), auto=True)


def mean_key():
    return seed_handles()+[symbol("Mean ± 1 sample SD","D")]


def comparisons():
    for tag,cols,items in [
        ("F03_performance",2,[("Final observed area",EXP[0][0],AREA),("Exploration efficiency",EXP[3][0],EFF)]),
        ("F04_rates",2,[("Active · actual duration",EXP[4][0],"Net area rate (m²/s)"),
                        (f"Fixed · {budget} s budget",EXP[5][0],"Net area rate (m²/s)")]),
        ("F05_latency",1,[("",EXP[7][0],"Mean policy computation latency (ms)")]),
        ("F07_ate",2,[("Initial-pose alignment",LOC[0][0],ATE),("Whole-trajectory alignment",LOC[1][0],ATE)]),
        ("F08_rpe",2,[(f"{lag} s · {kind}",key,f"RPE RMSE ({unit})")
                      for (key,_,_),lag,kind,unit in zip(LOC[3:],[1,5,1,5],
                      ["Translation"]*2+["Rotation"]*2,["m","m","°","°"])]),
        ("F08b_yaw",1,[("",LOC[2][0],"Initial-aligned yaw RMSE (°)")])]:
        rows = len(items)//cols
        fig,axes=plt.subplots(rows,cols,figsize=(7.6 if cols==2 else 4.8,3.3*rows),
                               squeeze=False,layout="constrained",sharey=False if tag.startswith("F03") else "row")
        for i,(ax,(title,key,label)) in enumerate(zip(axes.flat,items)):
            if title:
                panel(ax,i,title)
            points(ax,key,label)
        legend(fig,mean_key(),4 if cols==2 else 2)
        save(fig,tag)

    fig,(a,b)=plt.subplots(1,2,figsize=(8.2,3.5),layout="constrained")
    panel(a,0,"Navigation success")
    panel(b,1,"Dispatched goals")
    points(a,"success_rate","Trial success (%)")
    grid(b,"","Goals across three trials")
    ticks(b)
    bottom = np.zeros(4)
    for key,label,c,hatch in zip(COUNTS,["Succeeded","Timeout","Aborted","Budget cancel"],
                                 ["#506780","#E99B39","#B44944","#BAC9CE"],["","////","xx",".."]):
        v=[values(p,key).sum() for p in POL]
        b.bar(range(4),v,bottom=bottom,width=.62,color=c,hatch=hatch,label=label,
              edgecolor="white",linewidth=.4)
        bottom+=v
    for x,v in enumerate(bottom):
        b.text(x,v+2,f"{v:.0f}",ha="center",size=8)
    b.set_ylim(0,max(bottom)*1.16)
    a.legend(handles=mean_key(),ncol=2,loc="upper center",bbox_to_anchor=(.5,-.17))
    b.legend(ncol=2,loc="upper center",bbox_to_anchor=(.5,-.17))
    save(fig,"F06_navigation")


def trial_line(ax,k,by_distance=False,hold=False):
    p,s=k
    idx=seeds.index(s)
    records=curves[k]
    observed=[r for r in records if r["carried_forward"]=="False"]
    x=numbers(observed,"gt_distance_m" if by_distance else "elapsed_s")
    y=numbers(observed,"net_area_m2" if by_distance else "observed_area_m2")
    end=float(trial[k]["duration_s"])
    if end < budget or by_distance:
        x=np.r_[x,float(trial[k]["gt_distance_m"]) if by_distance else end]
        y=np.r_[y,float(trial[k]["net_area_m2" if by_distance else "final_area_m2"])]
    ax.plot(x,y,ls=STYLES[idx],color=COLOR[p],lw=1.45)
    if hold and end < budget:
        ax.plot([end,budget],[y[-1]]*2,":",color=COLOR[p],lw=2,alpha=.65)
        ax.plot(end,y[-1],"X",ms=6,color=INK,clip_on=False)


def progress():
    fig,ax=plt.subplots(figsize=(7.1,3.65),layout="constrained")
    grid(ax,TIME,AREA)
    for i,p in enumerate(POL):
        t=numbers(means[p],"elapsed_s")
        y=numbers(means[p],"observed_area_m2_mean")
        sd=numbers(means[p],"observed_area_m2_std")
        ax.fill_between(t,y-sd,y+sd,color=COLOR[p],alpha=.13,lw=0)
        ax.plot(t,y,ls=STYLES[i],color=COLOR[p],label=NAME[p],lw=1.9)
    ax.set(xlim=(0,budget),ylim=(0,None))
    legend(fig,ax.get_lines())
    fig.text(.5,-.10,"Mean ± 1 sample SD   •   Final values held after early termination",ha="center",size=8)
    save(fig,"F01_area_time")

    for by_dist in (False, True):
        fig,axes=plt.subplots(2,2,figsize=(7.7,5.1),sharex=True,sharey=True,layout="constrained")
        for i,(ax,p) in enumerate(zip(axes.flat,POL)):
            panel(ax,i,NAME[p])
            grid(ax,(DIST if by_dist else TIME) if i>=2 else "",
                 ("Net additional area (m²)" if by_dist else AREA) if i%2==0 else "")
            for s in seeds:
                trial_line(ax,(p,s),by_dist,not by_dist)
        ax.set_xlim(0,None if by_dist else budget)
        ax.set_ylim(bottom=0)
        keys=[Line2D([],[],ls=STYLES[j],color=INK,label=f"Seed {s}") for j,s in enumerate(seeds)]
        if not by_dist:
            keys += [symbol("Early stop","X"),Line2D([],[],ls=":",color=INK,label="Held value")]
        legend(fig,keys)
        save(fig,"F02_area_distance" if by_dist else "F01b_trials")

    for is_ate in (False,True):
        fig,ax=plt.subplots(figsize=(6.9,3.85),layout="constrained")
        grid(ax,"Initial-aligned "+ATE if is_ate else DIST,EFF if is_ate else "Final "+AREA.lower())
        for i,p in enumerate(POL):
            x=values(p,LOC[0][0] if is_ate else EXP[2][0])
            y=values(p,EXP[3][0] if is_ate else EXP[0][0])
            if is_ate:
                ax.errorbar(x.mean(),y.mean(),xerr=x.std(ddof=1),yerr=y.std(ddof=1),
                            color=COLOR[p],fmt="D",ms=7,mec=INK,mew=.8,lw=1,capsize=3,zorder=2)
            for j,(u,v) in enumerate(zip(x,y)):
                ax.plot(u,v,MARK[j],color=COLOR[p],mfc="white",mew=1.6,ms=6,zorder=3)
        ax.set_ylim(bottom=0)
        if is_ate:
            ax.axvline(0,c="#9ca8b2",lw=.8)
        legend(fig,[Patch(color=COLOR[p],label=NAME[p]) for p in POL])
        legend(fig,seed_handles()+([symbol("Policy mean ± SD","D")] if is_ate else []),y=-.08)
        save(fig,"F12_efficiency_ate" if is_ate else "F02b_endpoints")

    fig,ax=plt.subplots(figsize=(6.8,3.4),layout="constrained")
    grid(ax,"","Exploration duration (s)")
    ticks(ax)
    ax.axhline(budget,color=INK,ls="--",lw=1)
    for i,p in enumerate(POL):
        v=values(p,"duration_s")
        ax.errorbar(i,v.mean(),yerr=v.std(ddof=1),color=INK,fmt="D",capsize=4,ms=5)
        for j,s in enumerate(seeds):
            reason=trial[p,s]["termination_reason"]
            require(reason in ("no_frontiers_remaining","time_budget_reached"),"Unexpected termination")
            ax.plot(i+[-.27,-.12,.19][j],v[j],MARK[j],ms=7,mew=1.5,mec=COLOR[p],
                    mfc=COLOR[p] if reason=="time_budget_reached" else "white")
    ax.set_ylim(0,budget*1.10)
    legend(fig,seed_handles()+[symbol("Mean ± SD","D"),symbol("Budget reached","o"),
           symbol("No frontiers","o",mfc="white"),Line2D([],[],ls="--",c=INK,label=f"{budget} s budget")],4)
    save(fig,"F14_duration")


def limits(arrays):
    xy=np.vstack(arrays)
    return (np.floor(xy.min(axis=0)-.25),np.ceil(xy.max(axis=0)+.25))


def xy(k,prefix,stamp=np.inf):
    data=[r for r in poses[k] if float(r["stamp_sec"])<=stamp]
    return np.column_stack([numbers(data,prefix+"_"+c+"_m") for c in "xy"])


def bounds(keys,which=None):
    arrays=[]
    for k in keys:
        arrays.extend([xy(k,h) for h in ("initial","gt")])
        for label in which or []:
            a,tr=archive(k,snaps[k][label])
            h,w=a.shape
            arrays.append(tr.transform([[0,0],[0,h],[w,0],[w,h]]))
    return limits(arrays)


def spatial(ax,k,lim,label=None,overlay=True,small=False):
    lo,hi=lim
    stamp=np.inf
    if label:
        snap=snaps[k][label]
        a,tr=archive(k,snap)
        h,w=a.shape
        stamp=float(snap["stamp_s"])
        ax.set_facecolor("#EEF1F4")
        ax.imshow(np.searchsorted([-1,0,100],a),cmap=ListedColormap(PALETTE),vmin=0,vmax=2,
                  origin="lower",extent=(0,w,0,h),interpolation="none",transform=tr+ax.transData)
    else:
        ax.grid(color="#E1E7EB",lw=.55)
    if overlay:
        for prefix,c,style,marker in (("initial",COLOR[k[0]],"-","s"),("gt",GT,"--","^")):
            line=xy(k,prefix,stamp)
            ax.plot(*line.T,color=c,ls=style,lw=(.85 if small else 1.3)*(1 if prefix=="initial" else .83))
            if not label:
                ax.plot(*line[-1],marker,color=c,ms=5 if small else 7,mec="white",mew=.65)
        if not label:
            ax.plot(*line[0],"o",ms=5 if small else 7,mfc="white",mec=INK)
    ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),aspect="equal")
    ax.locator_params(axis="both",nbins=5,integer=True)
    ax.tick_params(labelsize=7.5)
    ax.spines[["top","right"]].set_visible(True)


def map_handles():
    return [Patch(fc=c,ec="#89929B",lw=.45,label=l) for c,l in
            zip((*PALETTE,"#EEF1F4"),["Unknown","Free","Occupied","Outside grid"])]


def path_handles(c=INK):
    return [Line2D([],[],color=c,label="Aligned estimate"),
            Line2D([],[],ls="--",color=GT,label="Ground truth")]


def map_text(k,label):
    r=snaps[k][label]
    return f"{float(r['stamp_s']):.3f} s   ·   {float(r['known_m2']):.4f} m²"


def overview(maps,keys,shape,tag):
    nr,nc=shape
    individual=len(keys)==1
    fig,axes=plt.subplots(nr,nc,figsize=(5.8,4.35) if individual else (nc*3.15,nr*2.75),
                          squeeze=False,layout="constrained")
    lim=bounds(list(runs),["final"] if maps else [])
    overlay=not maps or len(keys)<12
    for i,(k,ax) in enumerate(zip(keys,axes.flat)):
        p,s=k
        spatial(ax,k,lim,"final" if maps else None,overlay,not individual)
        title=f"{NAME[p]}  ·  {s}"
        if maps:
            title+="\n"+map_text(k,"final")
        else:
            title+=f"  ·  {float(trial[k]['duration_s']):.1f} s"
        ax.set_title(("" if individual else f"({chr(97+i)})  ")+title,fontsize=10 if individual else 8.6,
                     color=COLOR[p],loc="left",pad=5)
        if i%nc==0:
            ax.set_ylabel("World y (m)")
        if i//nc==nr-1:
            ax.set_xlabel("World x (m)")
    handles=map_handles() if maps else []
    if overlay:
        handles+=path_handles(COLOR[keys[0][0]] if individual else INK)
    if not maps:
        handles += [symbol("Start","o",mfc="white"),symbol("Estimate end","s"),symbol("GT end","^",GT)]
    legend(fig,handles,3 if individual else len(handles))
    save(fig,tag, (f"{NAME[keys[0][0]]}, seed {keys[0][1]}. " if individual else ""))


def maps_and_paths():
    for maps in [False,True]:
        tag="F10" if maps else "F09"
        overview(maps,list(runs),(4,3),tag+"_all")
        if maps:
            overview(True,[(p,seeds[0]) for p in POL],(2,2),"F10_seed42")
        for k in runs:
            overview(maps,[k],(1,1),f"{tag}_{k[0]}_{k[1]}")


def step_mm(k,event):
    row, = [r for r in errors[k] if float(r["stamp_sec"])==float(event["event_pose_s"])]
    return 1000*float(row["gt_step_m"])


def case_studies():
    for p in (NF,RF):
        k=(p,seeds[-1])
        e, = [r for key,r in events if key==k and r["event"]=="position_jump_1"]
        t=float(e["event_elapsed_s"])
        primary=p==NF
        fig,axes=plt.subplots(*( (2,2) if primary else (1,3) ),
                              figsize=(8,6.3) if primary else (9,3.2),layout="constrained")
        labels=["position_jump_1_"+s for s in (["before","after"] if primary else ["context","before","after"])]
        lim=bounds([k],labels)
        pair=[snaps[k][label] for label in labels]
        for i,(ax,label,r) in enumerate(zip(axes.flat,labels,pair)):
            spatial(ax,k,lim,label,False)
            ax.set(xlabel="World x (m)",ylabel="World y (m)" if i==0 else "")
            stage=label.split("_")[-1].capitalize()
            panel(ax,i,f"{stage}  ·  {float(r['elapsed_s']):.2f} s  ·  {float(r['known_m2']):.2f} m²")
        fig.suptitle(f"{NAME[p]}  ·  Seed {k[1]}  |  Position jump at {t:.2f} s",size=11)
        if not primary:
            legend(fig,map_handles())
            save(fig,"F11b_revision")
            continue
        a,b=axes[1]
        lo,hi=t-6,t+6
        for ax,y in zip((a,b),("Initial-aligned error (m)",AREA)):
            grid(ax,TIME,y)
            ax.set_xlim(lo,hi)
            ax.axvline(t,color=GT,ls="--",lw=1.2,label=f"Jump at {t:.2f} s")
        panel(a,2,f"Estimate step {float(e['event_est_step_m']):.3f} m  ·  GT {step_mm(k,e):.2f} mm")
        a.plot(numbers(errors[k],"elapsed_s"),numbers(errors[k],"initial_ate_m"),color=COLOR[p])
        panel(b,3,f"Map area  ·  {float(e['before_area_m2']):.2f} → {float(e['after_area_m2']):.2f} m²")
        with (HERE.parent/runs[k]/"metrics.csv").open() as f:
            data=list(csv.DictReader(f))
        x=numbers(data,"stamp_sec")-float(trial[k]["start_s"])
        mask=(x>=lo)&(x<=hi)
        b.step(x[mask],numbers(data,"observed_area_m2")[mask],where="post",marker="o",
               ms=4,color=COLOR[p],label="Logger (1 Hz)")
        b.plot(numbers(pair,"elapsed_s"),numbers(pair,"known_m2"),"D",ms=6,mec="white",
               color=INK,label="Map header",zorder=5)
        legend(fig,map_handles()+b.lines[:],4)
        save(fig,"F11_jump")

    keys=[(IG,s) for s in seeds]
    fig,axes=plt.subplots(2,3,figsize=(9.6,5.7),layout="constrained")
    lim=bounds(keys,["final"])
    for i,(ax,k) in enumerate(zip(axes[0],keys)):
        spatial(ax,k,lim,"final",False)
        panel(ax,i,f"Seed {k[1]}  ·  {float(snaps[k]['final']['known_m2']):.2f} m²")
        ax.set(xlabel="World x (m)",ylabel="World y (m)" if not i else "")
    shades=("#502078",COLOR[IG],"#B15394")
    for j,(ax,title,y,field) in enumerate(zip(axes[1],["Observed area","Position error","Absolute yaw error"],
            [AREA,"Initial-aligned error (m)","Initial-aligned error (°)"],
            ["observed_area_m2","initial_ate_m","initial_abs_yaw_deg"])):
        panel(ax,j+3,title)
        grid(ax,TIME,y)
        for i,k in enumerate(keys):
            if not j:
                trial_line(ax,k)
                ax.lines[-1].set_color(shades[i])
            else:
                ax.plot(numbers(errors[k],"elapsed_s"),numbers(errors[k],field),
                        ls=STYLES[i],color=shades[i],lw=1.2)
        ax.set(xlim=(0,np.ceil(max(values(IG,"duration_s")))),ylim=(0,None))
        ax.set_xticks(np.arange(0,budget+1,100))
    legend(fig,map_handles()+[Line2D([],[],color=shades[i],ls=STYLES[i],label=f"Seed {s}")
                              for i,s in enumerate(seeds)])
    save(fig,"F13_variability")


def latex(value):
    for old,new in (("_",r"\_"),("%",r"\%"),("²","$^2$"),("±",r"$\pm$"),("°",r"$^\circ$"),("—","---")):
        value=value.replace(old,new)
    return value


def table(tag,title,header,rows):
    base=OUT/"tables"/tag
    cells=[list(map(str,r)) for r in [header,*rows]]
    with base.with_suffix(".csv").open("w") as f:
        csv.writer(f).writerows(cells)
    md=["# "+title,""]+["| "+" | ".join(row)+" |" for row in cells]
    md.insert(3,"|"+"---|"*len(header))
    base.with_suffix(".md").write_text("\n".join(md)+"\n")
    tex=[r"\begin{table*}[t]",r"\centering",r"\caption{"+latex(title)+"}",
         r"\resizebox{\linewidth}{!}{%",r"\begin{tabular}{l"+"r"*(len(header)-1)+"}",r"\toprule"]
    for i,row in enumerate(cells):
        tex.append(" & ".join(map(latex,row))+r" \\")
        if i==0:
            tex.append(r"\midrule")
    tex.extend([r"\bottomrule",r"\end{tabular}}",r"\end{table*}"])
    base.with_suffix(".tex").write_text("\n".join(tex)+"\n")


def tables():
    settings=manifest["exploration"]
    pose=manifest["initial_pose"]
    revision=re.search(r"project revision (\w+)",(HERE/"README.md").read_text())[1]
    res,={float(r["resolution_m"]) for rows in snaps.values() for r in rows.values()}
    table("T01_settings","House benchmark settings",["Parameter","Value"],[
        ["World",manifest["world"]],["Start (x, y, yaw)",f"{pose['x']} m, {pose['y']} m, {pose['yaw']} rad"],
        ["Budget",f"{budget} s"],["Navigation timeout",f"{settings['goal_timeout_sec']} s"],
        ["Grid resolution",f"{res:.3f} m/cell"],
        ["Blacklist radius / expiry",f"{settings['blacklist_radius_m']} m / {settings['blacklist_expiration_sec']} s"],
        ["Policies",", ".join(LABELS)],["Trials",f"{len(runs)} total, {len(seeds)} per policy"],
        ["Seeds",", ".join(map(str,seeds))],["Benchmark revision",revision]])
    for tag,title,fields in [("T02_exploration","Exploration",EXP),("T03_localization","Localization RMSE",LOC)]:
        rows=[]
        for key,label,d in fields:
            row=[label]
            for p in POL:
                v=values(p,key)
                row.append(f"{v.mean():.{d}f} ± {v.std(ddof=1):.{d}f}")
            rows.append(row)
        table(tag,title+" across seeds (mean ± sample SD)",["Metric",*LABELS],rows)
    fields=[EXP[i] for i in (6,0,2,3,8)]+LOC[:4]
    table("T04_trials","Trial performance and localization RMSE",["Policy","Seed"]+[x[1] for x in fields],
          [[NAME[p],s]+[f"{values(p,key)[seeds.index(s)]:.{d}f}" for key,_,d in fields] for p,s in runs])
    rows=[]
    for k,r in events:
        jump=r["event"].startswith("position")
        rows.append([NAME[k[0]],k[1],f"{float(r['event_elapsed_s']):.2f}",
                     f"{float(r['event_est_step_m']):.3f}" if jump else "—",
                     f"{step_mm(k,r):.2f}" if jump else "—",f"{float(r['event_abs_yaw_deg']):.2f}",
                     *[f"{float(r[key]):.4f}" if r[key] else "—" for key in ("before_area_m2","after_area_m2","delta_m2")],
                     "Both" if r["after_stamp_s"] else "Before only"])
    table("T05_events","Localization events and map areas (— unavailable or inapplicable)",
          ["Policy","Seed","Elapsed (s)","Jump (m)","GT step (mm)","Yaw error (°)","Before (m²)",
           "After (m²)","Change (m²)","Maps"],rows)


def documentation():
    summary="trial_summary.csv"
    motion="trajectory_trial_summary.csv"
    paths="synchronized_trajectories.csv"
    maps="map_snapshot_summary.csv, maps/extracted_maps/*.npz and "+motion
    series="timeseries_per_trial.csv"
    case="map_event_summary.csv, trajectory_error_timeseries.csv and "+maps
    # Source, caption, reading, limitation
    notes={
        "F01":(series+" and timeseries_per_policy.csv","Known area by elapsed second, mean ± one sample SD.",
               "Nearest frontier ends with the largest mean observed area.","Final measurements are held after early stops."),
        "F01b":(series+" and "+summary,"Individual observed areas with crosses at early termination.",
                "Dotted extensions show held values.","The extensions contain no new observations."),
        "F02":(series+" and "+summary,"Area gained since start against cumulative planar ground-truth travel.",
               "Vertical changes include map revisions.","Trials have different distance support and are never averaged by distance."),
        "F02b":(summary,"Final observed area against total ground-truth travel by seed.",
                "Random walk gains relatively little despite substantial motion.","Durations differ."),
        "F03":(summary,"Final known area and net area per metre travelled.",
               "Nearest frontier leads on mean area and information gain on mean efficiency.","Efficiency depends on the route taken."),
        "F04":(summary,"Net area divided by active duration and by the common time budget.",
               "Early stops reduce fixed-budget rates relative to active rates.","Neither rate measures map fidelity."),
        "F05":(summary,"Trial mean policy computation latency in wall-clock milliseconds on a logarithmic axis.",
               "Information gain incurs substantially higher latency.","Only dispatched decisions contribute. Asynchronous planning and execution are excluded."),
        "F06":(summary,"Trial success fractions and pooled counts of navigation outcomes.",
               "The number of dispatches varies across policies.","Budget cancellations appear in counts only. Trials receive equal weight for rates."),
        "F07":(motion,"Position RMSE after fixed initial and whole-path rigid alignment.",
               "Random walk maintains low position error on a restricted route.","Whole-path fitting uses future poses and can reduce apparent drift."),
        "F08":(motion,"Translation and rotation RMSE of SE(2) relative motion errors over two time intervals.",
               "Information gain has the lowest mean translational RPE at both intervals.","Low local error can coexist with global drift."),
        "F08b":(motion,"RMSE of wrapped yaw differences after initial alignment.",
                "Information gain shows wide variation between seeds.","RMSE summarizes the entire run and can mask peaks."),
        "F09":(paths+" and "+summary,"Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.",
               "Separation shows differences between synchronized paths.","End markers may overlap. Only synchronized samples are drawn."),
        "F10":(maps+", map_trial_summary.csv and "+paths,"Last eligible grids in world coordinates with header simulation time and known area.",
               "The panels show spatial extent on a common scale.","Unknown and exterior regions have no occupancy classification. No reference map was established."),
        "F11":(case+" and nearest-frontier seed 44 metrics.csv","Nearest frontier, seed 44. Map headers bracket a position jump. Lower panels show initial-aligned position error and known area.",
               "A large estimated step coincides with reduced known area and little physical movement.","The logger ticks later than the map header. Temporal proximity does not identify a cause."),
        "F11b":(case,"Random frontier, seed 44. Context and adjacent grids around the position jump.",
                "The area revision precedes the closest pair, which shows no net change.","Map headers and pose samples are asynchronous."),
        "F12":(summary+" and "+motion,"Net area per metre against initial-aligned position RMSE. Diamonds show means with marginal sample SD.",
               "Efficiency varies even among trials with similar position error.","No regression or causal inference is warranted."),
        "F13":(maps+", "+series+" and trajectory_error_timeseries.csv","Information gain by seed. Final maps, observed area, position error and absolute yaw error after initial alignment.",
               "Seed 42 explores extensively. Seeds 43 and 44 show large yaw errors.","Time series stop at available support. The routes and durations differ."),
        "F14":(summary,"Elapsed exploration duration by seed and stop reason. Filled markers indicate budget expiry.",
               "Open markers identify frontier exhaustion.","An empty candidate set does not establish complete coverage. Event timing may slightly exceed budget.")}
    index=["# House benchmark figure index","",
           "Each entry links both formats. Sources are relative to analysis/results except for the formal run logger. "
           "The publication README defines the common conventions. All comparisons are descriptive.",""]
    for tag,detail in sorted(inventory):
        code=tag.split("_")[0]
        src,caption,reading,limit=notes[code]
        place="Main text" if tag in ("F01_area_time","F03_performance","F10_seed42","F11_jump") else "Supplement"
        if tag=="F10_seed42":
            detail="Seed 42 across policies. "
        index.extend([f"## {tag} · {place}","",f"[{tag}.pdf](figures/pdf/{tag}.pdf) · [{tag}.png](figures/png/{tag}.png)",
                      "",f"**Suggested caption**  {detail}{caption}","",f"**Interpretation**  {reading}",
                      "",f"**Limitations**  {limit}","",f"**Sources**  {src}",""])
    (OUT/"FIGURE_INDEX.md").write_text("\n".join(index))
    k=RW,seeds[-1]
    counts=[sum(int(r[c]) for r in trial.values()) for c in COUNTS]
    (OUT/"README.md").write_text(f"""# House SLAM benchmark publication package

From the repository root with Python 3, NumPy, PyYAML and Matplotlib installed, run

```bash
python3 analysis/generate_figures.py
python3 -m pytest -q analysis/tests/test_generate_figures.py
```

No ROS installation is required. Keep analysis/README.md for the benchmark revision, the
manifest, Parts 1–3 results including the extracted NPZs, and
`{runs[NF,seeds[-1]]}/metrics.csv` for native logger timestamps in F11.
Only this publication directory is written. [Figure index](FIGURE_INDEX.md) links
{len(inventory)} figures in 300 dpi PNG and PDF with vector text and native raster maps.
The tables directory supplies Markdown, formatted CSV and LaTeX table* fragments
(requires graphicx and booktabs). For precise numerical reuse consult the original CSVs.

## Reading the comparisons

T01 records settings. T02 and T03 summarize exploration and localization with equal
trial weights. T04 gives individual trials. T05 uses synchronized consecutive steps
for position jumps and absolute yaw at the event. A dash means unavailable or
inapplicable. A numeric zero indicates a measured zero. The second nearest-frontier
jump has no eligible subsequent grid and appears only in the event table.

Gray, blue, teal and purple denote random walk, random frontier, nearest frontier
and information gain. Circle, square and triangle identify seeds {', '.join(map(str,seeds))}
in trial comparisons. Diamonds and bars represent arithmetic means and one sample SD
(ddof=1). Symmetric SD can extend below zero without implying negative RMSE.
There are only {len(seeds)} trials per policy in one world. Comparisons are descriptive.
Route, duration and structure encountered can all affect localization.

Known area counts free and occupied cells times cell area. Net area subtracts
the initial area and can decrease. Efficiency divides net area by ground-truth
distance. Active and fixed rates divide by event duration and {budget} seconds respectively.
F01 uses every Part 1 second, including constant values after early stops.
F01b marks exact early endpoints. F02 follows each trial in time order up to its
actual endpoint. F13 omits carried observations. Policy latency includes generation
and selection for frontier policies and selection for direct goals. It excludes
asynchronous Nav2 planning, waiting and execution. Of {sum(counts)} selections,
{counts[0]} succeeded, {counts[1]} timed out, {counts[2]} aborted and {counts[3]} were canceled at budget.
Trial success divides successes by successes plus timeouts and aborts.

## Frames and time

Initial alignment fixes a proper planar rigid transform at the first synchronized
pose. Whole alignment retrospectively minimizes squared position residuals with
one rigid transform. ATE uses planar residual norms. RPE uses the inverse of ground
truth relative motion composed with estimated relative motion. Errors stop at
the last supported sample. World-coordinate plots use initial alignment only.
Orange dashed paths are ground truth. Map overlays stop at the grid header.
F10_all omits paths to keep walls visible. F10 times are absolute simulation
headers. F11 and F11b subtract exploration start from each header, logger tick
and pose timestamp. The logger step holds the last tick until the next tick.

NPZ row zero is at the bottom. Cell edges undergo resolution scaling, grid
origin rotation and translation, then the fixed initial map-to-world transform.
Equal world scales and categorical rendering preserve unknown (-1), free (0)
and occupied (100). Light gray outside the grid indicates no grid support.
No trustworthy reference occupancy map was established. Observed area cannot
measure geometric accuracy. Random walk seed {k[1]} ends at
{float(trial[k]['final_area_m2']):.4f} m² by logger and {float(snaps[k]['final']['known_m2']):.4f} m²
by last eligible grid. F03 and the performance tables use the logger convention.
""")


def main():
    inventory.clear()
    load()
    setup()
    tables()
    case_studies()
    progress()
    comparisons()
    maps_and_paths()
    documentation()
    print(f"Wrote {len(inventory)} figure pairs and five tables to {OUT}")


if __name__=="__main__":
    main()
