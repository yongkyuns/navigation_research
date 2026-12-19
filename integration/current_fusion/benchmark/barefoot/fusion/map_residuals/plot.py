"""Plot the retained full-recording road residuals and descriptive lag statistics."""
from __future__ import annotations

import argparse
import gzip
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

NAMES = ["Short loop 001", "Short loop 002", "Stop-go tight turns", "iOS mixed road*", "Covered parking"]
COLORS = ["#0072B2", "#009E73", "#D55E00", "#7B61A8", "#455A64"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run",type=Path,required=True)
    args = parser.parse_args()
    directory = args.run
    summary = json.loads((directory/"summary.json").read_text())
    plt.rcParams.update({"font.size":10,"axes.grid":True,"grid.color":"#e0e5eb","axes.spines.top":False,
                         "axes.spines.right":False,"axes.labelcolor":"#24364a","text.color":"#24364a"})
    fig, axes = plt.subplots(5,1,figsize=(12,10),layout="constrained")
    populations = []
    for ax, case, label, color in zip(axes, summary["cases"], NAMES, COLORS):
        with gzip.open(directory/f"{case['dataset']}.jsonl.gz","rt") as stream:
            rows = [json.loads(line) for line in stream]
        accepted = [r for r in rows if r["admitted"]]
        populations.append([r["residual_m"] for r in accepted if r["speed_mps"]>=2.])
        blocked = [r["epoch_s"] for r in rows if not r["admitted"]]
        ax.scatter([r["epoch_s"] for r in accepted],[r["residual_m"] for r in accepted],
                   s=3,color=color,alpha=.8,rasterized=True,label="Admitted")
        ax.scatter(blocked,[-13.5]*len(blocked),s=4,marker="|",color="#9ea6af",label="Withheld")
        if case["excluded_late_gnss_s"]:
            ax.axvline(case["excluded_late_gnss_s"][0],color="#C0392B",ls="--",lw=1.,label="First late fix")
        for w in case["stale_windows"]:
            ax.axvspan(w["start_s"],w["end_s"],color="#E6A23C",alpha=.13)
        ax.axhline(0,color="#808a94",lw=.8)
        ax.set_ylim(-14.5,14.5)
        ax.set_xlim(case["first_s"],case["last_s"])
        ax.set_title(f"{label} · {case['full']['admission_fraction']:.1%} admitted",loc="left",fontsize=10)
        ax.set_ylabel("Residual (m)")
        if case["excluded_late_gnss_s"]:
            ax.legend(loc="upper right",frameon=False,ncol=3,fontsize=8)
        ax.set_xlabel("Navigation epoch (s)")
    fig.suptitle("Signed road residuals from the map-free navigation baseline\nGrey marks: withheld  ·  Shading: receiver age >2 s  ·  * iOS: 79 late fixes excluded",fontsize=13,fontweight="bold")
    fig.savefig(directory/"residual-timelines.png",dpi=170,bbox_inches="tight")
    plt.close(fig)

    fig, axs = plt.subplots(2,2,figsize=(12,8),layout="constrained")
    ax = axs[0,0]
    boxes = ax.boxplot(populations,orientation="horizontal",tick_labels=NAMES,whis=(5,95),showfliers=False,showmeans=True,
                       patch_artist=True,medianprops={"color":"#263238","linewidth":1.5},
                       meanprops={"marker":"D","markerfacecolor":"white","markeredgecolor":"#263238","markersize":4})
    for patch,color in zip(boxes["boxes"],COLORS):
        patch.set_facecolor(color)
        patch.set_alpha(.55)
    ax.axvline(0,color="#808a94",lw=.8)
    ax.set_xlabel("Signed residual (m)")
    ax.set_title("Moving vehicles · 5th–95th percentile",loc="left",fontweight="bold")
    ax.invert_yaxis()

    pooled = summary["pooled_unmodified"]["correlation"]
    ax = axs[0,1]
    for key,label,style,color in (("moving","Same directed way", "-", "#0072B2"),
                                  ("moving_same_leg","Same line segment", "--", "#009E73")):
        lag = pooled[key]["lags"]
        x = [r["lag_s"] for r in lag]
        for field,suffix,alpha in (("raw_pearson","raw",1.),("run_centered_pearson","run-centered",.65)):
            ax.plot(x,[r[field] for r in lag],marker="o",ms=4,ls=style,color=color,alpha=alpha,label=f"{label}, {suffix}")
    ax.set_xscale("log")
    ax.set_xticks([.1,.2,.5,1,2,5,10,20,30],labels=["0.1","0.2","0.5","1","2","5","10","20","30"])
    ax.axhline(0,color="#808a94",lw=.8)
    ax.set_ylim(-.6,1.04)
    ax.set_xlabel("Time lag (s)")
    ax.set_ylabel("Pearson correlation")
    ax.set_title("Time persistence · four unmodified drives",loc="left",fontweight="bold")
    ax.legend(fontsize=7,frameon=False,loc="lower left")

    ax = axs[1,0]
    for key,label,color in (("moving","Same directed way","#0072B2"),("moving_same_leg","Same line segment","#009E73")):
        lag = pooled[key]["lags"]
        ax.plot([r["lag_s"] for r in lag],[r["increment_abs_p95_m"] for r in lag],marker="o",ms=4,color=color,label=label)
    ax.set_xscale("log")
    ax.set_xticks([.1,.2,.5,1,2,5,10,20,30],labels=["0.1","0.2","0.5","1","2","5","10","20","30"])
    ax.set_xlabel("Time lag (s)")
    ax.set_ylabel("95th percentile |Δ residual| (m)")
    ax.set_title("Residual increments",loc="left",fontweight="bold")
    ax.legend(fontsize=8,frameon=False)

    ax=axs[1,1]
    transition=summary["pooled_unmodified"]["transition_moving"]
    keys=["same_leg","same_way_new_leg","connected_way_switch","other_way_switch"]
    labels=["Same segment","Same way, new segment","Connected way switch","Other way switch"]
    positions=list(range(len(keys)))
    ax.barh(positions,[transition[k]["geometry_m"]["abs_p95"] for k in keys],color="#0072B2",height=.45,label="95th percentile")
    ax.scatter([transition[k]["geometry_m"]["abs_max"] for k in keys],positions,marker="D",color="#D55E00",s=25,label="Maximum")
    ax.set_yticks(positions,labels=[f"{label} (n={transition[k]['geometry_m']['count']:,})" for label,k in zip(labels,keys)])
    ax.invert_yaxis()
    ax.set_xlabel("Absolute geometry-induced residual change (m)")
    ax.set_title("Road geometry changes on adjacent epochs",loc="left",fontweight="bold")
    ax.legend(fontsize=8,frameon=False,loc="upper right")
    fig.suptitle("Road-relative residual structure and temporal correlation\n* iOS: 79 late fixes excluded; pooled curves and transitions use four unmodified recordings",fontsize=13,fontweight="bold")
    fig.savefig(directory/"residual-structure.png",dpi=180,bbox_inches="tight")
    plt.close(fig)


if __name__=="__main__":
    main()
