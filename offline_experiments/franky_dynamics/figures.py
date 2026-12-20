"""Replot from the archived CSV and NPZ only."""
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def col(rows, k):
    return np.array([float(r[k]) for r in rows])


def plot(root):
    directory = root / "figures"
    directory.mkdir()
    reach = read(root / "reach.csv")
    push = read(root / "push.csv")
    blue, orange, teal, purple = "#26466A", "#BC4D12", "#00776D", "#79569E"
    plt.rcParams.update({"axes.spines.right":False, "axes.spines.top":False, "font.size":10})

    def finish(fig, name, note):
        fig.text(.02,.025,note,fontsize=8,color="#384958")
        fig.tight_layout(rect=(0,.07,1,1))
        for fmt in ("pdf","png"):
            fig.savefig(directory/(name+"."+fmt), dpi=320)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(7,4.1))
    order = np.argsort(col(reach,"requested_mm"))
    xs = np.arange(1,101)
    for field,name,color in [("requested_mm","SAC target",blue),("original_mm","ManiSkill measured",teal),
                             ("default_mm","Default plan",orange),("custom_mm","Custom plan",purple)]:
        ax.plot(xs,col(reach,field)[order],label=name,color=color,lw=1.6)
    ax.axhline(20,color="gray",ls="--",lw=1,label="20 mm target budget")
    ax.set(title="Reach  |  Target distance and first 125 ms displacement",
           xlabel="Scene rank by requested distance",ylabel="Distance (mm)",ylim=(-5,150))
    ax.legend(ncol=3,loc="upper center",bbox_to_anchor=(.5,.51),fontsize=8,frameon=False)
    finish(fig,"01_reach","100 scenes. Plans are counterfactual. The budget applies to the target, not the sampled displacement.")

    fig, axes = plt.subplots(1,2,figsize=(7.2,3.8))
    with np.load(root/"reach_plans.npz") as traces:
        for ax,profile,color in zip(axes,("custom","default"),(purple,orange)):
            start=np.stack([col(reach,"M_base_"+axis) for axis in "xyz"],axis=1)
            dist=np.linalg.norm(traces[profile][:,:,1:4]-start[:,None,:],axis=-1)*1000
            x=np.arange(126)
            p=np.percentile(np.c_[np.zeros(100),dist],[5,50,95],axis=0)
            ax.fill_between(x,p[0],p[2],color=color,alpha=.16,label="P5–P95")
            ax.plot(x,p[1],color=color,label="Median")
            ax.set(title=profile.title()+" dynamics",xlabel="Time (ms)",ylabel="Displacement (mm)",
                   xticks=np.arange(0,126,25),xlim=(0,125),ylim=(0,None))
            ax.legend(frameon=False,loc="upper left",fontsize=8)
    fig.suptitle("Reach  |  Counterfactual Ruckig response")
    finish(fig,"02_response","Independent vertical scales. Translation only, synchronized axes, initial rest. No robot measurements.")

    fig, axes=plt.subplots(1,2,figsize=(7.6,4.2))
    groups=[[r for r in push if r["targets"]==t and r["dynamics"]==k]
            for t in ("adapted","native") for k in ("custom","default")]
    labels=["Adapted\ncustom","Adapted\ndefault","MJX\ncustom","MJX\ndefault"]
    for ax,key,title,unit in zip(axes,("path_mm","gap_pre_mm"),("Target path over 10 s","Gap at submission"),
                                 ("Mean path (mm)","Mean gap (mm, log scale)")):
        values=[col(rows,key).mean() for rows in groups]
        bars=ax.bar(labels,values,color=[purple,orange]*2,width=.7)
        if key=="gap_pre_mm":
            ax.set_yscale("log")
            ax.set_ylim(.1,550)
        else:
            ax.set_ylim(0,970)
        ax.bar_label(bars,fmt="%.3g",padding=3,fontsize=9)
        ax.tick_params(axis="x",labelsize=8)
        ax.set(title=title,ylabel=unit)
    fig.suptitle("Push  |  Target source × planner dynamics")
    finish(fig,"03_push","100 fixed traces per condition. Counterfactual plans include all steps after a stop. No closed-loop success estimate.")


if __name__=="__main__":
    plot(Path(sys.argv[1]))
