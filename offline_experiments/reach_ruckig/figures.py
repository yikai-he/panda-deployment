"""Generate just three figures from the saved metrics."""

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from analyze import HERE, OUT

plt.rcParams.update(
    {
        "font.family": "Noto Sans CJK JP",
        "font.size": 10,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.edgecolor": "#b9c9cf",
        "text.color": "#173448",
        "axes.titleweight": "bold",
        "axes.titlepad": 12,
        "axes.labelcolor": "#173448",
    }
)
A, B = [dict(np.load(OUT / f"metrics_{g}.npz")) for g in "AB"]
blue, red, green = "#23649a", "#c85625", "#158175"
groups = [(A, blue, "A   ManiSkill"), (B, red, "B   Ruckig")]


def panel():
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.8), layout="constrained")
    for ax in axes:
        ax.grid(axis="y", color="#e2ebef")
        ax.set_axisbelow(True)
        ax.set_xlabel("控制步")
    return fig, axes


def save(fig, name):
    fig.savefig(HERE / f"{name}.png", dpi=180)
    plt.close(fig)


fig, (l, r) = panel()
for d, color, label in groups:
    curves = np.column_stack((d["start_distance"][:, 0], d["distance"][:, :14]))
    low, median, hi = np.percentile(curves, [10, 50, 90], axis=0)
    l.fill_between(range(15), low, hi, color=color, alpha=0.12)
    l.plot(median, ".-", color=color, label=label, lw=2)
    r.step(
        range(15),
        np.r_[0, np.maximum.accumulate(d["success"], axis=1).mean(0)[:14] * 100],
        where="post",
        color=color,
        label=label,
        lw=2.4,
    )
l.axhline(50, color="#647482", ls="--", label="成功阈值 50 mm")
l.set(title="TCP 到目标的距离  ·  中位数及 10–90 分位", ylabel="距离（mm）")
r.set(title="累计首次成功率  ·  100 个配对场景", ylabel="累计占比（%）")
l.legend(frameon=False)
r.legend(frameon=False, loc="lower right")
save(fig, "arrival")

fig, (l, r) = panel()
for ax, (d, color, label) in zip((l, r), groups):
    for k, c, name in [
        ("request", "#536678", "请求"),
        ("planned", green, "规划"),
        ("measured", color, "实测"),
    ]:
        if k in d:
            ax.plot(range(1, 17), d[k].mean(0)[:16], ".-", lw=2, color=c, label=name)
    ax.set(
        title=label + "   ·   每周期平均距离",
        ylabel="距离（mm）",
        ylim=(0, 125),
        xticks=[1, 4, 8, 12, 16],
    )
    ax.legend(frameon=False)
save(fig, "motion")

fig, (l, r) = panel()
for d, color, label in groups:
    l.plot(range(1, 51), d["distance"][[16, 27, 99], :50].T, color=color, lw=1.5, alpha=0.8)
    l.plot([], [], color=color, label=label)
    r.plot(range(181, 201), d["measured"][51, -20:], ".-", lw=2, color=color, label=label)
l.axhline(50, color="#647482", ls="--")
l.set(title="场景 16、27、99   ·   进入后又离开成功区", ylabel="目标距离（mm）", ylim=(0, 85))
r.set(
    title="场景 51   ·   成功区内的持续往返",
    ylabel="每步实测位移（mm）",
    xticks=[181, 185, 190, 195, 200],
    ylim=(-0.5, 13),
)
for ax in (l, r):
    ax.legend(frameon=False, ncol=2, loc="upper right")
save(fig, "exceptions")
