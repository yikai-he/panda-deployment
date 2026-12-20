"""Generate print and raster figures directly from the archived CSV tables."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from .supplement import read, get, save, OUT


def plot():
    folder = OUT / "figures"
    folder.mkdir(exist_ok=True)
    index = []
    tasks = ["reach", "push"]
    colors = ["#006D77", "#C44900", "#5265AE", "#925D87"]
    ticks = [read(t + "_timestep_metrics.csv.gz") for t in tasks]
    r, p = ticks
    compat = [
        [
            x
            for x in read(t + "_compatibility.csv")
            if x["direction"] in ("none", "fixed7") and x["scope"] == "geometry"
        ]
        for t in tasks
    ]
    phase = [read(t + "_phase_metrics.csv") for t in tasks]
    plt.rcParams.update(
        {
            "font.size": 10,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.prop_cycle": plt.cycler(color=colors),
            "pdf.fonttype": 42,
        }
    )

    def start():
        return plt.subplots(figsize=(6.6, 3.8))[1]

    def finish(title, x, y, source="*_timestep_metrics.csv.gz", bias=None):
        n = len(index) + 1
        ax.set(xlabel=x, ylabel=y)
        ax.set_title(title, loc="left", pad=19, fontsize=12, weight="bold")
        ax.text(
            0,
            1.02,
            "SAC simulation" + ("  /  " + bias if bias else ""),
            transform=ax.transAxes,
            fontsize=8,
            color="#555555",
        )
        ax.grid(axis="y", alpha=0.2)
        ax.set_axisbelow(True)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(frameon=False, fontsize=8)
        plt.tight_layout()
        for ext in ["png", "pdf"]:
            with (folder / f"{n:02}.{ext}").open("xb") as f:
                plt.savefig(f, format=ext, dpi=320)
        plt.close()
        index.append(dict(id=n, title=title, source=source))

    def ecdf(values, name):
        ax.plot(np.sort(values), 100 * np.arange(1, len(values) + 1) / len(values), label=name)

    for key, title, x in [
        ("norm", "SAC action magnitude", "XYZ norm"),
        ("axis", "Per-axis action distribution", "Normalized action"),
        ("raw_mm", "Requested Cartesian displacement", "Requested step (mm)"),
    ]:
        ax = start()
        for t, a in zip(tasks, ticks):
            if key == "axis":
                for k, style in zip(["x", "y", "z", "grip"], ["-", ":", "--", "-."]):
                    ax.plot(
                        np.sort(get(a, k)),
                        np.linspace(0, 100, len(a)),
                        style,
                        color=colors[tasks.index(t)],
                        label=t + " " + k,
                    )
            else:
                ecdf(get(a, key), t)
                ax.set_xscale("log")
        finish(title, x, "Cumulative share (%)")
    ax = start()
    for t, a in zip(tasks, ticks):
        ax.plot(np.arange(1, 201), get(a, "norm").reshape(100, 200).mean(0), label=t)
    ax.set_yscale("log")
    finish("Action magnitude over episode progress", "Step", "Mean XYZ norm")
    ax = start()
    for t, a in zip(tasks, ticks):
        for i, k in enumerate(["after", "through"]):
            ecdf(get(a, "norm")[get(a, "pre") == i], t + " " + k + " first success")
    ax.set_xscale("log")
    finish("Actions before and after first success", "XYZ norm", "Cumulative share (%)")
    ax = start()
    x, y, z = [get(r, k) for k in ["y", "x", "z"]]
    ok = np.sqrt((x + 0.05) ** 2 + y * y + z * z) <= 0.15
    for b in [False, True]:
        ax.scatter(x[ok == b], -y[ok == b], s=5, alpha=0.55, label="3D pass" if b else "3D fail")
    ax.add_patch(plt.Circle((-0.05, 0), 0.15, fill=False, label="z = 0 boundary"))
    ax.set_aspect("equal", adjustable="datalim")
    finish(
        "Reach raw actions and theoretical region",
        "Base X action (projection)",
        "Base Y action",
        bias="Synthetic bias +X 5 mm, before clipping",
    )
    syn = "Synthetic bias, 7 fixed directions / geometry only"
    cc = "*_compatibility.csv"
    ax = start()
    for t, a in zip(tasks, compat):
        ax.plot(get(a, "bias"), 100 * get(a, "accept"), "o-", label=t)
    ax.set_yscale("log")
    finish("Tracking bias and candidate acceptance", "Bias (mm)", "Accepted (%)", cc, syn)
    ax = start()
    u = read("uniform.csv")
    for a, key, name in [
        (u, "relative", "Geometry"),
        (u, "empirical", "Uniform sample"),
        (compat[0], "accept", "Reach SAC"),
    ]:
        ax.plot(get(a, "bias"), 100 * get(a, key) / get(a, key)[0], "o-", label=name)
    finish(
        "Reach acceptance relative to zero bias",
        "Bias (mm)",
        "Relative acceptance (%)",
        cc + " + uniform.csv",
        syn,
    )
    ax = start()
    for b in ("0", "5"):
        a = [i for i in phase[0] if i["bias"] == b and i["group"].startswith("goal_")]
        ax.plot(
            [i["group"][5:].replace("_", "–") for i in a],
            100 * get(a, "budget_reject"),
            "o-",
            label=b + " mm",
        )
    ax.tick_params(axis="x", labelsize=8)
    finish(
        "Reach rejection by goal distance",
        "Pre-action distance (mm)",
        "Over budget (%)",
        "reach_phase_metrics.csv",
        "Synthetic bias +X",
    )
    ax = start()
    for b in ("0", "5"):
        a = [i for i in phase[0] if i["bias"] == b and i["group"].startswith("rev_")]
        ax.plot([int(i["group"][4:]) for i in a], get(a, "budget_mm"), "o-", label=b + " mm")
    ax.axhline(20, color="gray", ls="--", label="Budget limit")
    finish(
        "Reach reversal and translation budget",
        "Offset from reversal (steps)",
        "Mean budget used (mm)",
        "reach_phase_metrics.csv",
        "Synthetic bias +X",
    )
    ax = start()
    a = [
        i for i in read("reach_rejection_cases.csv.gz") if i["scope"] == "geometry" and i["bias"] == "0"
    ]
    ax.hist(get(a, "seconds"), bins=np.arange(-0.0625, 0.6, 0.125))
    finish(
        "Reach first rejection time",
        "First authorization check (s)",
        "Episodes",
        "reach_rejection_cases.csv.gz",
        "Synthetic bias 0 mm / geometry only",
    )
    ax = start()
    for k in ["raw_mm", "adapted_mm"]:
        ecdf(get(p, k), k.split("_")[0])
    finish("Push requested and adapted increments", "Step (mm)", "Cumulative share (%)")
    ax = start()
    ax.hist(get(p, "reduction") * 100, bins=40)
    finish("Push clipping ratio", "Magnitude removed (%)", "Steps")
    ax = start()
    for k in ["sim", "T", "M", "accepted"]:
        a = next(int(i["row"]) for i in p if i["prefix_accepted"] == "1")
        ax.plot(get(p, "time")[:200], get(p, k + "x").reshape(100, 200)[a] * 1000, label=k)
    finish(
        f"Push target comparison, row {a}",
        "Time (s)",
        "Base X (mm)",
        bias="Synthetic bias 0 mm, accepted target held after stop",
    )
    ax = start()
    v = get(p, "drift_mm").reshape(100, 200)
    x = get(p, "time")[:200]
    ax.fill_between(x, *np.percentile(v, [5, 95], axis=0), alpha=0.18, label="P5–P95")
    ax.plot(x, np.median(v, axis=0), label="Median")
    finish("Push accumulated target drift", "Time (s)", "Target separation (mm)")
    ax = start()
    for k in ["tracking5", "lead_mm", "plan5"]:
        ax.plot(
            x,
            get(p, k).reshape(100, 200).mean(0),
            label={"tracking5": "Tracking", "lead_mm": "Target", "plan5": "Planning"}[k],
        )
    finish(
        "Push tracking and target errors",
        "Time (s)",
        "Mean distance (mm)",
        bias="Synthetic bias +X 5 mm",
    )
    ax = start()
    a = [i for i in phase[1] if i["bias"] == "0" and i["group"].startswith("phase_")]
    ax.barh([i["group"][6:].replace("_", " ") for i in a], 100 * get(a, "budget_reject"))
    finish(
        "Push rejection by phase",
        "Over budget (%)",
        "Phase",
        "push_phase_metrics.csv",
        "Synthetic bias 0 mm",
    )
    ax = start()
    for t in tasks:
        a = read(t + "_frequency_comparison.csv")
        models = list(dict.fromkeys(i["model"] for i in a))
        for hz in ["8", "20"]:
            ax.plot(
                models,
                [
                    get([i for i in a if i["hz"] == hz and i["model"] == m], "target").mean()
                    for m in models
                ],
                "o-",
                label=t + " " + hz + " Hz",
            )
    ax.set_yscale("log")
    finish(
        "Target error at 8 and 20 Hz",
        "Response model",
        "Mean distance (mm)",
        "*_frequency_comparison.csv",
        "Fixed trace and synthetic responses",
    )
    ax = start()
    a = [i for i in read("causes.csv") if i["bias"] == "0" and i["scope"] == "box"]
    ax.barh([i["task"] + " " + i["cause"].replace("_", " ") for i in a], get(a, "n"))
    finish(
        "First stop by cause",
        "Episodes",
        "Position checks",
        "causes.csv",
        "Synthetic bias 0 mm / synthetic workspace",
    )
    ax = start()
    for t, a in zip(tasks, compat):
        ax.plot(get(a, "bias"), 100 * get(a, "before_given_success"), "o-", label=t)
    ax.set_ylim(-1, 100)
    ax.text(2, 35, "Both tasks: 0% at every bias")
    finish("Success before first stop", "Bias (mm)", "Original successes retained (%)", cc, syn)
    ax = start()
    for i, (t, a) in enumerate(zip(tasks, compat)):
        ax.bar(
            np.arange(3) + 0.36 * i,
            [100 * float(a[0][k]) for k in ["accept", "pre", "no_stop"]],
            0.36,
            label=t,
        )
    ax.set_xticks(np.arange(3) + 0.18, ["All steps", "Through success", "Unstopped episodes"])
    finish(
        "Controller compatibility", "Denominator", "Share (%)", cc, "Synthetic bias 0 mm / geometry only"
    )
    save("figure_index.csv", index)
