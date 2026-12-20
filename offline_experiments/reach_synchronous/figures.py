"""Publication figures from paired trajectories. No extrapolation after episode end."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

NAMES = ["Original ManiSkill", "Asynchronous Ruckig", "Synchronous Ruckig"]
COLORS = ["#2563aa", "#008578", "#c4471b"]
plt.rcParams.update(
    {
        "axes.spines.top": False,
        "axes.spines.right": False,
        "font.size": 10,
        "pdf.fonttype": 42,
        "axes.titleweight": "bold",
    }
)


def plot(curves, stats, out):
    def save(fig, name):
        for suffix in ["png", "pdf"]:
            fig.savefig(out / f"{name}.{suffix}", dpi=180, bbox_inches="tight")
        plt.close(fig)

    for idx, (name, title, label, zoom) in enumerate(
        [
            (
                "decisions",
                "Goal distance by decision",
                "SAC decision (post-action)",
                14,
            ),
            ("time", "Goal distance by elapsed time", "Simulation time (s)", 5),
        ]
    ):
        fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), layout="constrained")
        fig.suptitle(title, fontsize=15, weight="bold")
        for ax in axes:
            ax.set_xlabel(label)
            ax.grid(axis="y", alpha=0.22)
            ax.axhline(50, color=".4", linestyle="--", lw=1)
        axes[0].set_ylabel("Mean TCP to goal distance (mm)")
        for g, color, legend in zip("ABC", COLORS, NAMES):
            data = [item[idx] for item in curves[g]]
            n = min(map(len, data))
            y = np.array([s[:n] for s in data]).mean(0)
            x = np.arange(n) / 8 if idx else np.arange(1, n + 1)
            for ax in axes:
                ax.plot(x, y, label=legend, color=color, lw=1.8)
        axes[0].set_xlim(int(not idx), zoom)
        axes[1].set_xlim(
            zoom,
            (
                min(len(s[idx]) for c in curves.values() for s in c) / 8 - 0.125
                if idx
                else 200
            ),
        )
        axes[1].set_ylim(0, 65)
        axes[1].legend(loc="lower right", fontsize=9)
        axes[0].set_title("Approach")
        axes[1].set_title("After approach · common coverage")
        save(fig, name)

    fig, ax = plt.subplots(figsize=(10, 4.4), layout="constrained")
    keys = ["once", "final", "sustained", "stable", "oscillation", "exit"]
    x = np.arange(len(keys))
    for j, (g, col, lbl) in enumerate(zip("ABC", COLORS, NAMES)):
        bars = ax.bar(
            x + (j - 1) * 0.26,
            [100 * stats[g][k] for k in keys],
            0.245,
            color=col,
            label=lbl,
        )
        ax.bar_label(bars, fmt="%.0f", fontsize=9, padding=2)
    ax.set_xticks(
        x,
        [
            "Reached\nonce",
            "Final\nsuccess",
            "Sustained\nsuccess",
            "Stable\ncompletion",
            "Persistent\noscillation",
            "Exit after\nsuccess",
        ],
    )
    ax.set_ylabel("Episodes (%)")
    ax.set_ylim(0, 125)
    ax.legend(ncol=3, loc="upper center", frameon=False)
    ax.set_title("Success and stability across 100 paired scenes", fontsize=14)
    save(fig, "stability")

    fig, axes = plt.subplots(3, 1, figsize=(10, 6.6), layout="constrained")
    fig.suptitle(
        "Repeated motion during the final five seconds", fontsize=15, weight="bold"
    )
    for ax, i in zip(axes, (51, 96, 1)):
        tails = [curves[g][i][2] * 1000 for g in "ABC"]
        for tail, col, lbl in zip(tails, COLORS, NAMES):
            axis = np.ptp(tail, axis=0).argmax()
            ax.plot(
                np.linspace(-5, 0, 41),
                tail[:, axis] - tail[:, axis].mean(),
                ".-",
                color=col,
                label=lbl,
            )
        ax.set_ylabel(f"Scene {i} (mm)")
        ax.grid(alpha=0.22)
    axes[0].legend(ncol=3, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, 1.31))
    axes[-1].set_xlabel(
        "Time relative to episode end (s) · Centered dominant TCP axis per trace at 8 Hz"
    )
    save(fig, "oscillation")
