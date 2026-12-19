"""Draws the pictures from results/*.csv.   python plot.py"""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = Path(__file__).parent / "results"
BEST = "rewind+soften+restart"
STYLE = {
    "plain": dict(color="#f47230", ls="-", marker="o", label="plain filter"),
    "gate": dict(color="#00b894", ls="--", marker="s", label="gate (throw strange readings away)"),
    "rewind": dict(color="0.4", ls=":", marker="^", label="rewind only"),
    BEST: dict(color="#257de0", ls="-", marker="D", label="latefuse (rewind + soften + restart)"),
}
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": "0.9", "axes.axisbelow": True})


def read(name):
    with open(OUT / name) as f:
        return list(csv.DictReader(f))


def legend(fig, ax, rect):
    h, l = ax.get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=2 if len(l) > 3 else len(l), frameon=False)
    fig.tight_layout(rect=rect)


def sweep(rows, name, xlabel, scale, file, notes):
    fig, axes = plt.subplots(1, 2, figsize=(9, 4))
    for ax, robot, title, note in zip(axes, ("auv", "drone"), ("Underwater robot", "Drone seen from the ground"), notes):
        for f, st in STYLE.items():
            r = [x for x in rows if (x["robot"], x["sweep"], x["filter"]) == (robot, name, f)]
            ax.plot([float(x["value"]) * scale for x in r], [float(x["rmse"]) for x in r],
                    lw=2, ms=6, markeredgecolor="white", **st)
        ax.set(title=title, xlabel=xlabel, ylabel="position error, RMSE (m)")
        ax.set_ylim(bottom=0)
        ax.text(*note[:2], note[2], transform=ax.transAxes, fontsize=8.5, color="0.25", va="top")
    legend(fig, axes[0], (0, 0.13, 1, 1))
    fig.savefig(OUT / file, dpi=200)


rows = read("results.csv")
sweep(rows, "delay", "extra delay (s)", 1, "delay.png",
      ((0.45, 0.12, "rewind only = latefuse (same line)"), (0.04, 0.95, "plain = gate, rewind only = latefuse\n(same lines)")))
sweep(rows, "outlier", "wrong readings (%)", 100, "wrong.png", ((0, 0, ""), (0, 0, "")))

# One run, seen from above.
fig, axes = plt.subplots(1, 2, figsize=(9, 4.4))
for ax, robot, title in zip(axes, ("auv", "drone"), ("Underwater robot, 15 minutes", "Drone, 60 seconds")):
    data = read(f"trace_{robot}.csv")
    p = [x for x in data if x["filter"] == "plain"]
    b = [x for x in data if x["filter"] == BEST]
    xy = lambda d, a, c: ([float(x[a]) for x in d], [float(x[c]) for x in d])
    ax.plot(*xy(b, "true_x", "true_y"), color="0.8", lw=6, label="true path", solid_capstyle="round")
    ax.plot(*xy(p, "x", "y"), color="#f47230", lw=1.1, label="plain filter")
    ax.plot(*xy(b, "x", "y"), color="#257de0", lw=1.8, label="latefuse")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set(title=title, xlabel="m", ylabel="m")
legend(fig, axes[0], (0, 0.07, 1, 1))
fig.savefig(OUT / "paths.png", dpi=200)

# Real robots.
real = read("real.csv")
cases = {"good_map": "Real data", "good_map_bad_day": "Real data + 0.5 s late,\n10% wrong, 20% lost",
         "wrong_map": "Real data, map with\n2 swapped landmarks"}
fig, axes = plt.subplots(1, 3, figsize=(9, 3.8), sharey=True)
for ax, (case, title) in zip(axes, cases.items()):
    for k, f in enumerate(("plain", "gate", BEST)):
        r = [x for x in real if (x["case"], x["filter"]) == (case, f)]
        st = STYLE[f]
        ax.plot([int(x["robot"]) + (k - 1) * 0.16 for x in r], [float(x["rmse"]) for x in r], ls="",
                marker=st["marker"], color=st["color"], ms=7, label=st["label"])
    ax.set_yscale("log")
    ax.set(title=title, xlabel="robot", xticks=range(1, 6))
    ax.set_yticks([0.1, 0.3, 1, 3], ["0.1", "0.3", "1", "3"])
    ax.minorticks_off()
axes[0].set_ylabel("position error, RMSE (m)")
legend(fig, axes[0], (0, 0.09, 1, 1))
fig.savefig(OUT / "real.png", dpi=200)
