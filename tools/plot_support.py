"""Plot the panel's first jig contact and release from the published 1 ms windows."""

import argparse
from pathlib import Path

import numpy as np


def plot(root):
    import matplotlib.pyplot as plt

    x = np.loadtxt(root / "control/panel/on/ipopt/handoff.csv", delimiter=",", skiprows=1)
    if x.shape != (3561, 5) or not np.allclose(x[:, 0], 21.74 + 0.001 * np.arange(3561)):
        raise ValueError("Expected a complete load transfer and release")
    fig, axs = plt.subplots(2, 2, figsize=(10.5, 5.8), sharex="col", sharey="row")
    fig.subplots_adjust(left=0.105, right=0.957, top=0.727, bottom=0.13, wspace=0.12, hspace=0.3)
    ink = "#153449"
    fmt = ["#b85623", "#00786a"]
    fig.text(0.04, 0.921, "How the panel transfers load to the jig", weight="bold", fontsize=17, color=ink)
    fig.text(
        0.041,
        0.862,
        "IPOPT   /   Source margin ON   /   Local −Z pulse   /   1 ms MuJoCo samples",
        fontsize=10,
        color=ink,
    )
    for i, (lo, hi, heading) in enumerate(
        ((21.85, 22.10, "First jig contact"), (24.97, 25.22, "Tool release"))
    ):
        axs[0, i].set_title(heading, loc="left", fontsize=11, fontweight="bold", pad=11, color=ink)
        for j in range(2):
            ax = axs[j, i]
            ax.grid(axis="y", color="#dbe1e6", lw=0.7)
            ax.spines[["left", "right", "top"]].set_visible(False)
            ax.spines["bottom"].set_color("#c7d2da")
            ax.tick_params(length=0, pad=5, labelcolor=ink, labelsize=9)
            for k, name in enumerate(["Knot", "Measured support"]):
                ax.plot(x[:, 0], x[:, 1 + j + 2 * k], label=name, color=fmt[k], lw=1.6)
            ax.set_xlim(lo, hi)
            ax.set_xticks(np.round(np.arange(lo, hi + 0.001, 0.05), 2))
            ax.set_ylim(-0.6, [15.0, 38.0][j])
            if i == 0:
                ax.set_ylabel(["Edge tool normal (N)", "Jig vertical force (N)"][j], labelpad=10, color=ink)
            if j:
                ax.set_xlabel("Time (s)", labelpad=8, color=ink)
    for i in range(2):
        ax = axs[1, 1 - i]
        y = x[:, 2 + 2 * i]
        peak = y.argmax()
        ax.scatter(x[peak, 0], y[peak], c=fmt[i], s=16, zorder=4)
        ax.annotate(
            f"{y[peak]:.2f} N",
            (x[peak, 0], y[peak]),
            xytext=(5, 1),
            textcoords="offset points",
            fontsize=9,
            weight="bold",
            color=fmt[i],
        )
    handles, labels = axs[0, 0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper right",
        ncol=2,
        bbox_to_anchor=(0.97, 0.91),
        frameon=False,
        labelcolor=ink,
    )
    fig.savefig(root / "support.png", dpi=155)
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    plot(cli.parse_args().root)
